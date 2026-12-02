"""PX4 backend of ``sar_autonomy.FlightInterface`` over uXRCE-DDS (BUILD_PLAN 2.3).

All message contents come from ``sar_autonomy.px4_bridge`` (unit-tested without ROS);
this file only moves them between ROS topics and the core. ``wait_next_cycle`` paces the loop on odometry time. Tested against PX4 v1.17 SITL
(Gazebo Harmonic x500) on ROS 2 Jazzy.

Topics (default namespace):
  out: /fmu/in/offboard_control_mode, /fmu/in/vehicle_rates_setpoint, /fmu/in/vehicle_command
  in:  /fmu/out/vehicle_odometry, /fmu/out/vehicle_status[_vN], /fmu/out/sensor_combined
Since PX4 v1.16, a message with MESSAGE_VERSION > 0 is published on "<topic>_v<N>"
(v1.17: vehicle_status_v1); ``topic()`` derives the name from the px4_msgs in use.
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    SensorCombined,
    VehicleCommand,
    VehicleOdometry,
    VehicleRatesSetpoint,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from sar_autonomy import px4_bridge as bridge
from sar_autonomy.flight_interface import FlightInterface, VehicleState

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)


def topic(base: str, msg_type) -> str:
    """PX4 >= 1.16 suffixes versioned messages' topics with _v<N>; older px4_msgs have no version."""
    v = int(getattr(msg_type, "MESSAGE_VERSION", 0) or 0)
    return f"{base}_v{v}" if v > 0 else base


def _fill(msg, fields: dict):
    for k, v in fields.items():
        setattr(msg, k, v)
    return msg


class Px4DdsFlightInterface(FlightInterface):
    companion_dt = 0.01
    realtime = True               # PX4 keeps flying (and times out offboard) while Python computes

    def __init__(self, node: Node, params_source=None, devices: list[dict] | None = None):
        self.node = node
        self._odom: VehicleOdometry | None = None
        self._acc_ned = np.zeros(3)
        self._status: VehicleStatus | None = None
        self._params_source = params_source or (dict)
        self._devices = devices or []
        self._last = (0.0, np.zeros(3))
        self._acc_last = np.zeros(3)
        self._acc_f = np.zeros(3)               # low-passed kinematic acceleration (for prediction)
        self._rates_cmd = np.zeros(3)           # last commanded body rates, FLU
        self.pacer = bridge.CyclePacer(self.companion_dt)
        self.pub_mode = node.create_publisher(
            OffboardControlMode, topic("/fmu/in/offboard_control_mode", OffboardControlMode), PX4_QOS)
        self.pub_rates = node.create_publisher(
            VehicleRatesSetpoint, topic("/fmu/in/vehicle_rates_setpoint", VehicleRatesSetpoint), PX4_QOS)
        self.pub_cmd = node.create_publisher(VehicleCommand, topic("/fmu/in/vehicle_command", VehicleCommand), PX4_QOS)
        node.create_subscription(VehicleOdometry, topic("/fmu/out/vehicle_odometry", VehicleOdometry),
                                 self._on_odom, PX4_QOS)
        node.create_subscription(VehicleStatus, topic("/fmu/out/vehicle_status", VehicleStatus),
                                 self._on_status, PX4_QOS)
        node.create_subscription(SensorCombined, topic("/fmu/out/sensor_combined", SensorCombined),
                                 self._on_imu, PX4_QOS)

    # --- callbacks ---------------------------------------------------------------
    def _on_odom(self, m):
        self._odom = m
        self.pacer.on_odom(m.timestamp * 1e-6, time.monotonic())

    def _on_status(self, m):
        self._status = m

    def _on_imu(self, m):
        self._acc_ned = np.array(m.accelerometer_m_s2)          # specific force, FRD; refined below

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    # --- FlightInterface ---------------------------------------------------------
    def autopilot_version(self) -> dict:
        return {"autopilot": "PX4", "version": "1.17", "capabilities": ["OFFBOARD", "CTBR"]}

    def params(self) -> dict:
        return bridge.params_from_px4(self._params_source())

    def enumerate_devices(self) -> list[dict]:
        return list(self._devices)          # filled by a USB/Ethernet probe on the companion

    def arm(self, timeout: float = 10.0) -> bool:
        """Stream idle setpoints, request offboard + arm, and repeat until vehicle_status confirms
        both (PX4 rejects offboard without a prior setpoint stream and arming before its checks pass)."""
        for _ in range(20):                 # PX4 needs a setpoint stream before offboard is accepted
            self.send_ctbr(0.0, np.zeros(3))
            rclpy.spin_once(self.node, timeout_sec=0.02)
        t_end = time.monotonic() + timeout
        t_cmd = 0.0
        while time.monotonic() < t_end:
            self.send_ctbr(0.0, np.zeros(3))
            if time.monotonic() >= t_cmd:
                t = self._now()
                self.pub_cmd.publish(_fill(VehicleCommand(), bridge.offboard_mode_command(t)))
                self.pub_cmd.publish(_fill(VehicleCommand(), bridge.arm_command(t, True)))
                t_cmd = time.monotonic() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if self.armed and self.offboard:
                self.pacer.reset()
                return True
        return False

    @property
    def armed(self) -> bool | None:
        if self._status is None:
            return None
        return self._status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    @property
    def offboard(self) -> bool:
        return self._status is not None and self._status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    @property
    def state_valid(self) -> bool:
        """Status received and odometry with a finite position."""
        return bool(self._status is not None and self._odom is not None and np.all(np.isfinite(self._odom.position)))

    @property
    def ready(self) -> bool:
        """PX4's preflight checks pass and odometry is flowing (safe to arm)."""
        return bool(self._status is not None and self._status.pre_flight_checks_pass and self._odom is not None)

    def disarm(self, timeout: float = 5.0) -> bool:
        """Disarm once PX4's land detector agrees: keep idle thrust streaming and repeat the
        command until vehicle_status reports disarmed (PX4 denies it while 'not landed')."""
        t_end = time.monotonic() + timeout
        t_cmd = 0.0
        while time.monotonic() < t_end:
            self.send_ctbr(0.0, np.zeros(3))
            if time.monotonic() >= t_cmd:
                self.pub_cmd.publish(_fill(VehicleCommand(), bridge.arm_command(self._now(), False)))
                t_cmd = time.monotonic() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if self.armed is False:
                return True
        return False

    def send_ctbr(self, thrust_norm: float, rates: np.ndarray) -> None:
        t = self._now()
        self._rates_cmd = np.asarray(rates, float).copy()
        self.pub_mode.publish(_fill(OffboardControlMode(), bridge.offboard_control_mode(t)))
        self.pub_rates.publish(_fill(VehicleRatesSetpoint(), bridge.vehicle_rates_setpoint(t, thrust_norm, rates)))

    def get_state(self) -> VehicleState:
        if self._odom is None:
            nan = np.full(3, np.nan)
            return VehicleState(self._now(), nan, nan, np.eye(3), nan, nan, healthy=False)
        o = self._odom
        odom = {"timestamp": o.timestamp, "position": np.array(o.position), "velocity": np.array(o.velocity),
                "q": np.array(o.q), "angular_velocity": np.array(o.angular_velocity)}
        st = bridge.state_from_odometry(odom)
        t_prev, v_prev = self._last
        if st.t > t_prev:                                         # kinematic acceleration from velocity
            dt = max(st.t - t_prev, 1e-3)
            st.acc_w = (st.v - v_prev) / dt if t_prev else np.zeros(3)
            self._acc_f += min(1.0, dt / 0.05) * (st.acc_w - self._acc_f)
            self._last = (st.t, st.v.copy())
            self._acc_last = st.acc_w
        else:
            st.acc_w = self._acc_last
        ahead = self.pacer.ahead
        if ahead > 0.0:                    # odometry is late: extrapolate to this cycle's time
            st = bridge.predict_state(st, ahead, self._acc_f, self._rates_cmd)
        return st

    def wait_next_cycle(self) -> None:
        """One companion cycle of *vehicle* time on a fixed 10 ms grid of odometry time
        (``bridge.CyclePacer``): normally it returns when odometry stamped at the next grid point
        arrives (EKF2 outputs on an 8/12 ms rhythm in SITL, so the grid keeps the average period
        exact, and it follows the simulator clock even when Gazebo runs slower than real time).
        When odometry is overdue it returns anyway and ``get_state`` predicts the state forward,
        so setpoints keep flowing through a late-odometry gap of up to 0.4 s. Raises if odometry
        stops for 5 s, rather than hanging the mission."""
        if self._odom is None:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            return
        pc = self.pacer
        pc.begin()
        t_stall = time.monotonic() + 5.0
        while (kind := pc.poll(time.monotonic())) is None:
            if time.monotonic() > t_stall:
                raise RuntimeError("PX4 odometry stalled for 5 s")
            rclpy.spin_once(self.node, timeout_sec=0.002)
        pc.finish(kind)
