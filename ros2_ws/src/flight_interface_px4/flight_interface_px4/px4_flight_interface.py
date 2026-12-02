"""PX4 backend of ``sar_autonomy.FlightInterface`` over uXRCE-DDS (BUILD_PLAN 2.3).

NOT RUN on the development machine (Windows, no ROS 2 / PX4). All message
contents come from ``sar_autonomy.px4_bridge``, which is unit-tested there;
this file only moves them between ROS topics and the core.

Topics (PX4 v1.15, default namespace):
  out: /fmu/in/offboard_control_mode, /fmu/in/vehicle_rates_setpoint, /fmu/in/vehicle_command
  in:  /fmu/out/vehicle_odometry, /fmu/out/vehicle_status, /fmu/out/sensor_combined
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


def _fill(msg, fields: dict):
    for k, v in fields.items():
        setattr(msg, k, v)
    return msg


class Px4DdsFlightInterface(FlightInterface):
    companion_dt = 0.01

    def __init__(self, node: Node, params_source=None, devices: list[dict] | None = None):
        self.node = node
        self._odom: VehicleOdometry | None = None
        self._acc_ned = np.zeros(3)
        self._status: VehicleStatus | None = None
        self._params_source = params_source or (lambda: {})
        self._devices = devices or []
        self._last = (0.0, np.zeros(3))
        self.pub_mode = node.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.pub_rates = node.create_publisher(VehicleRatesSetpoint, "/fmu/in/vehicle_rates_setpoint", PX4_QOS)
        self.pub_cmd = node.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        node.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", self._on_odom, PX4_QOS)
        node.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self._on_status, PX4_QOS)
        node.create_subscription(SensorCombined, "/fmu/out/sensor_combined", self._on_imu, PX4_QOS)
        self._t_next = time.monotonic()

    # --- callbacks ---------------------------------------------------------------
    def _on_odom(self, m):
        self._odom = m

    def _on_status(self, m):
        self._status = m

    def _on_imu(self, m):
        self._acc_ned = np.array(m.accelerometer_m_s2)          # specific force, FRD; refined below

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    # --- FlightInterface ---------------------------------------------------------
    def autopilot_version(self) -> dict:
        return {"autopilot": "PX4", "version": "1.15", "capabilities": ["OFFBOARD", "CTBR"]}

    def params(self) -> dict:
        return bridge.params_from_px4(self._params_source())

    def enumerate_devices(self) -> list[dict]:
        return list(self._devices)          # filled by a USB/Ethernet probe on the companion

    def arm(self) -> None:
        t = self._now()
        for _ in range(20):                 # PX4 needs a setpoint stream before offboard is accepted
            self.send_ctbr(0.0, np.zeros(3))
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.pub_cmd.publish(_fill(VehicleCommand(), bridge.offboard_mode_command(t)))
        self.pub_cmd.publish(_fill(VehicleCommand(), bridge.arm_command(t, True)))

    def disarm(self) -> None:
        self.pub_cmd.publish(_fill(VehicleCommand(), bridge.arm_command(self._now(), False)))

    def send_ctbr(self, thrust_norm: float, rates: np.ndarray) -> None:
        t = self._now()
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
            st.acc_w = (st.v - v_prev) / max(st.t - t_prev, 1e-3) if t_prev else np.zeros(3)
            self._last = (st.t, st.v.copy())
        return st

    def wait_next_cycle(self) -> None:
        self._t_next += self.companion_dt
        while time.monotonic() < self._t_next:
            rclpy.spin_once(self.node, timeout_sec=max(0.0, self._t_next - time.monotonic()))
