"""PX4 message logic for the uXRCE-DDS backend (BUILD_PLAN 2.3), ROS-free.

The ROS 2 node in ``ros2_ws/src/flight_interface_px4`` only copies these
dictionaries into ``px4_msgs`` messages and back, so everything that can go
wrong (frames, units, field meanings, command codes) is unit-tested here
without ROS or PX4 installed.

PX4 conventions: world NED, body FRD, quaternion [w, x, y, z] body -> NED,
timestamps in microseconds, normalised thrust along -z body.
"""
from __future__ import annotations

import numpy as np

from .flight_interface import VehicleState
from .frames import (
    ctbr_flu_to_px4,
    frd_to_flu,
    ned_to_enu,
    quat_to_rot,
    rot_ned_frd_to_enu_flu,
)

# MAVLink / PX4 VehicleCommand ids
VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
VEHICLE_CMD_DO_SET_MODE = 176
VEHICLE_CMD_DO_MOTOR_TEST = 209
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
SETPOINT_RATE_MIN_HZ = 50.0          # PX4 drops out of offboard below ~2 Hz; we stream at >= 50 Hz


def us(t_s: float) -> int:
    return round(t_s * 1e6)


def offboard_control_mode(t_s: float) -> dict:
    """Heartbeat telling PX4 which setpoint type follows: body rates + thrust only."""
    return {"timestamp": us(t_s), "position": False, "velocity": False, "acceleration": False,
            "attitude": False, "body_rate": True, "thrust_and_torque": False, "direct_actuator": False}


def vehicle_rates_setpoint(t_s: float, thrust_norm: float, rates_flu) -> dict:
    rates_frd, thrust_body = ctbr_flu_to_px4(float(np.clip(thrust_norm, 0.0, 1.0)), rates_flu)
    return {"timestamp": us(t_s), "roll": float(rates_frd[0]), "pitch": float(rates_frd[1]),
            "yaw": float(rates_frd[2]), "thrust_body": [float(x) for x in thrust_body], "reset_integral": False}


def vehicle_command(t_s: float, command: int, param1: float = 0.0, param2: float = 0.0,
                    target_system: int = 1) -> dict:
    return {"timestamp": us(t_s), "command": int(command), "param1": float(param1), "param2": float(param2),
            "target_system": target_system, "target_component": 1, "source_system": 1,
            "source_component": 1, "from_external": True}


def arm_command(t_s: float, arm: bool = True) -> dict:
    return vehicle_command(t_s, VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0 if arm else 0.0)


def offboard_mode_command(t_s: float) -> dict:
    return vehicle_command(t_s, VEHICLE_CMD_DO_SET_MODE, 1.0, PX4_CUSTOM_MAIN_MODE_OFFBOARD)


def state_from_odometry(odom: dict, acc_ned=None, healthy: bool = True) -> VehicleState:
    """px4_msgs/VehicleOdometry (pose_frame NED, velocity_frame NED) -> core VehicleState (ENU/FLU)."""
    R = rot_ned_frd_to_enu_flu(quat_to_rot(odom["q"]))
    acc = ned_to_enu(acc_ned) if acc_ned is not None else np.zeros(3)
    ok = healthy and all(np.all(np.isfinite(odom[k])) for k in ("position", "velocity", "q"))
    return VehicleState(t=odom["timestamp"] * 1e-6, p=ned_to_enu(odom["position"]), v=ned_to_enu(odom["velocity"]),
                        R=R, w=frd_to_flu(odom["angular_velocity"]), acc_w=acc, healthy=ok)


def params_from_px4(p: dict) -> dict:
    """Map PX4 parameter names onto the generic keys discovery reads."""
    frame = {(4, 0): "quad_x", (4, 1): "quad_plus", (6, 0): "hex_x", (6, 1): "hex_plus",
             (8, 0): "octo_x", (8, 1): "octo_plus"}.get((int(p.get("CA_ROTOR_COUNT", 0)), int(p.get("CA_AIRFRAME_GEOM", 0))),
                                                         "unknown")
    return {"FRAME_CLASS": "multirotor", "FRAME_TYPE": frame, "MOT_COUNT": int(p.get("CA_ROTOR_COUNT", 0)),
            "BAT_CELLS": int(p.get("BAT1_N_CELLS", 0)), "SENS_GNSS_EN": int(p.get("GPS_1_CONFIG", 0) != 0 or p.get("SIM_GZ_EN_GPS", 0) == 1),
            "CAL_ACC_OK": int(p.get("CAL_ACC0_ID", 0) != 0), "CAL_GYRO_OK": int(p.get("CAL_GYRO0_ID", 0) != 0),
            "CAL_MAG_OK": int(p.get("CAL_MAG0_ID", 0) != 0)}


# --- riding through late odometry -------------------------------------------------------------
def so3_exp(phi) -> np.ndarray:
    """Rotation matrix of the rotation vector phi (Rodrigues)."""
    phi = np.asarray(phi, float)
    a = float(np.linalg.norm(phi))
    K = np.array([[0.0, -phi[2], phi[1]], [phi[2], 0.0, -phi[0]], [-phi[1], phi[0], 0.0]])
    if a < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + np.sin(a) / a * K + (1.0 - np.cos(a)) / a**2 * (K @ K)


def predict_state(st: VehicleState, dt: float, acc_w, rates_flu=None) -> VehicleState:
    """Extrapolate a state dt seconds ahead when odometry is late: constant acceleration for
    position and velocity, and the attitude turned at ``rates_flu`` (the commanded body rates,
    which PX4's rate loop is tracking; the last measured rates if None)."""
    if dt <= 0.0:
        return st
    w = np.asarray(st.w if rates_flu is None else rates_flu, float)
    a = np.asarray(acc_w, float)
    return VehicleState(t=st.t + dt, p=st.p + st.v * dt + 0.5 * a * dt * dt, v=st.v + a * dt,
                        R=st.R @ so3_exp(w * dt), w=w.copy(), acc_w=a.copy(), healthy=st.healthy)


class CyclePacer:
    """Companion cycles on a fixed grid of vehicle time that keep going when odometry is late.

    A cycle normally starts when odometry stamped at (or just before) the next grid point
    arrives. PX4's odometry over uXRCE-DDS sometimes stalls for 0.1-0.25 s while the vehicle
    keeps flying; blocking on it then leaves PX4 holding a stale rate setpoint. So each grid
    point also gets a wall-clock deadline (from the last odometry receipt, scaled by the
    measured sim/real time ratio): past it, the cycle starts on a predicted state instead.
    Prediction stops ``max_predict`` s after the last odometry (a frozen simulator, or a dead
    link), and the caller blocks again.
    """

    def __init__(self, dt: float = 0.01, grace: float = 0.015, early: float = 0.003,
                 max_predict: float = 0.4, rtf_window: float = 2.0):
        self.dt, self.grace, self.early, self.max_predict = dt, grace, early, max_predict
        self.rtf_window = rtf_window
        self.cycle_t: float | None = None     # vehicle time of the current cycle
        self.target: float | None = None
        self.last: tuple[float, float] | None = None      # (vehicle t, wall t) of the newest odometry
        self._hist: list[tuple[float, float]] = []
        self._seq = self._seq_done = 0         # odometry messages seen / seen when the cycle started
        self.predicted = False                 # the current cycle runs on a predicted state
        self.n_predicted = 0
        self.max_ahead = 0.0                   # longest prediction so far (s)

    def reset(self) -> None:
        self.cycle_t = self.target = None
        self.predicted = False

    def on_odom(self, t_v: float, t_wall: float) -> None:
        if self.last is not None and t_v <= self.last[0]:
            return
        self.last = (t_v, t_wall)
        self._seq += 1
        self._hist.append(self.last)
        while len(self._hist) > 2 and self._hist[-1][1] - self._hist[1][1] > self.rtf_window:
            self._hist.pop(0)

    @property
    def rtf(self) -> float:
        """Vehicle seconds per wall second over the last couple of seconds (1 until known)."""
        (v0, w0), (v1, w1) = self._hist[0], self._hist[-1]
        if w1 - w0 < 0.5:
            return 1.0
        return float(np.clip((v1 - v0) / (w1 - w0), 0.05, 2.0))

    def begin(self) -> None:
        """Set the next grid point (call once odometry has been seen)."""
        base = self.cycle_t if self.cycle_t is not None else self.last[0]
        if self.predicted and self._seq != self._seq_done and self.last[0] < base - self.dt:
            base = self.last[0]        # vehicle time advanced less than predicted (simulator paused)
        self.target = base + self.dt

    def poll(self, t_wall: float) -> str | None:
        """'odom' when fresh odometry reached the grid point, 'predict' when it is overdue
        and still within the prediction horizon, None to keep waiting."""
        t_v, w = self.last
        if t_v >= self.target - self.early:
            return "odom"
        ahead = self.target - t_v
        if ahead <= self.max_predict and t_wall >= w + (ahead + self.grace) / self.rtf:
            return "predict"
        return None

    def finish(self, kind: str) -> None:
        t_v = self.last[0]
        self._seq_done = self._seq
        if kind == "odom":
            self.cycle_t = self.target if abs(t_v - self.target) < 0.05 else t_v   # resync after a gap
            self.predicted = False
        else:
            self.cycle_t = self.target
            self.predicted = True
            self.n_predicted += 1
            self.max_ahead = max(self.max_ahead, self.target - t_v)

    @property
    def ahead(self) -> float:
        """How far the current cycle is past the newest odometry (0 unless predicted)."""
        return max(0.0, self.cycle_t - self.last[0]) if self.predicted else 0.0
