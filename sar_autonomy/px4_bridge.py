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
