import math

import numpy as np
import pytest

from sar_autonomy.control import rot_from_rpy
from sar_autonomy.frames import (
    enu_to_ned,
    flu_to_frd,
    quat_enu_flu_to_ned_frd,
    rot_to_quat,
)
from sar_autonomy.px4_bridge import (
    PX4_CUSTOM_MAIN_MODE_OFFBOARD,
    VEHICLE_CMD_COMPONENT_ARM_DISARM,
    arm_command,
    offboard_control_mode,
    offboard_mode_command,
    params_from_px4,
    state_from_odometry,
    vehicle_rates_setpoint,
)


def test_offboard_heartbeat_selects_body_rates():
    m = offboard_control_mode(1.5)
    assert m["timestamp"] == 1_500_000 and m["body_rate"] and not m["position"] and not m["attitude"]


def test_rates_setpoint_converts_to_frd():
    sp = vehicle_rates_setpoint(2.0, 0.42, [0.1, 0.2, -0.3])
    assert (sp["roll"], sp["pitch"], sp["yaw"]) == pytest.approx((0.1, -0.2, 0.3))
    assert sp["thrust_body"] == pytest.approx([0.0, 0.0, -0.42])
    assert vehicle_rates_setpoint(0, 1.7, [0, 0, 0])["thrust_body"][2] == -1.0     # clipped


def test_commands():
    a = arm_command(0.0)
    assert a["command"] == VEHICLE_CMD_COMPONENT_ARM_DISARM and a["param1"] == 1.0
    o = offboard_mode_command(0.0)
    assert o["param1"] == 1.0 and o["param2"] == PX4_CUSTOM_MAIN_MODE_OFFBOARD


def test_odometry_round_trip_to_core_state():
    R = rot_from_rpy(0.1, -0.2, 1.0)
    p, v, w = np.array([3.0, -2.0, 5.0]), np.array([1.0, 0.5, -0.2]), np.array([0.3, -0.1, 0.05])
    odom = {"timestamp": 12_345_678, "position": enu_to_ned(p), "velocity": enu_to_ned(v),
            "q": quat_enu_flu_to_ned_frd(rot_to_quat(R)), "angular_velocity": flu_to_frd(w)}
    s = state_from_odometry(odom)
    assert s.t == pytest.approx(12.345678)
    assert np.allclose(s.p, p) and np.allclose(s.v, v) and np.allclose(s.R, R) and np.allclose(s.w, w)
    odom["position"] = np.array([math.nan, 0, 0])
    assert not state_from_odometry(odom).healthy


def test_px4_params_map_to_discovery_keys():
    p = params_from_px4({"CA_ROTOR_COUNT": 6, "CA_AIRFRAME_GEOM": 0, "BAT1_N_CELLS": 6, "GPS_1_CONFIG": 201,
                         "CAL_ACC0_ID": 123, "CAL_GYRO0_ID": 456, "CAL_MAG0_ID": 0})
    assert p["FRAME_TYPE"] == "hex_x" and p["MOT_COUNT"] == 6 and p["SENS_GNSS_EN"] == 1
    assert p["CAL_ACC_OK"] and not p["CAL_MAG_OK"]
