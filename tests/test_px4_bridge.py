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
    CyclePacer,
    arm_command,
    offboard_control_mode,
    offboard_mode_command,
    params_from_px4,
    predict_state,
    so3_exp,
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


def test_predict_state_extrapolates_and_turns():
    from sar_autonomy.flight_interface import VehicleState
    st = VehicleState(1.0, np.zeros(3), np.array([4.0, 0.0, 0.0]), np.eye(3), np.zeros(3), np.zeros(3))
    out = predict_state(st, 0.2, [1.0, 0.0, 0.0], rates_flu=[0.0, 0.0, 0.5])
    assert out.t == pytest.approx(1.2)
    assert out.p == pytest.approx([0.8 + 0.02, 0.0, 0.0]) and out.v == pytest.approx([4.2, 0.0, 0.0])
    assert np.allclose(out.R, rot_from_rpy(0.0, 0.0, 0.1))
    assert np.allclose(so3_exp([0.3, -0.2, 0.1]) @ so3_exp([-0.3, 0.2, -0.1]), np.eye(3))
    assert predict_state(st, 0.0, np.zeros(3)) is st


def _run(pacer, odom_times, wall_of, n_cycles, step=0.001):
    """Drive a pacer in fake wall time; odometry stamped t_v is delivered at wall_of(t_v)."""
    pending = list(odom_times)
    t_wall, out = wall_of(pending[0]), []
    while pending and wall_of(pending[0]) <= t_wall:
        pacer.on_odom(pending[0], wall_of(pending.pop(0)))
    for _ in range(n_cycles):
        pacer.begin()
        while True:
            while pending and wall_of(pending[0]) <= t_wall:
                pacer.on_odom(pending[0], wall_of(pending.pop(0)))
            kind = pacer.poll(t_wall)
            if kind:
                break
            t_wall += step
        pacer.finish(kind)
        out.append((round(pacer.cycle_t, 4), kind, round(t_wall, 4)))
    return out


def test_pacer_follows_odometry_on_its_grid():
    odom = np.round(np.cumsum([0.008, 0.012] * 200), 3)            # EKF2's 8/12 ms rhythm
    out = _run(CyclePacer(), odom, lambda t: t + 0.001, 50)
    assert all(k == "odom" for _, k, _ in out)
    assert np.allclose(np.diff([c for c, _, _ in out]), 0.01)


def test_pacer_predicts_through_a_gap_then_resumes():
    odom = [t for t in np.round(np.arange(0.0, 2.0, 0.004), 3) if not 0.5 < t < 0.7]   # 0.2 s gap
    out = _run(CyclePacer(), odom, lambda t: t + 0.001, 120)
    pred = [c for c, k, _ in out if k == "predict"]
    assert pred and min(pred) > 0.5 and max(pred) < 0.71
    assert np.allclose(np.diff([c for c, _, _ in out]), 0.01)       # no hole in the cycle grid
    walls = np.array([w for _, _, w in out])
    assert np.diff(walls).max() < 0.03                             # setpoints kept flowing
    assert out[-1][1] == "odom"


def test_pacer_stops_predicting_past_the_horizon():
    odom = list(np.round(np.arange(0.0, 0.3, 0.004), 3))
    pc = CyclePacer(max_predict=0.1)
    _run(pc, odom, lambda t: t, 30)                                 # all odometry delivered
    kinds = []
    for _ in range(20):                                             # then it stops for good
        pc.begin()
        kinds.append(pc.poll(5.0))
        if kinds[-1] is None:
            break
        pc.finish(kinds[-1])
    assert kinds[-1] is None and kinds.count("predict") in (9, 10)  # 0.1 s horizon, then block
    assert 0.09 < pc.max_ahead <= 0.1 + 1e-9
