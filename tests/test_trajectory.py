import numpy as np
import pytest

from sar_autonomy.trajectory import Limits, Segment, Trajectory


def _sweep(traj, dt=0.005):
    ts = np.arange(0.0, traj.duration + 0.5, dt)
    s = [traj.sample(t) for t in ts]
    return ts, np.array([x.p for x in s]), np.array([x.v for x in s]), np.array([x.a for x in s])


@pytest.mark.parametrize("length", [0.5, 3.0, 40.0])
def test_segment_profile_respects_limits(length):
    lim = Limits(v_h=5.0, a_h=2.0)
    seg = Segment([0, 0, 1], [length, 0, 1], lim, 0.0, 0.0)
    ts = np.linspace(0, seg.duration, 2000)
    v = np.array([np.linalg.norm(seg.sample(t)[1]) for t in ts])
    a = np.array([np.linalg.norm(seg.sample(t)[2]) for t in ts])
    assert v.max() <= lim.v_h + 1e-9 and a.max() <= lim.a_h + 1e-9
    assert np.allclose(seg.sample(seg.duration)[0], [length, 0, 1])
    # velocity integrates to the path length
    assert np.trapezoid(v, ts) == pytest.approx(length, rel=1e-3)


def test_trajectory_limits_stops_and_continuity():
    lim = Limits(v_h=4.0, a_h=2.5, v_v=1.0, a_v=1.0)
    wps = [[0, 0, 0], [0, 0, 2], [20, 0, 2], [20, 8, 2], [0, 8, 3]]
    traj = Trajectory(wps, lim, yaw_mode="velocity")
    _ts, p, v, a = _sweep(traj)
    vh, vz = np.linalg.norm(v[:, :2], axis=1), np.abs(v[:, 2])
    assert vh.max() <= lim.v_h + 1e-9 and vz.max() <= lim.v_v + 1e-9
    assert np.linalg.norm(a[:, :2], axis=1).max() <= lim.a_h + 1e-9
    assert np.abs(a[:, 2]).max() <= lim.a_v + 1e-9
    assert np.abs(np.diff(p, axis=0)).max() < 0.05          # no position jumps
    for w in wps[1:-1]:                                       # rest at every corner
        k = np.argmin(np.linalg.norm(p - np.asarray(w, float), axis=1))
        assert np.linalg.norm(v[k]) < 0.05
    assert np.allclose(p[-1], wps[-1]) and np.allclose(v[-1], 0)


def test_yaw_follows_segments_with_dwell():
    traj = Trajectory([[0, 0, 1], [5, 0, 1], [5, 5, 1]], Limits(3.0, 2.0), yaw_mode="velocity", yaw_rate=1.0)
    assert traj.sample(traj.segments[0].t0 + 0.1).yaw == pytest.approx(0.0)
    assert traj.sample(traj.segments[1].t0 + 0.1).yaw == pytest.approx(np.pi / 2)
    assert len(traj.dwells) == 1 and traj.dwells[0][1] - traj.dwells[0][0] == pytest.approx(np.pi / 2)
