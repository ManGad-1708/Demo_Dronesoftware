"""Unit tests for mapping, planning, perception, SAR perception, behaviour tree and GCS."""
import math

import numpy as np
import pytest

from sar_autonomy import bt
from sar_autonomy.control import rot_from_rpy
from sar_autonomy.gcs import GroundStation, OperatorCommand
from sar_autonomy.mapping import CoverageGrid, OccupancyGrid2D
from sar_autonomy.perception import VisibilityEstimator
from sar_autonomy.perception_sar import ThermalPersonDetector, VictimTracker, geolocate
from sar_autonomy.planning import (
    GridPlanner,
    frontiers,
    select_frontier,
    vehicle_radius,
)
from sar_autonomy.sensors import (
    Detection,
    Extrinsics,
    RangeImage,
    ThermalImage,
    camera_rays,
)


def _wall_grid():
    """10 x 10 m map with a wall at x = 5 from y = 0 to 8 (gap at the top)."""
    g = OccupancyGrid2D((0, 0, 10, 10), res=0.2)
    origin = np.array([2.0, 5.0, 1.0])
    ys = np.linspace(0.0, 8.0, 200)
    wall = np.c_[np.full_like(ys, 5.0), ys, np.full_like(ys, 1.0)]
    for _ in range(3):
        g.integrate(origin, wall)
        floor = np.c_[np.random.default_rng(0).uniform(0, 4.8, (400, 2)), np.zeros(400)]
        g.integrate(origin, floor)
    return g


def test_occupancy_marks_wall_and_free_space():
    g = _wall_grid()
    assert g.occupied[g.cell([5.0, 4.0])] and g.free[g.cell([3.0, 4.0])]
    assert g.unknown[g.cell([8.0, 4.0])]                       # behind the wall: never seen
    assert g.distance_at(np.array([[4.0, 4.0]]))[0] == pytest.approx(1.0, abs=0.25)


def test_planner_goes_around_the_wall_with_clearance():
    g = _wall_grid()
    pl = GridPlanner(g, r_safe=0.5)
    res = pl.plan([2.0, 2.0], [8.0, 2.0])
    assert res.ok
    pts = np.vstack([np.linspace(a, b, 20) for a, b in zip(res.waypoints[:-1], res.waypoints[1:])])
    assert pts[:, 1].max() > 8.0                               # through the gap above the wall
    assert g.distance_at(pts).min() >= 0.5 - 1e-6
    assert len(res.waypoints) <= 5                             # shortcut to a few corners


def test_tight_passage_mode():
    g = OccupancyGrid2D((0, 0, 10, 6), res=0.2)
    o = np.array([2.0, 3.0, 1.0])
    for y0, y1 in ((0.0, 2.6), (3.4, 6.0)):                    # 0.8 m gap at y = 3
        ys = np.linspace(y0, y1, 100)
        for _ in range(3):
            g.integrate(o, np.c_[np.full_like(ys, 5.0), ys, np.ones_like(ys)])
    pl = GridPlanner(g, r_safe=0.5)
    assert not pl.plan([2, 3], [8, 3]).ok                      # normal clearance: no way through
    assert pl.plan([2, 3], [8, 3], r_block=0.3).ok             # tight-passage mode: squeezes through


def test_frontiers_and_selection():
    g = _wall_grid()
    region = np.ones((g.nx, g.ny), bool)
    fr = frontiers(g, 0.4, region)
    assert fr
    f = select_frontier(fr, np.array([2.0, 5.0]), 3.0, [])
    assert f is not None and g.free[g.cell(f.target)]
    assert select_frontier(fr, np.array([2.0, 5.0]), 3.0, [np.r_[x.target, 0.0] for x in fr]) is None


def test_vehicle_radius_from_descriptor():
    assert vehicle_radius({"airframe": {"prop_diameter_in": 5}}) == pytest.approx(0.1905)
    assert vehicle_radius({"airframe": {"radius_m": 0.3}}) == 0.3
    assert vehicle_radius({}) == 0.5


def test_coverage_grid():
    c = CoverageGrid((0, 0, 10, 10), res=1.0)
    c.mark(np.array([[0.5, 0.5], [5.5, 5.5], [20, 20]]))
    assert c.fraction() == pytest.approx(0.02)


def _floor_frame(height, visibility, rng):
    dirs = camera_rays(48, 32, 87.0, 58.0)
    R_cam = rot_from_rpy(0, math.radians(30), 0)              # tilted down so it sees the floor
    dw = dirs @ R_cam.T
    r = np.where(dw[:, 2] < -1e-3, height / -dw[:, 2], np.nan)
    r[r > 10.0] = np.nan
    keep = rng.random(len(r)) < np.exp(-2 * np.nan_to_num(r) / visibility)
    r[~keep] = np.nan
    return RangeImage(0.0, "depth_camera", dirs, r, 10.0), R_cam


def test_visibility_drops_in_fog():
    rng = np.random.default_rng(0)
    clear, R = _floor_frame(1.5, 1e9, rng)
    fog, _ = _floor_frame(1.5, 3.0, rng)
    ve = VisibilityEstimator(5.0, Extrinsics(np.zeros(3), R))
    ve.update(clear, np.eye(3), 1.5, None)
    d_clear = ve.d_sense
    ve2 = VisibilityEstimator(5.0, Extrinsics(np.zeros(3), R))
    ve2.update(fog, np.eye(3), 1.5, None)
    assert d_clear == 5.0 and ve2.d_sense < 3.0


def _thermal_scene(person_temp=33.0, hot=None):
    T = np.full((64, 80), 18.0) + np.random.default_rng(0).normal(0, 0.3, (64, 80))
    T[30:32, 38:43] = person_temp                              # ~5 x 2 px person at 30 m
    if hot:
        T[5:20, 5:25] = hot                                    # a car-sized hot object
    return ThermalImage(0.0, T, 50.0, 40.0)


def test_thermal_detector_finds_person_rejects_hot_object():
    det = ThermalPersonDetector()
    d = det.detect(_thermal_scene(hot=45.0), range_m=30.0)
    assert len(d) == 1
    c0, r0, _c1, _r1 = d[0].bbox
    assert 37 <= c0 <= 39 and 29 <= r0 <= 31 and d[0].confidence > 0.6


def test_geolocate_straight_down():
    ext = Extrinsics.from_list([0, 0, 0, 0, math.pi / 2, 0])  # looking down
    det = Detection(0.0, "thermal", (39, 31, 41, 33), 0.9, (64, 80), 50.0, 40.0)
    p = geolocate(det, ext, np.array([10.0, 20.0, 30.0]), np.eye(3), target_h=0.0)
    assert np.allclose(p[:2], [10.0, 20.0], atol=0.6) and p[2] == pytest.approx(0.0)


def test_tracker_needs_repeats_and_two_viewpoints():
    tr = VictimTracker(min_hits=4, min_conf=0.6, min_baseline=2.0)
    p = np.array([5.0, 5.0, 0.0])
    for k in range(6):                                         # same viewpoint: never confirmed
        tr.add(p, 0.9, np.array([0.0, 0.0, 30.0]), "thermal", k * 0.1)
    assert not tr.confirmed() and tr.candidates()
    tr.add(p + 0.2, 0.9, np.array([3.0, 0.0, 30.0]), "thermal", 1.0)
    assert len(tr.confirmed()) == 1
    tr.add(np.array([40.0, 5.0, 0.0]), 0.5, np.array([0.0, 0.0, 30.0]), "rgb", 2.0)
    assert len(tr.candidates()) == 0                           # a one-off detection is not a candidate


def test_tracker_merges_duplicate_confirmations():
    tr = VictimTracker(gate=2.5, min_hits=2, min_conf=0.5, min_baseline=1.0)
    for k, x in enumerate([5.0, 5.2]):
        tr.add(np.array([x, 5, 0]), 0.9, np.array([0, 0, 1.0]), "rgb", k)
        tr.add(np.array([x, 5, 0]), 0.9, np.array([2, 0, 1.0]), "rgb", k)
    assert len(tr.confirmed()) == 1


def test_behaviour_tree_priorities():
    log = []
    bb = {"battery": False, "steps": 0}
    tree = bt.Selector("root", [
        bt.Sequence("battery", [bt.Condition("low?", lambda b: b["battery"]),
                                bt.Action("rth", lambda b: (log.append("rth"), bt.SUCCESS)[1])]),
        bt.Action("search", lambda b: (log.append("search"), b.__setitem__("steps", b["steps"] + 1),
                                       bt.RUNNING)[2]),
    ])
    assert tree.tick(bb) == bt.RUNNING and log == ["search"]
    bb["battery"] = True                                       # monitor fires: pre-empts search
    assert tree.tick(bb) == bt.SUCCESS and log[-1] == "rth"
    assert bt.Inverter("not", bt.Condition("c", lambda b: True)).tick({}) == bt.FAILURE


def test_gcs_commands_need_the_link(tmp_path):
    g = GroundStation()
    g.command(OperatorCommand("goto", (1.0, 2.0)))
    g.command(OperatorCommand("rtl", t_issue=5.0))
    g.link_up = False
    assert g.poll(0.0) is None                                 # no link, nothing gets through
    g.link_up = True
    assert g.poll(0.0).kind == "goto" and g.poll(1.0) is None and g.poll(6.0).kind == "rtl"
    g.log(1.0, "x", "hello")
    g.export_html(tmp_path / "r.html", "test", truth_victims=[[1, 2]], bounds=(0, 0, 5, 5))
    assert "hello" in (tmp_path / "r.html").read_text(encoding="utf-8")
