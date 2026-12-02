"""Watch the autonomy stack fly in MuJoCo: live 3-D viewer and/or an MP4 recording.

The autonomy code runs exactly as in the experiments; this script only hooks the
flight interface's cycle to draw the scene (flown path, the drone, confirmed victims).

Scenes:
  course    Drone A crosses unknown obstacle course 0 with its depth camera (~35 s)
  building  Drone A searches building 0 for 4 people and flies home (~10 min sim)
  field     Drone B searches an open field from 30 m with thermal, 3 m/s wind (~5 min sim)

    python experiments/watch_mujoco.py                          # building, live viewer, 4x speed
    python experiments/watch_mujoco.py --scene course --speed 1
    python experiments/watch_mujoco.py --scene building --record results/building.mp4 --no-viewer

Close the viewer window to stop. Recordings are not committed (see .gitignore).
"""
from __future__ import annotations

import argparse
import itertools
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))


class Stop(Exception):
    """Raised from the cycle hook to end the run early (window closed / time limit)."""


# ----------------------------------------------------------------------------- scenes
def scene_course():
    from phase3_navigation import identified_model, setup

    from sar_autonomy.sim import drone_a
    from sar_autonomy.sim.worlds import obstacle_course
    sc = obstacle_course(0)
    fi, pl, nav, _ = setup(drone_a(), sc, identified_model(), math.inf, 0)

    def run():
        nav.takeoff()
        nav.goto(sc.goal[:2], max_replans=40)
        pl.land()

    cam = {"kind": "track", "distance": 16.0, "azimuth": 110.0, "elevation": -62.0}
    return fi, run, None, cam, [np.r_[sc.goal[:2], 1.5]], 0.04, "Obstacle course 0 · Drone A · depth camera only"


def scene_mission(kind: str):
    from sar_scenarios import model_for

    from sar_autonomy.discovery import discover, load_descriptor
    from sar_autonomy.flight_interface_mujoco import MujocoFlightInterface
    from sar_autonomy.gcs import GroundStation
    from sar_autonomy.sar_mission import SarConfig, SarMission
    from sar_autonomy.sim import drone_a, drone_b
    from sar_autonomy.sim.worlds import building, open_field
    if kind == "building":
        af, desc, sc = drone_a(), load_descriptor(ROOT / "airframes" / "drone_a.yaml"), building(0)
        cfg = SarConfig("indoor", sc.bounds, tuple(sc.start[:2]), 1.2, time_budget=600, entry=(3.0, 1.5))
        kw = {}
        x0, y0, x1, y1 = sc.bounds
        cam = {"kind": "fixed", "lookat": ((x0 + x1) / 2, (y0 + y1) / 2 + 0.5, 0.0), "distance": 36.0,
                   "azimuth": 90.0, "elevation": -62.0}
        title, r = "Indoor search · building 0 · Drone A (depth + RGB)", 0.05
    else:
        af, desc, sc = drone_b(), load_descriptor(ROOT / "airframes" / "drone_b.yaml"), open_field(0)
        cfg = SarConfig("outdoor", sc.bounds, tuple(sc.start[:2]), 30.0, time_budget=900, map_res=1.0)
        kw = {"wind": (3.0, 1.0, 0.0), "gust_std": 0.8}
        x0, y0, x1, y1 = sc.bounds
        cam = {"kind": "fixed", "lookat": ((x0 + x1) / 2, (y0 + y1) / 2 - 8, 0.0), "distance": 150.0,
                   "azimuth": 90.0, "elevation": -50.0}
        title, r = "Outdoor search · open field 0 · Drone B (thermal) · 3 m/s wind", 0.4
    vm = model_for(af, desc)
    fi = MujocoFlightInterface(af, world=sc.world, descriptor=desc, p0=tuple(sc.start),
                               indoor_regions=sc.indoor_regions, seed=0, **kw)
    m = discover(fi, desc)
    vm = vm.copy(d_sense=m.d_sense_m, perception_latency=m.perception_latency_s)
    gcs = GroundStation()
    mis = SarMission(fi, m, vm, desc, cfg, gcs)
    return fi, mis.run, gcs, cam, [], r, title


# ----------------------------------------------------------------------------- drawing
def add_sphere(scn, pos, radius, rgba) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([radius, 0, 0]),
                        np.asarray(pos, float), np.eye(3).ravel(), np.asarray(rgba, np.float32))
    scn.ngeom += 1


def add_segment(scn, a, b, width, rgba) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                        np.asarray(rgba, np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, np.asarray(a, float), np.asarray(b, float))
    scn.ngeom += 1


def draw_overlays(scn, trail, drone_p, r, victims, goals) -> None:
    for a, b in itertools.pairwise(trail):
        add_segment(scn, a, b, r, (0.15, 0.5, 0.95, 1.0))
    for g in goals:
        add_sphere(scn, g, 6 * r, (1.0, 0.55, 0.1, 0.6))
    for v in victims:
        add_sphere(scn, v, 6 * r, (0.1, 0.8, 0.3, 0.85))
    add_sphere(scn, drone_p, 8 * r, (1.0, 0.85, 0.1, 0.4))       # halo so a small drone stays visible


def set_camera(cam: mujoco.MjvCamera, spec: dict, body_id: int) -> None:
    if spec["kind"] == "track":
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = body_id
    else:
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = spec["lookat"]
    cam.distance, cam.azimuth, cam.elevation = spec["distance"], spec["azimuth"], spec["elevation"]


def hud(frame: np.ndarray, lines: list[str]) -> np.ndarray:
    from PIL import Image, ImageDraw, ImageFont
    im = Image.fromarray(frame)
    d = ImageDraw.Draw(im, "RGBA")
    try:
        font = ImageFont.truetype("segoeui.ttf", 22)
    except OSError:
        font = ImageFont.load_default()
    h = 14 + 30 * len(lines)
    d.rectangle((0, 0, im.width, h), fill=(10, 12, 16, 170))
    for i, s in enumerate(lines):
        d.text((16, 8 + 30 * i), s, fill=(240, 240, 240, 255), font=font)
    return np.asarray(im)


# ----------------------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", choices=["course", "building", "field"], default="building")
    ap.add_argument("--speed", type=float, default=4.0, help="playback speed vs real time (viewer and video)")
    ap.add_argument("--no-viewer", action="store_true")
    ap.add_argument("--record", type=Path, help="write an MP4 here")
    ap.add_argument("--max-time", type=float, default=math.inf, help="stop after this much simulated time (s)")
    ap.add_argument("--size", default="1280x720")
    a = ap.parse_args()

    fi, run, gcs, cam_spec, goals, r, title = scene_course() if a.scene == "course" else scene_mission(a.scene)
    sim = fi.sim
    model, data = sim.model, sim.data
    W, H = map(int, a.size.split("x"))
    model.vis.global_.offwidth, model.vis.global_.offheight = max(W, 640), max(H, 480)
    # the world has no lights of its own: brighten the headlight and lift the ground colour
    model.vis.headlight.ambient[:] = 0.45
    model.vis.headlight.diffuse[:] = 0.65
    model.vis.headlight.specular[:] = 0.1
    model.geom_rgba[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ground")] = (0.62, 0.68, 0.58, 1.0)

    viewer = None
    if not a.no_viewer:
        viewer = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
        set_camera(viewer.cam, cam_spec, sim.body_id)
    renderer = writer = None
    if a.record:
        import imageio.v2 as imageio
        a.record.parent.mkdir(parents=True, exist_ok=True)
        renderer = mujoco.Renderer(model, H, W)
        rcam = mujoco.MjvCamera()
        set_camera(rcam, cam_spec, sim.body_id)
        writer = imageio.get_writer(a.record, fps=30, quality=8, macro_block_size=8)

    trail: list[np.ndarray] = []
    state = {"next_trail": 0.0, "next_view": 0.0, "next_frame": 0.0, "wall0": time.perf_counter(), "t0": sim.t}
    z_mark = 3.0 if a.scene == "field" else 1.6

    def victims_xy():
        return [np.array([d["x"], d["y"], z_mark]) for d in (gcs.detections if gcs else [])]
    orig = fi.wait_next_cycle

    def hooked():
        orig()
        t = sim.t
        if t > a.max_time:
            raise Stop
        if t >= state["next_trail"]:
            trail.append(sim.p.copy() + np.array([0, 0, 0.05]))
            if len(trail) > 4000:
                del trail[::2]
            state["next_trail"] = t + 0.1
        if viewer is not None and t >= state["next_view"]:
            if not viewer.is_running():
                raise Stop
            ahead = (t - state["t0"]) / a.speed - (time.perf_counter() - state["wall0"])
            if ahead > 0:
                time.sleep(ahead)
            with viewer.lock():
                viewer.user_scn.ngeom = 0
                draw_overlays(viewer.user_scn, trail, sim.p, r, victims_xy(), goals)
            viewer.sync()
            state["next_view"] = t + a.speed / 60.0
        if writer is not None and t >= state["next_frame"]:
            renderer.update_scene(data, rcam)
            draw_overlays(renderer.scene, trail, sim.p, r, victims_xy(), goals)
            frame = renderer.render()
            ev = gcs.events[-1]["text"] if gcs and gcs.events else ""
            spd = float(np.linalg.norm(sim.v[:2]))
            n_v = len(gcs.detections) if gcs else 0
            lines = [title, f"t = {t:6.1f} s   ·   ground speed {spd:4.1f} m/s   ·   {a.speed:g}x"
                     + (f"   ·   victims confirmed {n_v}" if gcs else "")]
            if ev:
                lines.append(ev[:110])
            writer.append_data(hud(frame, lines))
            state["next_frame"] = t + a.speed / 30.0

    fi.wait_next_cycle = hooked
    print(f"{title}\nrunning at {a.speed:g}x real time" + ("; close the viewer window to stop" if viewer else ""))
    try:
        run()
        print(f"mission finished at t = {sim.t:.1f} s")
        if viewer is not None:                      # keep the final scene up until the window is closed
            while viewer.is_running():
                viewer.sync()
                time.sleep(0.05)
    except Stop:
        print(f"stopped at t = {sim.t:.1f} s")
    finally:
        if writer is not None:
            writer.close()
            print("wrote", a.record)
        if viewer is not None:
            viewer.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
