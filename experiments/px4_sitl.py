"""PX4 SITL + Gazebo backend for ``experiments/two_drone_trial.py --backend px4`` (BUILD_PLAN 2.6-2.8).

Linux / ROS 2 Jazzy only (run inside the Ubuntu 24.04 setup from scripts/setup_dev.sh, after
``python3 scripts/px4_sitl_assets.py``). Every flight gets a fresh vehicle on the ground, as in the
Python simulators: each call to :func:`make_fi` stops the previous PX4 + Gazebo + XRCE-DDS agent and
starts new ones with the requested airframe, model and world.

The autonomy talks to PX4 only through ``Px4DdsFlightInterface`` (uXRCE-DDS). Scoring uses Gazebo
ground truth (the model's pose from gz-transport) and the model's SDF parameters, never PX4 internals.
"""
from __future__ import annotations

import math
import os
import re
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import rclpy
from flight_interface_px4.px4_flight_interface import Px4DdsFlightInterface
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node

from sar_autonomy.sim import drone_a, drone_b

PX4_DIR = Path(os.environ.get("PX4_DIR", Path.home() / "src/PX4-Autopilot"))
BUILD = PX4_DIR / "build/px4_sitl_default"
LOG = Path(os.environ.get("SAR_SITL_LOG", "/tmp/sar_trial"))
G = 9.8                                   # PX4's Gazebo worlds use 9.8 m/s^2
ROTOR_MASS = 0.016076923076923075         # x500_base rotor link mass (kg), reused by sar_hex
WIND_WORLD = "sar_wind"


@dataclass
class Px4Airframe:
    """Ground truth for scoring, read off the Gazebo model (the autonomy never sees it)."""
    name: str
    autostart: int
    model: str
    mass: float
    n_motors: int
    f_max: float
    sensors: list = field(default_factory=list)
    latency: float = math.nan             # not a model parameter in Gazebo: identified only
    motor_tau: float = math.nan
    drag_quad: float = math.nan

    @property
    def u_hover(self) -> float:
        return self.mass * G / (self.n_motors * self.f_max)

    @property
    def thrust_to_weight(self) -> float:
        return self.n_motors * self.f_max / (self.mass * G)


def px4_drone_a() -> Px4Airframe:
    """PX4's x500 (2.0 kg body + 4 rotors, motorConstant 8.54858e-6 x 1000^2 rad^2/s^2), no GNSS."""
    return Px4Airframe("drone_a_x500_vio", 4050, "x500_vision", 2.0 + 4 * ROTOR_MASS, 4, 8.54858e-6 * 1000.0**2,
                       drone_a().sensors)


def px4_drone_b() -> Px4Airframe:
    """Generated sar_hex (4.1 kg body + 6 rotors, motorConstant 1.3e-5 x 1000^2), GNSS on."""
    return Px4Airframe("drone_b_sar_hex", 4051, "sar_hex", 4.1 + 6 * ROTOR_MASS, 6, 1.3e-5 * 1000.0**2,
                       drone_b().sensors)


RANDOM_AUTOSTART = 4060                   # 4060 + index: generated airframes for random_airframes.py
MAX_ROT = 1000.0                          # rad/s, as the x500


def px4_random(af, idx: int) -> Px4Airframe:
    """Write a Gazebo model and a PX4 airframe for one of random_airframes.py's TrueAirframes and return
    its scoring truth. Mass, inertia, rotor layout and spin, rotor thrust and motor lag come from `af`;
    sensing follows its sensor suite (GNSS -> PX4's GNSS + EKF2; none -> model odometry fused as
    external vision, the VIO / LIO stand-in). Latency and body drag are not Gazebo model parameters."""
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    import px4_sitl_assets as assets

    n, name = af.n_motors, f"sar_rand{idx:02d}"
    arm = float(np.mean(np.linalg.norm(af.rotor_xy, axis=1)))
    layout = [(float(x), float(y), bool(s > 0)) for (x, y), s in zip(af.rotor_xy, af.spin)]
    gnss = any(s.device_id.startswith("gnss") for s in af.sensors)
    # x500 rotor links weigh ROTOR_MASS each and sit on the arms: take them out of the body so the
    # model's total mass and inertia match af.
    base_mass = af.mass - n * ROTOR_MASS
    ixx = max(af.inertia[0] - n * ROTOR_MASS * arm**2 / 2, 0.5 * af.inertia[0])
    izz = max(af.inertia[2] - n * ROTOR_MASS * arm**2, 0.5 * af.inertia[2])
    gz = PX4_DIR / "Tools/simulation/gz/models" / name
    gz.mkdir(parents=True, exist_ok=True)
    (gz / "model.sdf").write_text(assets.multirotor_model(
        PX4_DIR, name, layout, base_mass, (ixx, ixx, izz), af.f_max / MAX_ROT**2, MAX_ROT, af.motor_tau,
        af.motor_tau, moment_constant=af.k_m,
        rotor_drag=assets.rotor_drag_coefficient(af.mass, n, af.f_max / MAX_ROT**2), odometry=not gnss))
    (gz / "model.config").write_text(assets.model_config(name, f"random airframe {af.name}"))
    gains = assets.rate_gains(n, af.f_max, arm, af.inertia[0], af.inertia[2], af.k_m, af.motor_tau)
    truth = Px4Airframe(af.name, RANDOM_AUTOSTART + idx, name, af.mass, n, af.f_max, list(af.sensors),
                        motor_tau=af.motor_tau)
    kind = {4: "Quadrotor x", 6: "Hexarotor x", 8: "Octorotor x"}[n]
    (BUILD / f"etc/init.d-posix/airframes/{truth.autostart}_gz_{name}").write_text(assets.multirotor_airframe(
        f"random airframe {af.name}", name, kind, layout, af.k_m, MAX_ROT, truth.u_hover, gnss, gains))
    return truth


def _rotate(q, v: np.ndarray) -> np.ndarray:
    """Rotate v by the unit quaternion q = (w, x, y, z)."""
    w, u = q[0], np.array(q[1:])
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


class GroundTruth:
    """The model's true position / velocity from Gazebo, relative to where it spawned (ENU)."""

    def __init__(self, world: str, model: str, extra_mass: float, af: Px4Airframe):
        self.name, self.m, self.g = model, af.mass + extra_mass, G
        self._lock = threading.Lock()
        self._p0 = None
        self._p, self._v, self._t = np.full(3, np.nan), np.zeros(3), None
        self.node, self.topic = GzNode(), f"/world/{world}/dynamic_pose/info"
        if not self.node.subscribe(Pose_V, self.topic, self._on_pose):
            raise RuntimeError("cannot subscribe to Gazebo poses")

    def _on_pose(self, msg: Pose_V) -> None:
        """Track base_link (the body, at its centre of mass), not the model frame: in PX4's x500
        family the model origin is at ground level, 0.24 m below the body, so its velocity picks up
        omega x 0.24 m (about 0.3 m/s while pitching hard to brake). dynamic_pose/info gives the
        model's world pose and base_link's pose relative to the model."""
        model = link = None
        for pose in msg.pose:
            if pose.name == self.name:
                model = pose
            elif pose.name == "base_link" and model is not None and link is None:
                link = pose
        if model is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        p = np.array([model.position.x, model.position.y, model.position.z])
        if link is not None:
            q = model.orientation
            p = p + _rotate((q.w, q.x, q.y, q.z), np.array([link.position.x, link.position.y, link.position.z]))
        with self._lock:
            if self._p0 is None:
                self._p0 = p.copy()
            p = p - self._p0
            if self._t is not None and t > self._t:
                self._v = (p - self._p) / (t - self._t)
            self._p, self._t = p, t

    @property
    def p(self) -> np.ndarray:
        with self._lock:
            return self._p.copy()

    @property
    def v(self) -> np.ndarray:
        with self._lock:
            return self._v.copy()


_PATTERNS = ("bin/px4 -d", "gz sim", "MicroXRCEAgent")


def _alive() -> bool:
    return any(subprocess.run(["pgrep", "-f", pat], capture_output=True, check=False).returncode == 0
               for pat in _PATTERNS)


def _kill() -> None:
    """Stop PX4, Gazebo and the agent: SIGTERM, then SIGKILL after 5 s; clear PX4's instance lock."""
    for sig in ("-TERM", "-KILL"):
        for pat in _PATTERNS:
            subprocess.run(["pkill", sig, "-f", pat], check=False)
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end and _alive():
            time.sleep(0.2)
        if not _alive():
            break
    for f in ("/tmp/px4_lock-0", "/tmp/px4-sock-0"):
        Path(f).unlink(missing_ok=True)
    time.sleep(0.5)


def read_params() -> dict:
    out = subprocess.run(["./bin/px4-param", "show"], cwd=BUILD, capture_output=True, text=True, timeout=20,
                         check=False).stdout
    vals = {}
    for k, v in re.findall(r"(\w+) \[\d+,\d+\] : (\S+)", out):
        try:
            vals[k] = float(v)
        except ValueError:
            pass
    return vals


class Session:
    """One PX4 SITL + Gazebo + agent instance with the vehicle sitting at the origin."""
    count = 0

    def __init__(self, af: Px4Airframe, wind: bool = False, extra_mass: float = 0.0):
        Session.count += 1
        self.n = Session.count
        model = af.model + ("_payload" if extra_mass else "")
        world = WIND_WORLD if wind else "default"
        LOG.mkdir(parents=True, exist_ok=True)
        _kill()
        tag = f"{self.n:02d}_{model}{'_wind' if wind else ''}"
        self._logs = [open(LOG / f"{tag}_agent.log", "w"), open(LOG / f"{tag}_px4.log", "w")]  # noqa: SIM115
        self.agent = subprocess.Popen(["MicroXRCEAgent", "udp4", "-p", "8888"], stdout=self._logs[0],
                                      stderr=subprocess.STDOUT, start_new_session=True)
        for f in BUILD.glob("rootfs/parameters*"):
            f.unlink()
        env = dict(os.environ, HEADLESS="1", PX4_SYS_AUTOSTART=str(af.autostart), PX4_SIM_MODEL=f"gz_{model}",
                   PX4_GZ_WORLD=world)
        self.log_path = LOG / f"{tag}_px4.log"
        self.px4 = subprocess.Popen(["./bin/px4", "-d"], cwd=BUILD, env=env, stdout=self._logs[1],
                                    stderr=subprocess.STDOUT, start_new_session=True)
        self._wait_log("Startup script returned successfully", 120)
        self.truth = GroundTruth(world, f"{model}_0", extra_mass, af)
        self.node = Node(f"sar_trial_{self.n}")
        devices = [{"bus": s.bus, "id": s.device_id} for s in af.sensors]
        self.fi = Px4DdsFlightInterface(self.node, params_source=read_params, devices=devices)
        # Wait for odometry + Gazebo truth, then for PX4's preflight checks. Those are evaluated for the
        # current mode (Hold, which needs a global position), so drone A without GNSS never passes them
        # here; it arms directly into offboard, which only needs local position. Cap that wait at 20 s.
        t0 = time.monotonic()
        while time.monotonic() - t0 < 90 and not (self.fi.state_valid and np.all(np.isfinite(self.truth.p))):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if not self.fi.state_valid:
            raise RuntimeError(f"no PX4 odometry after 90 s; see {self.log_path}")
        while time.monotonic() - t0 < 20 and not self.fi.ready:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        print(f"  [sitl #{self.n}] {model} in world '{world}' ready", flush=True)

    def _wait_log(self, text: str, timeout: float) -> None:
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if text in self.log_path.read_text(errors="ignore"):
                time.sleep(3.0)
                return
            if self.px4.poll() is not None:
                break
            time.sleep(0.5)
        raise RuntimeError(f"PX4 did not start; see {self.log_path}")

    def close(self) -> None:
        self.truth.node.unsubscribe(self.truth.topic)
        self.node.destroy_node()
        _kill()
        for f in self._logs:
            f.close()


_current: Session | None = None


def make_fi(af: Px4Airframe, seed: int = 1, wind=None, gust_std=None, extra_mass: float = 0.0):
    """Same signature as the simulators' make_fi: (flight interface, truth handle with .p/.v/.m/.g).
    `wind` selects the sar_wind world (4 m/s + gusts, fixed in the world file); `seed` is unused
    (Gazebo's noise is not seedable per run)."""
    global _current
    if not rclpy.ok():
        rclpy.init()
    if _current is not None:
        _current.close()
    _current = Session(af, wind=wind is not None, extra_mass=extra_mass)
    return _current.fi, _current.truth


def shutdown() -> None:
    global _current
    if _current is not None:
        _current.close()
        _current = None
    if rclpy.ok():
        rclpy.shutdown()
