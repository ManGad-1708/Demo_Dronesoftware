"""MuJoCo physics backend: a drop-in replacement for ``MultirotorSim``.

This takes the place of Gazebo/PX4 SITL on this machine: a second, independent
physics engine with its own rigid-body integrator, contact model and actuator
dynamics, plus a 3-D world (buildings, obstacles, people) that the sensor models
in ``mujoco_sensors`` ray-cast against.

Exposes the same attributes as ``MultirotorSim`` (t, dt, p, v, R, w, a_world,
on_ground, m, af, A, step(f_cmd)), so ``SimFirmware`` and ``SimFlightInterface``
work unchanged on top of it.

* rotors: site actuators, thrust along body +z plus yaw reaction torque, motor lag
  as a MuJoCo first-order ``filter`` actuator (time constant = true motor_tau)
* drag: quadratic in air-relative velocity (wind + Ornstein-Uhlenbeck gusts),
  applied as an external force (the same law as the numpy simulator, so the
  identified drag can be scored against truth)
* collisions: any contact between the drone's frame and the world is recorded

World frame ENU, body FLU (MuJoCo's own convention is the same: z up).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .airframe import G, TrueAirframe
from .dynamics import allocation_matrix


# --------------------------------------------------------------------------- world description
@dataclass
class Box:
    pos: tuple[float, float, float]
    size: tuple[float, float, float]          # half-sizes
    yaw: float = 0.0
    temp_c: float | None = None               # surface temperature for the thermal model
    rgba: tuple[float, float, float, float] = (0.7, 0.7, 0.72, 1.0)
    name: str = ""


@dataclass
class Person:
    """A person lying (or sitting) on the ground: capsule torso + sphere head."""
    pos: tuple[float, float]
    yaw: float = 0.0
    temp_c: float = 33.0                      # clothed body surface
    z: float = 0.0                            # floor height
    name: str = ""


@dataclass
class WorldSpec:
    boxes: list[Box] = field(default_factory=list)
    people: list[Person] = field(default_factory=list)
    ground_temp_c: float = 18.0
    ambient_temp_c: float = 15.0
    size: float = 400.0                       # ground plane half-extent, m


# --------------------------------------------------------------------------- MJCF
def build_mjcf(af: TrueAirframe, world: WorldSpec, p0=(0.0, 0.0, 0.0), yaw0: float = 0.0,
               dt: float = 0.002) -> str:
    arm = float(np.max(np.linalg.norm(af.rotor_xy, axis=1)))
    body_r = 0.35 * arm
    gear_h = 0.06 + 0.15 * arm
    I = af.inertia
    hz = yaw0 / 2
    quat = f"{math.cos(hz)} 0 0 {math.sin(hz)}"
    x0, y0, z0 = p0
    s = [f'<mujoco model="sar_{af.name}">',
         f'<option timestep="{dt}" integrator="implicitfast" gravity="0 0 -{G}"/>',
         '<compiler angle="radian"/>',
         '<visual><global offwidth="640" offheight="480"/></visual>',
         '<default><geom friction="0.8 0.02 0.002" solref="0.01 1"/></default>',
         '<worldbody>',
         f'<geom name="ground" type="plane" size="{world.size} {world.size} 0.1" rgba="0.45 0.5 0.42 1"/>']
    for i, b in enumerate(world.boxes):
        hy = b.yaw / 2
        nm = b.name or f"box{i}"
        s.append(f'<geom name="{nm}" type="box" pos="{b.pos[0]} {b.pos[1]} {b.pos[2]}" '
                 f'size="{b.size[0]} {b.size[1]} {b.size[2]}" quat="{math.cos(hy)} 0 0 {math.sin(hy)}" '
                 f'rgba="{" ".join(map(str, b.rgba))}"/>')
    for i, p in enumerate(world.people):
        nm = p.name or f"person{i}"
        c, sn = math.cos(p.yaw), math.sin(p.yaw)
        # torso along the person's heading, lying on the floor
        x1, y1 = p.pos[0] - 0.55 * c, p.pos[1] - 0.55 * sn
        x2, y2 = p.pos[0] + 0.45 * c, p.pos[1] + 0.45 * sn
        hx, hy_ = p.pos[0] + 0.78 * c, p.pos[1] + 0.78 * sn
        z = p.z + 0.16
        s.append(f'<geom name="{nm}_torso" type="capsule" fromto="{x1} {y1} {z} {x2} {y2} {z}" size="0.16" '
                 f'rgba="0.25 0.3 0.55 1" contype="0" conaffinity="0"/>')
        s.append(f'<geom name="{nm}_head" type="sphere" pos="{hx} {hy_} {p.z + 0.11}" size="0.11" '
                 f'rgba="0.85 0.7 0.6 1" contype="0" conaffinity="0"/>')
    s.append(f'<body name="drone" pos="{x0} {y0} {z0 + gear_h}" quat="{quat}">')
    s.append('<freejoint name="root"/>')
    s.append(f'<inertial pos="0 0 0" mass="{af.mass}" diaginertia="{I[0]} {I[1]} {I[2]}"/>')
    s.append(f'<geom name="frame" type="cylinder" size="{body_r} 0.03" rgba="0.15 0.15 0.15 1" '
             'contype="1" conaffinity="1" mass="0"/>')
    for i, (x, y) in enumerate(af.rotor_xy):
        s.append(f'<geom name="arm{i}" type="capsule" fromto="0 0 0 {x} {y} 0" size="{0.012 + 0.02 * arm}" '
                 'rgba="0.2 0.2 0.2 1" mass="0"/>')
        s.append(f'<geom name="prop{i}" type="cylinder" pos="{x} {y} 0.03" size="{0.5 * arm} 0.004" '
                 f'rgba="{"0.8 0.2 0.2" if af.spin[i] > 0 else "0.2 0.2 0.8"} 0.35" mass="0"/>')
        s.append(f'<site name="rotor{i}" pos="{x} {y} 0.03"/>')
    for k, ang in enumerate(np.deg2rad([45, 135, 225, 315])):
        gx, gy = 0.7 * arm * math.cos(ang), 0.7 * arm * math.sin(ang)
        s.append(f'<geom name="gear{k}" type="sphere" pos="{gx} {gy} {-gear_h + 0.012}" size="0.012" '
                 'rgba="0.1 0.1 0.1 1" mass="0"/>')
    s.append('<site name="imu" pos="0 0 0"/>')
    s.append('</body></worldbody><actuator>')
    for i, sp in enumerate(af.spin):
        s.append(f'<general name="m{i}" site="rotor{i}" dyntype="filter" dynprm="{af.motor_tau}" '
                 f'gaintype="fixed" gainprm="{af.f_max}" biastype="none" ctrllimited="true" ctrlrange="0 1" '
                 f'gear="0 0 1 0 0 {-sp * af.k_m}"/>')
    s.append('</actuator></mujoco>')
    return "\n".join(s)


# --------------------------------------------------------------------------- simulator
class MujocoMultirotorSim:
    def __init__(self, af: TrueAirframe, world: WorldSpec | None = None, dt: float = 0.002,
                 p0=(0.0, 0.0, 0.0), yaw0: float = 0.0, airborne: bool = False, wind=(0.0, 0.0, 0.0),
                 gust_std: float = 0.0, extra_mass: float = 0.0, seed: int = 0,
                 battery_wh: float | None = None, battery_frac: float = 1.0):
        self.af = af
        self.world = world or WorldSpec()
        self.dt = dt
        self.m = af.mass + extra_mass
        self.A = allocation_matrix(af.rotor_xy, af.spin, af.k_m)
        self.wind_mean = np.asarray(wind, float)
        self.gust_std = gust_std
        self.rng = np.random.default_rng(seed)
        self.gust = np.zeros(3)
        self.xml = build_mjcf(af, self.world, p0=p0, yaw0=yaw0, dt=dt)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        mdl = self.model
        bid = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "drone")
        if extra_mass:                                   # unannounced payload
            mdl.body_mass[bid] += extra_mass
        self.data = mujoco.MjData(mdl)
        self.body_id = bid
        self.drone_geoms = {g for g in range(mdl.ngeom) if mdl.geom_bodyid[g] == bid}
        self.gear_geoms = {mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_GEOM, f"gear{k}") for k in range(4)}
        self.ground_geom = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_GEOM, "ground")
        if airborne:
            self.data.qpos[2] = max(self.data.qpos[2], p0[2])
            hover = self.m * G / (af.n_motors * af.f_max)
            self.data.act[:] = hover
            self.data.ctrl[:] = hover
        mujoco.mj_forward(mdl, self.data)
        self.collisions: list[tuple[float, str]] = []
        self.a_world = np.zeros(3)
        self._v_prev = self.v.copy()
        self._gear_offset = float(self.data.qpos[2] - p0[2])   # report the feet, like MultirotorSim
        self.t = 0.0
        # battery: induced (momentum-theory) power of each rotor / figure of merit + avionics
        arm = float(np.max(np.linalg.norm(af.rotor_xy, axis=1)))
        disk = math.pi * (0.5 * arm) ** 2
        self._k_power = 1.0 / (math.sqrt(2 * 1.225 * disk) * 0.6)
        self.p_avionics = 8.0 + 3.0 * self.m
        hover_power = self.hover_power()
        self.battery_wh = battery_wh if battery_wh is not None else hover_power * 20.0 / 60.0   # ~20 min
        self.energy_wh = self.battery_wh * battery_frac
        self.power_w = 0.0

    def hover_power(self) -> float:
        f = self.m * G / self.af.n_motors
        return self.af.n_motors * self._k_power * f ** 1.5 + self.p_avionics

    def battery(self) -> dict:
        frac = max(0.0, self.energy_wh / self.battery_wh)
        cells = self.af.battery_cells
        return {"remaining": frac, "voltage": cells * (3.5 + 0.7 * frac) - 0.002 * self.power_w,
                "power_w": self.power_w, "capacity_wh": self.battery_wh}

    # --- state in the MultirotorSim layout ----------------------------------
    @property
    def p(self) -> np.ndarray:
        """Position of the vehicle reference point (its feet when standing), ENU."""
        q = self.data.qpos
        return np.array([q[0], q[1], q[2] - self._gear_offset])

    @property
    def v(self) -> np.ndarray:
        return self.data.qvel[0:3].copy()

    @property
    def R(self) -> np.ndarray:
        return self.data.xmat[self.body_id].reshape(3, 3).copy()

    @property
    def w(self) -> np.ndarray:
        return self.data.qvel[3:6].copy()          # free joint: body-frame angular velocity

    @property
    def on_ground(self) -> bool:
        d = self.data
        for i in range(d.ncon):
            c = d.contact[i]
            pair = {c.geom1, c.geom2}
            if self.ground_geom in pair and pair & self.gear_geoms:
                return float(np.linalg.norm(self.v)) < 0.3
        return False

    def wind(self) -> np.ndarray:
        return self.wind_mean + self.gust

    # --- stepping ------------------------------------------------------------
    def step(self, f_cmd: np.ndarray) -> None:
        af, d, dt = self.af, self.data, self.dt
        d.ctrl[:] = np.clip(np.asarray(f_cmd, float) / af.f_max, 0.0, 1.0)
        if self.gust_std > 0:
            theta = 0.5
            self.gust += (-theta * self.gust * dt
                          + self.gust_std * math.sqrt(2 * theta * dt) * self.rng.standard_normal(3))
        v_rel = self.v - self.wind()
        d.xfrc_applied[self.body_id, :3] = -af.drag_quad * np.linalg.norm(v_rel) * v_rel
        mujoco.mj_step(self.model, d)
        self.t += dt
        thrust = np.clip(d.act, 0.0, 1.0) * af.f_max
        self.power_w = float(self._k_power * np.sum(thrust ** 1.5)) + (self.p_avionics if np.any(d.ctrl > 0) else 0.0)
        self.energy_wh = max(0.0, self.energy_wh - self.power_w * dt / 3600.0)
        v = self.v
        self.a_world = (v - self._v_prev) / dt
        self._v_prev = v
        self._record_collisions()

    def _record_collisions(self) -> None:
        d = self.data
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            mine = g1 in self.drone_geoms, g2 in self.drone_geoms
            if mine[0] == mine[1]:
                continue
            mg, other = (g1, g2) if mine[0] else (g2, g1)
            if other == self.ground_geom and mg in self.gear_geoms:
                continue                                 # standing on its feet is not a crash
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, other) or str(other)
            if not self.collisions or self.collisions[-1][1] != name or self.t - self.collisions[-1][0] > 0.5:
                self.collisions.append((self.t, name))

    def specific_force_body(self) -> np.ndarray:
        return self.R.T @ (self.a_world + np.array([0.0, 0.0, G]))
