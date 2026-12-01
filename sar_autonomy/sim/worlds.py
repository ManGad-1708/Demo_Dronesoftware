"""World generators for the MuJoCo scenarios (simulation side, ground truth).

* ``building``        - one floor with rooms, a corridor and doorways; people inside
* ``obstacle_course`` - a random field of pillars and boxes between start and goal
* ``open_field``      - trees, rocks, people lying in the open, hot non-human distractors

Each returns the WorldSpec plus scenario metadata (start, goal, indoor regions
for GNSS loss, the people's true positions for scoring).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .mujoco_sim import Box, Person, WorldSpec

WALL_H = 1.5        # half-height: 3 m walls
WALL_T = 0.1        # half-thickness


@dataclass
class Scenario:
    world: WorldSpec
    start: np.ndarray
    goal: np.ndarray | None = None
    indoor_regions: list[tuple[float, float, float, float]] = field(default_factory=list)
    bounds: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)   # x0, y0, x1, y1 search area
    victims: list[np.ndarray] = field(default_factory=list)
    name: str = ""


def _wall(x0, y0, x1, y1, name="") -> Box:
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    length = math.hypot(x1 - x0, y1 - y0)
    return Box((cx, cy, WALL_H), (length / 2, WALL_T, WALL_H), yaw=math.atan2(y1 - y0, x1 - x0), name=name)


def _wall_with_doors(x0, y0, x1, y1, doors: list[tuple[float, float]], name: str) -> list[Box]:
    """Straight wall from (x0,y0) to (x1,y1) with door gaps given as (centre fraction, width m)."""
    length = math.hypot(x1 - x0, y1 - y0)
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    cuts = sorted((f * length - w / 2, f * length + w / 2) for f, w in doors)
    out, s = [], 0.0
    for k, (a, b) in enumerate(cuts + [(length, length)]):
        if a - s > 0.05:
            out.append(_wall(x0 + ux * s, y0 + uy * s, x0 + ux * a, y0 + uy * a, f"{name}_{k}"))
        s = b
    return out


def building(seed: int = 0, n_people: int = 4) -> Scenario:
    """30 x 20 m floor: a 3 m corridor along y = 8.5..11.5, three rooms on each side.

    The entrance is a door in the south wall at x = 3; the drone starts outside.
    """
    rng = np.random.default_rng(seed)
    W, H = 30.0, 20.0
    boxes: list[Box] = []
    boxes += _wall_with_doors(0, 0, W, 0, [(0.1, 1.6)], "south")              # entrance at x = 3
    boxes += _wall_with_doors(0, H, W, H, [], "north")
    boxes += _wall_with_doors(0, 0, 0, H, [], "west")
    boxes += _wall_with_doors(W, 0, W, H, [], "east")
    # corridor walls with one door into every room
    room_x = [(0, 10), (10, 20), (20, 30)]
    doors_s = [((a + b) / 2 / W, 1.4) for a, b in room_x]
    boxes += _wall_with_doors(0, 8.5, W, 8.5, doors_s, "corr_s")
    boxes += _wall_with_doors(0, 11.5, W, 11.5, doors_s, "corr_n")
    for x in (10.0, 20.0):                                                 # room dividers
        boxes.append(_wall(x, 0, x, 8.5, f"div_s{int(x)}"))
        boxes.append(_wall(x, 11.5, x, H, f"div_n{int(x)}"))
    # the entrance room (x 0..10, south) is the lobby: the south door opens into it.
    # furniture: a few boxes per room
    rooms = [(a, 0.0, b, 8.5) for a, b in room_x] + [(a, 11.5, b, H) for a, b in room_x]
    for i, (x0, y0, x1, y1) in enumerate(rooms):
        for k in range(2):
            fx = rng.uniform(x0 + 1.5, x1 - 1.5)
            fy = rng.uniform(y0 + 1.5, y1 - 1.5)
            if math.hypot(fx - (x0 + x1) / 2, fy - (y0 + y1) / 2) < 1.2:   # keep room centres open
                continue
            boxes.append(Box((fx, fy, 0.45), (rng.uniform(0.3, 0.6), rng.uniform(0.3, 0.6), 0.45),
                             yaw=rng.uniform(0, math.pi), rgba=(0.55, 0.4, 0.3, 1.0), name=f"furn{i}_{k}"))
    # people lying on the floor in random rooms, away from furniture
    people, victims = [], []
    picks = rng.choice(len(rooms), size=min(n_people, len(rooms)), replace=False)
    for j, ri in enumerate(picks):
        x0, y0, x1, y1 = rooms[ri]
        for _ in range(50):
            px, py = rng.uniform(x0 + 1.2, x1 - 1.2), rng.uniform(y0 + 1.2, y1 - 1.2)
            if all(math.hypot(px - b.pos[0], py - b.pos[1]) > 1.3 for b in boxes if b.name.startswith("furn")):
                break
        people.append(Person((px, py), yaw=rng.uniform(0, 2 * math.pi), name=f"victim{j}"))
        victims.append(np.array([px, py, 0.0]))
    w = WorldSpec(boxes=boxes, people=people, ground_temp_c=20.0, ambient_temp_c=20.0)
    return Scenario(w, start=np.array([3.0, -4.0, 0.0]), indoor_regions=[(0.0, 0.0, W, H)],
                    bounds=(0.0, 0.0, W, H), victims=victims, name="building")


def obstacle_course(seed: int = 0, length: float = 40.0, width: float = 14.0, n_obstacles: int = 22) -> Scenario:
    rng = np.random.default_rng(seed)
    boxes = [_wall(0, -width / 2, length, -width / 2, "side_s"), _wall(0, width / 2, length, width / 2, "side_n")]
    start, goal = np.array([-3.0, 0.0, 0.0]), np.array([length + 3.0, 0.0, 1.5])
    placed = []
    while len(placed) < n_obstacles:
        x, y = rng.uniform(4.0, length - 4.0), rng.uniform(-width / 2 + 1.0, width / 2 - 1.0)
        r = rng.uniform(0.25, 0.8)
        if all(math.hypot(x - a, y - b) > r + rb + 1.6 for a, b, rb in placed):
            placed.append((x, y, r))
            if rng.random() < 0.5:
                boxes.append(Box((x, y, 2.0), (r, r, 2.0), yaw=rng.uniform(0, math.pi),
                                 rgba=(0.5, 0.5, 0.55, 1), name=f"obs{len(placed)}"))
            else:
                boxes.append(Box((x, y, 2.0), (r, 0.15, 2.0), yaw=rng.uniform(0, math.pi),
                                 rgba=(0.6, 0.55, 0.5, 1), name=f"obs{len(placed)}"))
    w = WorldSpec(boxes=boxes)
    return Scenario(w, start=start, goal=goal, bounds=(-5.0, -width / 2, length + 5.0, width / 2),
                    name=f"obstacle_course_{seed}")


def open_field(seed: int = 0, size=(120.0, 60.0), n_people: int = 5, n_trees: int = 25,
               n_hot_distractors: int = 3) -> Scenario:
    rng = np.random.default_rng(seed)
    W, H = size
    boxes, people, victims = [], [], []
    for k in range(n_trees):
        x, y = rng.uniform(-10, W + 10), rng.uniform(-10, H + 10)
        h = rng.uniform(4.0, 14.0)
        boxes.append(Box((x, y, h / 2), (0.25, 0.25, h / 2), rgba=(0.35, 0.25, 0.15, 1), name=f"trunk{k}",
                         temp_c=16.0))
        boxes.append(Box((x, y, h), (1.8, 1.8, 1.2), rgba=(0.2, 0.45, 0.2, 1), name=f"crown{k}", temp_c=14.0))
    for k in range(n_hot_distractors):     # e.g. a warm car bonnet or a rock in the sun: hot but not human-sized
        x, y = rng.uniform(5, W - 5), rng.uniform(5, H - 5)
        boxes.append(Box((x, y, 0.4), (1.0, 2.0, 0.4), yaw=rng.uniform(0, math.pi), rgba=(0.6, 0.1, 0.1, 1),
                         name=f"hot{k}", temp_c=float(rng.uniform(38, 50))))
    for j in range(n_people):
        for _ in range(100):
            x, y = rng.uniform(5, W - 5), rng.uniform(5, H - 5)
            if all(math.hypot(x - b.pos[0], y - b.pos[1]) > 4.0 for b in boxes):
                break
        people.append(Person((x, y), yaw=rng.uniform(0, 2 * math.pi), temp_c=float(rng.uniform(30, 34)),
                             name=f"victim{j}"))
        victims.append(np.array([x, y, 0.0]))
    w = WorldSpec(boxes=boxes, people=people, ground_temp_c=17.0, ambient_temp_c=15.0)
    return Scenario(w, start=np.array([-5.0, -5.0, 0.0]), bounds=(0.0, 0.0, W, H), victims=victims,
                    name=f"open_field_{seed}")
