"""A minimal behaviour-tree engine (BUILD_PLAN 4.3).

Small enough to read in one sitting and test in simulation; the plan names
BehaviorTree.CPP or py_trees, either of which could replace it on the ROS 2
side. Nodes return SUCCESS, FAILURE or RUNNING.
"""
from __future__ import annotations

from collections.abc import Callable

SUCCESS, FAILURE, RUNNING = "SUCCESS", "FAILURE", "RUNNING"


class Node:
    def __init__(self, name: str):
        self.name = name
        self.status: str | None = None

    def tick(self, bb: dict) -> str:
        self.status = self._tick(bb)
        bb.setdefault("trace", []).append((self.name, self.status))
        return self.status

    def _tick(self, bb: dict) -> str:
        raise NotImplementedError


class Action(Node):
    def __init__(self, name: str, fn: Callable[[dict], str]):
        super().__init__(name)
        self.fn = fn

    def _tick(self, bb):
        return self.fn(bb)


class Condition(Node):
    def __init__(self, name: str, fn: Callable[[dict], bool]):
        super().__init__(name)
        self.fn = fn

    def _tick(self, bb):
        return SUCCESS if self.fn(bb) else FAILURE


class Sequence(Node):
    """Ticks children in order; stops at the first that does not succeed."""

    def __init__(self, name: str, children: list[Node]):
        super().__init__(name)
        self.children = children

    def _tick(self, bb):
        for c in self.children:
            s = c.tick(bb)
            if s != SUCCESS:
                return s
        return SUCCESS


class Selector(Node):
    """Ticks children in priority order; returns the first that does not fail.
    Re-evaluated from the top on every tick, so a higher-priority branch (a safety
    monitor) pre-empts a lower one as soon as its condition holds."""

    def __init__(self, name: str, children: list[Node]):
        super().__init__(name)
        self.children = children

    def _tick(self, bb):
        for c in self.children:
            s = c.tick(bb)
            if s != FAILURE:
                return s
        return FAILURE


class Inverter(Node):
    def __init__(self, name: str, child: Node):
        super().__init__(name)
        self.child = child

    def _tick(self, bb):
        s = self.child.tick(bb)
        return {SUCCESS: FAILURE, FAILURE: SUCCESS}.get(s, s)


def run(tree: Node, bb: dict, max_ticks: int = 10_000) -> str:
    """Tick until the tree stops returning RUNNING."""
    s = RUNNING
    for _ in range(max_ticks):
        s = tree.tick(bb)
        if s != RUNNING:
            break
    return s
