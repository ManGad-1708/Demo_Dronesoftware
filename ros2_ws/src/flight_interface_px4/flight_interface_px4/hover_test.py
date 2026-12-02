"""Task 2.3 acceptance on PX4 SITL: arm, offboard, take off and hover with CTBR.

Usage (after scripts/setup_dev.sh), all in one: bash scripts/px4_sitl_hover.sh
or by hand:
    make px4-sitl            # terminal 1 (HEADLESS=1 PX4 SITL + Micro XRCE-DDS agent)
    ros2 run flight_interface_px4 hover_test
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node

from sar_autonomy.control import Reference
from sar_autonomy.pilot import Pilot
from sar_autonomy.vehicle_model import VehicleModel

from .px4_flight_interface import Px4DdsFlightInterface


def main() -> None:
    rclpy.init()
    node = Node("sar_hover_test")
    fi = Px4DdsFlightInterface(node)
    while fi.get_state().healthy is False:          # wait for odometry
        rclpy.spin_once(node, timeout_sec=0.1)
    pilot = Pilot(fi, VehicleModel(u_hover=0.73, tilt_limit_deg=20))   # x500 SITL hover ~0.73 (default model + L1 copes)
    fi.arm()
    p0 = fi.get_state().p
    target = p0 + np.array([0.0, 0.0, 2.0])
    for k in range(1500):                           # 15 s: climb then hover
        frac = min(1.0, k / 500)
        pilot.cycle(Reference(p=p0 + frac * (target - p0)))
    s = fi.get_state()
    log = node.get_logger()
    log.info(f"armed={fi.armed}  climbed {s.p[2] - p0[2]:.2f} m  hover error {np.linalg.norm(s.p - target):.2f} m")
    pilot.land()
    log.info(f"landed: altitude {fi.get_state().p[2] - p0[2]:.2f} m, armed={fi.armed}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
