"""Task 2.5: the whole stack as one thin ROS 2 node over PX4 (built in WSL 2 / ROS 2 Jazzy; not yet run against PX4).

discover -> onboard (or load the stored Vehicle Model) -> fly the common course,
publishing the Capability Manifest and Vehicle Model on latched topics. All the
logic stays in ``sar_autonomy``; this node only wires it to PX4 and ROS topics.
"""
from __future__ import annotations

from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sar_interfaces.msg import CapabilityManifest as ManifestMsg
from sar_interfaces.msg import VehicleModel as VehicleModelMsg

from sar_autonomy.discovery import discover, gate_missions, load_descriptor
from sar_autonomy.missions import MissionRunner, common_rectangle
from sar_autonomy.onboarding import Onboarding
from sar_autonomy.vehicle_model import VehicleModel

from .px4_flight_interface import Px4DdsFlightInterface

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main() -> None:
    rclpy.init()
    node = Node("sar_autonomy")
    node.declare_parameter("descriptor", "")
    node.declare_parameter("vehicle_model_store", str(Path.home() / ".sar" / "vehicle_model.yaml"))
    desc = load_descriptor(node.get_parameter("descriptor").value or None)
    store = Path(node.get_parameter("vehicle_model_store").value)
    fi = Px4DdsFlightInterface(node)
    m = discover(fi, desc)
    pub_m = node.create_publisher(ManifestMsg, "/sar/capability_manifest", LATCHED)
    pub_v = node.create_publisher(VehicleModelMsg, "/sar/vehicle_model", LATCHED)
    mm = ManifestMsg(airframe_name=m.airframe_name, frame_type=m.frame_type, motor_count=m.motor_count,
                     battery_cells=m.battery_cells, estimator=m.estimator or "", obstacle_sensor=m.obstacle_sensor or "",
                     d_sense_m=m.d_sense_m, perception_latency_s=m.perception_latency_s, max_tilt_deg=m.max_tilt_deg,
                     sensor_types=[s["type"] for s in m.sensors],
                     allowed_missions=[k for k, v in m.missions.items() if v["allowed"]], warnings=m.warnings,
                     yaml=yaml.safe_dump(m.to_dict()))
    pub_m.publish(mm)
    if store.exists():
        vm = VehicleModel.load(store)
    else:
        vm = Onboarding(fi, m, desc).run().vm
        store.parent.mkdir(parents=True, exist_ok=True)
        vm.save(store)
    pub_v.publish(VehicleModelMsg(u_hover=vm.u_hover, thrust_to_weight=vm.thrust_to_weight, tau_rate=vm.tau_rate,
                                  latency=vm.latency, drag_k=vm.drag_k, max_tilt_rad=vm.max_tilt_rad,
                                  a_max_lat=vm.a_max_lat, a_max_up=vm.a_max_up,
                                  envelope_v_max=min(vm.envelope_v_max, 1e6), confidence=vm.confidence,
                                  identified_at=vm.identified_at or ""))
    hs = gate_missions(m, vm.thrust_to_weight)["high_speed"]["allowed"]
    res = MissionRunner(fi, vm, m, hs).run("common course", common_rectangle(laps=1))
    node.get_logger().info(f"common course: completed={res.completed} max error {res.max_track_err:.2f} m")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
