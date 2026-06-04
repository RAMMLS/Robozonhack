from __future__ import annotations

from datetime import datetime, timezone
import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class SingulatorNode(Node):
    """Convert a mixed infeed stream into spaced single-file parcels."""

    def __init__(self) -> None:
        super().__init__("singulator_node")
        self.declare_parameter("scenario_file", "")

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        singulator = self.scenario.get("ozon_like", {}).get("singulator", {})
        conveyor = self.scenario.get("conveyor", {})

        self.target_spacing_m = float(
            singulator.get("target_spacing_m", conveyor.get("item_spacing_m", 0.65))
        )
        self.overlap_probability = float(singulator.get("overlap_probability", 0.0))
        self.recovery_delay_sec = float(singulator.get("recovery_delay_sec", 1.0))
        self.sequence = 0

        self.publisher = self.create_publisher(String, "/sorter/items/singulated", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/infeed", self.on_item, 10
        )

        self.get_logger().info("Singulator started")

    def on_item(self, msg: String) -> None:
        try:
            item = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        self.sequence += 1
        overlap_recovered = random.random() < self.overlap_probability
        spacing_jitter = random.uniform(-0.08, 0.08)
        item["singulation"] = {
            "sequence": self.sequence,
            "belt_slot": f"slot-{self.sequence % 128:03d}",
            "spacing_m": round(max(self.target_spacing_m + spacing_jitter, 0.15), 3),
            "status": "recovered_overlap" if overlap_recovered else "single_file",
            "delay_sec": self.recovery_delay_sec if overlap_recovered else 0.0,
            "released_at": datetime.now(timezone.utc).isoformat(),
        }

        out = String()
        out.data = json.dumps(item, ensure_ascii=False)
        self.publisher.publish(out)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SingulatorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

