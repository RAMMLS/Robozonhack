from __future__ import annotations

from datetime import datetime, timezone
import json
import random
import uuid

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class ItemSourceNode(Node):
    """Generate sortable items from the configured warehouse scenario."""

    def __init__(self) -> None:
        super().__init__("item_source_node")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("rate_hz", 0.7)
        self.declare_parameter("loop", True)

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        self.product_mix = self.scenario["product_mix"]
        self.delivery_destinations = self.scenario.get("delivery_destinations", [])
        self.low_confidence_probability = float(
            self.scenario["faults"].get("low_confidence_probability", 0.0)
        )

        self.publisher = self.create_publisher(String, "/sorter/items/infeed", 10)
        rate_hz = max(float(self.get_parameter("rate_hz").value), 0.01)
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_item)
        self.item_index = 0

        self.get_logger().info(
            f"Item source started with scenario={self.scenario['scenario']['name']}"
        )

    def publish_item(self) -> None:
        product = self._choose_product()
        destination = self._choose_destination()
        self.item_index += 1

        confidence = random.uniform(0.35, 0.74) if self._low_confidence() else random.uniform(0.82, 0.99)
        target_lane = destination.get("target_lane", product["target_lane"])
        item = {
            "item_id": f"item-{self.item_index:06d}-{uuid.uuid4().hex[:6]}",
            "order_id": f"order-{random.randint(100000, 999999)}",
            "barcode": f"{random.randint(100000000000, 999999999999)}",
            "sku": f"{product['sku_prefix']}-{random.randint(1000, 9999)}",
            "category": product["category"],
            "weight_kg": round(self._uniform_from_range(product["weight_kg_range"]), 3),
            "dims_mm": {
                axis: round(self._uniform_from_range(bounds), 1)
                for axis, bounds in product["dims_mm_range"].items()
            },
            "target_lane": target_lane,
            "delivery": {
                "destination_id": destination.get("destination_id", "default"),
                "title": destination.get("title", "Default route"),
                "route_code": target_lane,
            },
            "confidence": round(confidence, 3),
            "created_at": datetime.now(timezone.utc).isoformat(),
        }

        msg = String()
        msg.data = json.dumps(item, ensure_ascii=False)
        self.publisher.publish(msg)

    def _choose_product(self) -> dict:
        weights = [float(product.get("share", 1.0)) for product in self.product_mix]
        return random.choices(self.product_mix, weights=weights, k=1)[0]

    def _choose_destination(self) -> dict:
        if not self.delivery_destinations:
            return {}

        weights = [
            float(destination.get("share", 1.0))
            for destination in self.delivery_destinations
        ]
        return random.choices(self.delivery_destinations, weights=weights, k=1)[0]

    def _low_confidence(self) -> bool:
        return random.random() < self.low_confidence_probability

    @staticmethod
    def _uniform_from_range(bounds: list[float]) -> float:
        return random.uniform(float(bounds[0]), float(bounds[1]))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ItemSourceNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
