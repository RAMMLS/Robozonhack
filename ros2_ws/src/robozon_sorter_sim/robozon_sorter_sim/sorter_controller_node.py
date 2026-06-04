from __future__ import annotations

from datetime import datetime, timezone
import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class SorterControllerNode(Node):
    """Route items to lanes while simulating overflow and jam handling."""

    def __init__(self) -> None:
        super().__init__("sorter_controller_node")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("min_confidence", 0.75)
        self.declare_parameter("lane_release_per_sec", 1.0)

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        self.routes = {route["lane_id"]: route for route in self.scenario["routes"]}
        self.lane_load = {lane_id: 0.0 for lane_id in self.routes}
        self.min_confidence = float(self.get_parameter("min_confidence").value)
        self.release_per_sec = float(self.get_parameter("lane_release_per_sec").value)
        self.jam_probability = float(
            self.scenario["faults"].get("jam_probability_per_item", 0.0)
        )
        self.overflow_ratio = float(
            self.scenario["faults"].get("overflow_when_lane_load_ratio_gte", 0.85)
        )

        self.publisher = self.create_publisher(String, "/sorter/items/routed", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/infeed", self.route_item, 10
        )
        self.decay_timer = self.create_timer(1.0, self.decay_lane_load)

        self.get_logger().info("Sorter controller started")

    def route_item(self, msg: String) -> None:
        try:
            item = json.loads(msg.data)
        except json.JSONDecodeError:
            self._publish_decision({}, "manual_inspection", "invalid_payload", jam=False)
            return

        jam = random.random() < self.jam_probability
        target_lane = self._select_lane(item, jam)
        reason = self._decision_reason(item, target_lane, jam)

        if target_lane in self.lane_load:
            self.lane_load[target_lane] += 1.0

        self._publish_decision(item, target_lane, reason, jam=jam)

    def _select_lane(self, item: dict, jam: bool) -> str:
        if jam:
            return "manual_inspection"

        if float(item.get("confidence", 0.0)) < self.min_confidence:
            return "manual_inspection"

        desired_lane = str(item.get("target_lane", "manual_inspection"))
        if desired_lane not in self.routes:
            return "manual_inspection"

        route = self.routes[desired_lane]
        capacity = max(float(route.get("capacity_items", 1.0)), 1.0)
        load_ratio = self.lane_load.get(desired_lane, 0.0) / capacity
        if load_ratio >= self.overflow_ratio:
            return "overflow"

        return desired_lane

    def _decision_reason(self, item: dict, target_lane: str, jam: bool) -> str:
        if jam:
            return "jam_hold"
        if target_lane == "manual_inspection" and float(item.get("confidence", 0.0)) < self.min_confidence:
            return "low_confidence"
        if target_lane == "overflow":
            return "lane_capacity_guard"
        return "nominal"

    def _publish_decision(self, item: dict, lane_id: str, reason: str, jam: bool) -> None:
        decision = {
            "item_id": item.get("item_id", "unknown"),
            "sku": item.get("sku", "unknown"),
            "category": item.get("category", "unknown"),
            "target_lane": item.get("target_lane", "unknown"),
            "assigned_lane": lane_id,
            "reason": reason,
            "jam": jam,
            "lane_load": {lane: round(load, 2) for lane, load in self.lane_load.items()},
            "routed_at": datetime.now(timezone.utc).isoformat(),
        }
        msg = String()
        msg.data = json.dumps(decision, ensure_ascii=False)
        self.publisher.publish(msg)

    def decay_lane_load(self) -> None:
        for lane_id in self.lane_load:
            self.lane_load[lane_id] = max(0.0, self.lane_load[lane_id] - self.release_per_sec)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SorterControllerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

