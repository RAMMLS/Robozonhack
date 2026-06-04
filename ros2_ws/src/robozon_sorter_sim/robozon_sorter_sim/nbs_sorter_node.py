from __future__ import annotations

from datetime import datetime, timezone
import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class NbsSorterNode(Node):
    """Simulate narrow-belt and 3D sorter routing decisions."""

    def __init__(self) -> None:
        super().__init__("nbs_sorter_node")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("lane_release_per_sec", 0.8)

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        self.routes = {route["lane_id"]: route for route in self.scenario["routes"]}
        self.lane_load = {lane_id: 0.0 for lane_id in self.routes}
        self.seen_units: set[str] = set()
        self.sort_action_count = 0
        self.release_per_sec = float(self.get_parameter("lane_release_per_sec").value)
        self.jam_probability = float(
            self.scenario.get("faults", {}).get("jam_probability_per_item", 0.0)
        )
        self.overflow_ratio = float(
            self.scenario.get("faults", {}).get("overflow_when_lane_load_ratio_gte", 0.85)
        )
        ozon_like = self.scenario.get("ozon_like", {})
        self.nbs = ozon_like.get("nbs", {})
        self.three_d = ozon_like.get("three_d_sorter", {})

        self.publisher = self.create_publisher(String, "/sorter/items/routed", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/route_plan", self.on_route_plan, 10
        )
        self.decay_timer = self.create_timer(1.0, self.decay_lane_load)

        self.get_logger().info("NBS/3D sorter started")

    def on_route_plan(self, msg: String) -> None:
        try:
            plan = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        item = plan.get("item", {})
        lane_id = str(plan.get("assigned_lane", "manual_inspection"))
        reason = str(plan.get("route_reason", "wms_route"))
        jam = random.random() < self.jam_probability

        if jam:
            lane_id = "manual_inspection"
            reason = "jam_hold"
        elif self._lane_is_over_capacity(lane_id):
            lane_id = "overflow"
            reason = "lane_capacity_guard"

        handling_unit = plan.get("handling_unit", {})
        unit_id = str(handling_unit.get("unit_id", item.get("item_id", "unknown")))
        sort_action_executed = unit_id not in self.seen_units
        if sort_action_executed:
            self.seen_units.add(unit_id)
            self.sort_action_count += 1

        if lane_id in self.lane_load:
            self.lane_load[lane_id] += 1.0

        decision = {
            "item_id": item.get("item_id", "unknown"),
            "order_id": item.get("order_id", "unknown"),
            "sku": item.get("sku", "unknown"),
            "category": item.get("category", "unknown"),
            "destination": item.get("delivery", {}),
            "target_lane": item.get("target_lane", "unknown"),
            "assigned_lane": lane_id,
            "reason": reason,
            "jam": jam,
            "routing_technology": plan.get("routing_technology", "unknown"),
            "handling_unit": handling_unit,
            "sort_action_executed": sort_action_executed,
            "sort_action_count": self.sort_action_count,
            "dws": item.get("dws", {}),
            "singulation": item.get("singulation", {}),
            "lane_load": {lane: round(load, 2) for lane, load in self.lane_load.items()},
            "nbs": {
                "direction_count": self.nbs.get("direction_count", 100),
                "throughput_items_per_hour": self.nbs.get("throughput_items_per_hour", 3500),
            },
            "three_d_sorter": {
                "direction_count": self.three_d.get("direction_count", 600),
                "throughput_items_per_hour": self.three_d.get("throughput_items_per_hour", 10000),
            },
            "routed_at": datetime.now(timezone.utc).isoformat(),
        }

        out = String()
        out.data = json.dumps(decision, ensure_ascii=False)
        self.publisher.publish(out)

    def _lane_is_over_capacity(self, lane_id: str) -> bool:
        if lane_id not in self.routes:
            return True
        route = self.routes[lane_id]
        capacity = max(float(route.get("capacity_items", 1.0)), 1.0)
        return self.lane_load.get(lane_id, 0.0) / capacity >= self.overflow_ratio

    def decay_lane_load(self) -> None:
        for lane_id in self.lane_load:
            self.lane_load[lane_id] = max(0.0, self.lane_load[lane_id] - self.release_per_sec)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = NbsSorterNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

