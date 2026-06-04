from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class MetricsNode(Node):
    """Aggregate sorter metrics for PM and engineering review."""

    def __init__(self) -> None:
        super().__init__("metrics_node")
        self.declare_parameter("scenario_file", "")

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        publish_period = float(self.scenario["metrics"].get("publish_period_sec", 5))

        self.events: deque[tuple[float, dict]] = deque()
        self.total = 0
        self.overflow = 0
        self.manual = 0
        self.jams = 0
        self.sort_actions = 0
        self.tote_items = 0
        self.nbs_items = 0
        self.three_d_items = 0

        self.publisher = self.create_publisher(String, "/sorter/metrics", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/routed", self.on_routed_item, 10
        )
        self.timer = self.create_timer(max(publish_period, 1.0), self.publish_metrics)

        self.get_logger().info("Metrics node started")

    def on_routed_item(self, msg: String) -> None:
        try:
            decision = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        now = time.time()
        self.events.append((now, decision))
        self.total += 1

        assigned_lane = decision.get("assigned_lane")
        if assigned_lane == "overflow":
            self.overflow += 1
        if assigned_lane == "manual_inspection":
            self.manual += 1
        if decision.get("jam"):
            self.jams += 1
        if decision.get("sort_action_executed"):
            self.sort_actions += 1
        if decision.get("handling_unit", {}).get("unit_type") == "tote":
            self.tote_items += 1
        if decision.get("routing_technology") == "narrow_belt_sorter":
            self.nbs_items += 1
        if decision.get("routing_technology") == "3d_sorter":
            self.three_d_items += 1

        self._trim_window(now)

    def publish_metrics(self) -> None:
        now = time.time()
        self._trim_window(now)

        metrics = {
            "scenario": self.scenario["scenario"]["name"],
            "total_items": self.total,
            "throughput_items_per_min": round(len(self.events), 2),
            "overflow_rate": round(self.overflow / self.total, 4) if self.total else 0.0,
            "manual_inspection_rate": round(self.manual / self.total, 4) if self.total else 0.0,
            "jam_events": self.jams,
            "sort_actions": self.sort_actions,
            "tote_item_rate": round(self.tote_items / self.total, 4) if self.total else 0.0,
            "nbs_item_rate": round(self.nbs_items / self.total, 4) if self.total else 0.0,
            "three_d_item_rate": round(self.three_d_items / self.total, 4) if self.total else 0.0,
            "published_at": datetime.now(timezone.utc).isoformat(),
        }

        msg = String()
        msg.data = json.dumps(metrics, ensure_ascii=False)
        self.publisher.publish(msg)

    def _trim_window(self, now: float) -> None:
        while self.events and now - self.events[0][0] > 60.0:
            self.events.popleft()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
