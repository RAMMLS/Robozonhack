from __future__ import annotations

from datetime import datetime, timezone
import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class WmsRoutePlannerNode(Node):
    """Plan delivery directions and handling units like a WMS/WCS layer."""

    def __init__(self) -> None:
        super().__init__("wms_route_planner_node")
        self.declare_parameter("scenario_file", "")

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        ozon_like = self.scenario.get("ozon_like", {})
        self.wms = ozon_like.get("wms", {})
        self.tote_batch_size_range = ozon_like.get("tote_batch_size_range", [6, 14])
        self.tote_counters: dict[str, dict[str, int | str]] = {}
        self.plan_sequence = 0

        self.min_confidence = float(self.wms.get("manual_check_confidence_lt", 0.75))
        self.route_ids = {route["lane_id"] for route in self.scenario["routes"]}

        self.publisher = self.create_publisher(String, "/sorter/items/route_plan", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/scanned", self.on_scanned_item, 10
        )

        self.get_logger().info("WMS route planner started")

    def on_scanned_item(self, msg: String) -> None:
        try:
            item = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        self.plan_sequence += 1
        assigned_lane, reason = self._select_route(item)
        handling_unit = self._handling_unit(item, assigned_lane)

        plan = {
            "plan_id": f"wms-plan-{self.plan_sequence:06d}",
            "item": item,
            "assigned_lane": assigned_lane,
            "route_reason": reason,
            "routing_technology": self._routing_technology(item, assigned_lane),
            "handling_unit": handling_unit,
            "planned_at": datetime.now(timezone.utc).isoformat(),
        }

        out = String()
        out.data = json.dumps(plan, ensure_ascii=False)
        self.publisher.publish(out)

    def _select_route(self, item: dict) -> tuple[str, str]:
        dws = item.get("dws", {})
        if dws.get("barcode_status") != "read":
            return "manual_inspection", "barcode_failed"

        if float(item.get("confidence", 0.0)) < self.min_confidence:
            return "manual_inspection", "low_confidence"

        sortability = dws.get("sortability", "unknown")
        if sortability.startswith("non_sortable"):
            return "lane_oversize", sortability

        target_lane = str(item.get("target_lane", "manual_inspection"))
        if target_lane in self.route_ids:
            return target_lane, "wms_destination_match"

        return "manual_inspection", "missing_destination_route"

    def _handling_unit(self, item: dict, assigned_lane: str) -> dict:
        if assigned_lane in {"manual_inspection", "overflow"}:
            return {
                "unit_type": "parcel",
                "unit_id": item.get("item_id", "unknown"),
                "batch_progress": 1,
                "batch_target": 1,
            }

        destination = item.get("delivery", {}).get("destination_id", assigned_lane)
        state = self.tote_counters.get(destination)
        if not state or int(state["count"]) >= int(state["target"]):
            state = {
                "index": int(state["index"]) + 1 if state else 1,
                "count": 0,
                "target": random.randint(
                    int(self.tote_batch_size_range[0]),
                    int(self.tote_batch_size_range[1]),
                ),
            }

        state["count"] = int(state["count"]) + 1
        self.tote_counters[destination] = state
        unit_id = f"tote-{destination}-{int(state['index']):04d}"

        return {
            "unit_type": "tote",
            "unit_id": unit_id,
            "batch_progress": int(state["count"]),
            "batch_target": int(state["target"]),
            "destination_id": destination,
        }

    @staticmethod
    def _routing_technology(item: dict, assigned_lane: str) -> str:
        if assigned_lane in {"manual_inspection", "overflow"}:
            return "manual"

        sortability = item.get("dws", {}).get("sortability", "")
        if sortability == "small_parcel_3d":
            return "3d_sorter"
        return "narrow_belt_sorter"


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = WmsRoutePlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

