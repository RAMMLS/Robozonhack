from __future__ import annotations

from datetime import datetime, timezone
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class ConveyorNode(Node):
    """Publish a compact state model of the sorter conveyor network."""

    def __init__(self) -> None:
        super().__init__("conveyor_node")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("state_rate_hz", 2.0)

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        conveyor = self.scenario["conveyor"]
        self.belt_speed_mps = float(conveyor["belt_speed_mps"])
        self.zone_count = int(conveyor["zone_count"])
        self.occupied_items = 0
        self.last_jam = False
        self.line_configs = self._line_configs(conveyor)
        self.line_occupancy = {line["line_id"]: 0 for line in self.line_configs}
        self.line_jam = {line["line_id"]: False for line in self.line_configs}

        self.publisher = self.create_publisher(String, "/sorter/conveyor/state", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/routed", self.on_routed_item, 10
        )
        rate_hz = max(float(self.get_parameter("state_rate_hz").value), 0.1)
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_state)

        self.get_logger().info("Conveyor state publisher started")

    def on_routed_item(self, msg: String) -> None:
        try:
            decision = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        self.occupied_items = min(self.occupied_items + 1, self.zone_count * 3)
        self.last_jam = bool(decision.get("jam", False))
        for line_id in self._visited_lines(decision):
            if line_id in self.line_occupancy:
                capacity = self._line_capacity(line_id)
                self.line_occupancy[line_id] = min(self.line_occupancy[line_id] + 1, capacity)
                self.line_jam[line_id] = self.last_jam

    def publish_state(self) -> None:
        if not self.last_jam:
            self.occupied_items = max(0, self.occupied_items - 1)

        line_states = []
        for line in self.line_configs:
            line_id = line["line_id"]
            if not self.line_jam[line_id]:
                self.line_occupancy[line_id] = max(0, self.line_occupancy[line_id] - 1)

            capacity = self._line_capacity(line_id)
            line_states.append(
                {
                    "line_id": line_id,
                    "role": line.get("role", "conveyor"),
                    "belt_speed_mps": 0.0
                    if self.line_jam[line_id]
                    else float(line.get("belt_speed_mps", self.belt_speed_mps)),
                    "length_m": float(line.get("length_m", 0.0)),
                    "zone_count": int(line.get("zone_count", 1)),
                    "occupied_items": self.line_occupancy[line_id],
                    "utilization": round(self.line_occupancy[line_id] / max(capacity, 1), 3),
                    "jam": self.line_jam[line_id],
                }
            )
            self.line_jam[line_id] = False

        state = {
            "belt_speed_mps": 0.0 if self.last_jam else self.belt_speed_mps,
            "zone_count": self.zone_count,
            "occupied_items": self.occupied_items,
            "utilization": round(self.occupied_items / max(self.zone_count * 3, 1), 3),
            "jam": self.last_jam,
            "line_count": len(line_states),
            "lines": line_states,
            "updated_at": datetime.now(timezone.utc).isoformat(),
        }

        self.last_jam = False
        msg = String()
        msg.data = json.dumps(state, ensure_ascii=False)
        self.publisher.publish(msg)

    def _line_configs(self, conveyor: dict) -> list[dict]:
        lines = conveyor.get("lines")
        if lines:
            return lines

        return [
            {
                "line_id": "main_trunk",
                "role": "trunk",
                "belt_speed_mps": self.belt_speed_mps,
                "length_m": float(conveyor.get("length_m", 0.0)),
                "zone_count": self.zone_count,
            }
        ]

    def _visited_lines(self, decision: dict) -> list[str]:
        lines = ["inbound_a", "main_trunk", "singulator", "dws_ovh"]
        technology = decision.get("routing_technology")
        if technology == "3d_sorter":
            lines.append("three_d_branch")
        elif technology == "narrow_belt_sorter":
            lines.append("nbs_matrix")

        assigned_lane = str(decision.get("assigned_lane", ""))
        if assigned_lane:
            lines.append(assigned_lane)
        return lines

    def _line_capacity(self, line_id: str) -> int:
        line = next(
            (candidate for candidate in self.line_configs if candidate["line_id"] == line_id),
            None,
        )
        if not line:
            return 1
        return max(int(line.get("zone_count", 1)) * 3, 1)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ConveyorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
