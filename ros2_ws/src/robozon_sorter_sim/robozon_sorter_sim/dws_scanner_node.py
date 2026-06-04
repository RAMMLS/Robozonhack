from __future__ import annotations

from datetime import datetime, timezone
import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from robozon_sorter_sim.scenario_loader import load_scenario


class DwsScannerNode(Node):
    """Simulate barcode, dimension, weight and sortability checks."""

    def __init__(self) -> None:
        super().__init__("dws_scanner_node")
        self.declare_parameter("scenario_file", "")

        scenario_file = self.get_parameter("scenario_file").value
        self.scenario = load_scenario(str(scenario_file) if scenario_file else None)
        ozon_like = self.scenario.get("ozon_like", {})
        dws = ozon_like.get("dws_station", {})
        nbs = ozon_like.get("nbs", {})

        self.scan_time_sec = float(dws.get("scan_time_sec", 2.4))
        self.barcode_read_probability = float(dws.get("barcode_read_probability", 0.98))
        self.dims_noise_mm = float(dws.get("dims_noise_mm", 5.0))
        self.weight_noise_kg = float(dws.get("weight_noise_kg", 0.03))
        self.nonsortable_threshold_mm = float(dws.get("nonsortable_threshold_mm", 1200))
        self.nbs_min_weight_kg = float(nbs.get("min_weight_kg", 0.5))
        self.nbs_max_weight_kg = float(nbs.get("max_weight_kg", 60.0))

        self.publisher = self.create_publisher(String, "/sorter/items/scanned", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/singulated", self.on_item, 10
        )

        self.get_logger().info("DWS/OVH scanner started")

    def on_item(self, msg: String) -> None:
        try:
            item = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        barcode_read = random.random() < self.barcode_read_probability
        measured_dims = {
            axis: max(1.0, float(value) + random.uniform(-self.dims_noise_mm, self.dims_noise_mm))
            for axis, value in item.get("dims_mm", {}).items()
        }
        measured_weight = max(
            0.0,
            float(item.get("weight_kg", 0.0)) + random.uniform(-self.weight_noise_kg, self.weight_noise_kg),
        )
        longest_side = max(measured_dims.values()) if measured_dims else 0.0
        sortability = self._sortability(longest_side, measured_weight)

        if not barcode_read:
            item["confidence"] = min(float(item.get("confidence", 0.0)), 0.45)

        item["dws"] = {
            "station_id": "dws_ovh_01",
            "barcode_status": "read" if barcode_read else "failed",
            "measured_weight_kg": round(measured_weight, 3),
            "measured_dims_mm": {
                axis: round(value, 1) for axis, value in measured_dims.items()
            },
            "volume_l": round(_volume_l(measured_dims), 3),
            "sortability": sortability,
            "scan_time_sec": self.scan_time_sec,
            "scanned_at": datetime.now(timezone.utc).isoformat(),
        }

        out = String()
        out.data = json.dumps(item, ensure_ascii=False)
        self.publisher.publish(out)

    def _sortability(self, longest_side: float, measured_weight: float) -> str:
        if longest_side >= self.nonsortable_threshold_mm:
            return "non_sortable_oversize"
        if measured_weight > self.nbs_max_weight_kg:
            return "non_sortable_heavy"
        if measured_weight >= self.nbs_min_weight_kg:
            return "nbs_sortable"
        return "small_parcel_3d"


def _volume_l(dims_mm: dict[str, float]) -> float:
    length = float(dims_mm.get("length", 0.0))
    width = float(dims_mm.get("width", 0.0))
    height = float(dims_mm.get("height", 0.0))
    return length * width * height / 1_000_000.0


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DwsScannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

