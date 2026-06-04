from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


Point = tuple[float, float, float]


INFEED_PATHS: list[list[Point]] = [
    [
        (-12.0, -2.6, 0.86),
        (-10.2, -2.6, 0.86),
        (-8.2, -2.6, 0.86),
        (-6.1, -0.46, 0.87),
        (-5.25, -0.18, 0.88),
    ],
    [
        (-12.0, 0.0, 0.86),
        (-10.2, 0.0, 0.86),
        (-8.0, 0.0, 0.86),
        (-6.1, 0.0, 0.87),
        (-5.25, 0.0, 0.88),
    ],
    [
        (-12.0, 2.6, 0.86),
        (-10.2, 2.6, 0.86),
        (-8.2, 2.6, 0.86),
        (-6.1, 0.46, 0.87),
        (-5.25, 0.18, 0.88),
    ],
]

PROCESS_PATH: list[Point] = [
    (-4.25, 0.0, 0.88),
    (-2.35, 0.0, 0.89),
    (-1.0, 0.0, 0.91),
    (0.55, 0.0, 0.90),
    (2.15, 0.0, 0.89),
    (3.65, 0.0, 0.87),
]

THREE_D_BRANCH: list[Point] = [
    (4.25, 0.45, 0.87),
    (4.85, 1.15, 0.86),
    (5.75, 2.05, 0.86),
    (6.35, 2.25, 0.86),
]

LANE_TARGETS: dict[str, list[Point]] = {
    "lane_msk_north": [
        (4.15, -0.35, 0.86),
        (5.65, -1.05, 0.86),
        (7.55, -1.95, 0.86),
        (9.2, -2.45, 0.86),
    ],
    "lane_msk_south": [
        (4.15, -0.55, 0.86),
        (5.65, -1.45, 0.86),
        (7.75, -2.65, 0.86),
        (10.3, -3.45, 0.86),
    ],
    "lane_spb": [
        (7.15, 2.45, 0.86),
        (8.55, 2.95, 0.86),
        (9.45, 3.15, 0.86),
        (8.9, 2.55, 0.86),
    ],
    "lane_kazan": [
        (7.05, 2.0, 0.86),
        (8.25, 1.7, 0.86),
        (9.75, 1.35, 0.86),
        (11.35, 1.2, 0.86),
    ],
    "lane_nsk": [
        (4.2, -0.12, 0.86),
        (5.9, -0.45, 0.86),
        (7.8, -0.85, 0.86),
        (10.9, -1.35, 0.86),
    ],
    "lane_far_east": [
        (4.2, 0.18, 0.86),
        (5.9, 0.24, 0.86),
        (8.1, 0.32, 0.86),
        (10.35, 0.30, 0.86),
        (12.6, 0.22, 0.86),
    ],
    "lane_oversize": [
        (4.2, -0.75, 0.85),
        (5.9, -1.35, 0.85),
        (8.15, -2.1, 0.84),
        (11.35, -2.5, 0.84),
    ],
    "manual_inspection": [
        (4.05, -0.95, 0.84),
        (5.55, -2.3, 0.83),
        (7.0, -3.75, 0.82),
        (8.8, -5.35, 0.82),
    ],
    "overflow": [
        (4.2, -0.95, 0.84),
        (5.8, -2.25, 0.83),
        (7.4, -3.25, 0.82),
        (10.0, -4.35, 0.82),
        (12.2, -4.8, 0.82),
    ],
}


@dataclass
class MovingBox:
    item_id: str
    model_name: str
    sku: str
    assigned_lane: str
    routing_technology: str
    path: list[Point]
    started_at: float
    speed_mps: float
    spawned_in_gazebo: bool = False
    last_gazebo_update: float = 0.0


class BoxMotionNode(Node):
    """Animate routed Ozon-style boxes through the conveyor network."""

    def __init__(self) -> None:
        super().__init__("box_motion_node")
        self.declare_parameter("enable_gazebo", False)
        self.declare_parameter("visual_speed_mps", 2.2)
        self.declare_parameter("max_active_boxes", 8)
        self.declare_parameter("gazebo_update_hz", 4.0)

        self.enable_gazebo = _as_bool(self.get_parameter("enable_gazebo").value)
        self.visual_speed_mps = float(self.get_parameter("visual_speed_mps").value)
        self.max_active_boxes = int(self.get_parameter("max_active_boxes").value)
        self.gazebo_update_period = 1.0 / max(
            float(self.get_parameter("gazebo_update_hz").value), 0.1
        )
        self.world_name = "robozon_sorter_center"
        self.box_model_path = self._box_model_path()
        self.active: list[MovingBox] = []
        self.sequence = 0
        self.last_gazebo_probe = 0.0
        self.gazebo_available = False

        self.publisher = self.create_publisher(String, "/sorter/visual/boxes", 10)
        self.subscription = self.create_subscription(
            String, "/sorter/items/routed", self.on_routed_item, 10
        )
        self.timer = self.create_timer(0.1, self.tick)

        self.get_logger().info(
            "Box motion started "
            f"(enable_gazebo={self.enable_gazebo}, model={self.box_model_path})"
        )

    def on_routed_item(self, msg: String) -> None:
        if len(self.active) >= self.max_active_boxes:
            return

        try:
            decision = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        self.sequence += 1
        item_id = str(decision.get("item_id", f"visual-{self.sequence:06d}"))
        assigned_lane = str(decision.get("assigned_lane", "manual_inspection"))
        routing_technology = str(decision.get("routing_technology", "unknown"))
        path = self._route_path(assigned_lane, routing_technology, self.sequence)
        model_name = _safe_model_name(f"ozon_box_{self.sequence:04d}_{item_id}")

        self.active.append(
            MovingBox(
                item_id=item_id,
                model_name=model_name,
                sku=str(decision.get("sku", "unknown")),
                assigned_lane=assigned_lane,
                routing_technology=routing_technology,
                path=path,
                started_at=time.monotonic(),
                speed_mps=self.visual_speed_mps,
            )
        )

    def tick(self) -> None:
        now = time.monotonic()
        visible_boxes = []
        remaining: list[MovingBox] = []
        gazebo_updates: list[tuple[str, Point, float]] = []

        for box in self.active:
            progress, position, yaw = _position_on_path(
                box.path, (now - box.started_at) * box.speed_mps
            )
            if progress >= 1.0:
                self._queue_gazebo_pose(box, position, yaw, now, gazebo_updates)
                continue

            visible_boxes.append(
                {
                    "item_id": box.item_id,
                    "model_name": box.model_name,
                    "sku": box.sku,
                    "assigned_lane": box.assigned_lane,
                    "routing_technology": box.routing_technology,
                    "position": {
                        "x": round(position[0], 3),
                        "y": round(position[1], 3),
                        "z": round(position[2], 3),
                    },
                    "yaw_rad": round(yaw, 3),
                    "progress": round(progress, 3),
                }
            )
            self._queue_gazebo_pose(box, position, yaw, now, gazebo_updates)
            remaining.append(box)

        self._set_gazebo_poses(gazebo_updates)
        self.active = remaining
        out = String()
        out.data = json.dumps(
            {
                "active_box_count": len(visible_boxes),
                "boxes": visible_boxes,
                "updated_at": datetime.now(timezone.utc).isoformat(),
            },
            ensure_ascii=False,
        )
        self.publisher.publish(out)

    def _route_path(
        self, assigned_lane: str, routing_technology: str, sequence: int
    ) -> list[Point]:
        path = [*INFEED_PATHS[sequence % len(INFEED_PATHS)], *PROCESS_PATH]
        if routing_technology == "3d_sorter":
            path.extend(THREE_D_BRANCH)
        elif routing_technology == "manual":
            path.extend([(3.95, -0.75, 0.84)])

        path.extend(LANE_TARGETS.get(assigned_lane, LANE_TARGETS["manual_inspection"]))
        return _dedupe_path(path)

    def _queue_gazebo_pose(
        self,
        box: MovingBox,
        position: Point,
        yaw: float,
        now: float,
        updates: list[tuple[str, Point, float]],
    ) -> None:
        if not self.enable_gazebo:
            return
        if now - box.last_gazebo_update < self.gazebo_update_period:
            return
        if not box.spawned_in_gazebo:
            box.spawned_in_gazebo = self._spawn_gazebo_box(box, position, yaw)
            if not box.spawned_in_gazebo:
                box.last_gazebo_update = now
                return

        updates.append((box.model_name, position, yaw))
        box.last_gazebo_update = now

    def _gazebo_is_available(self, now: float) -> bool:
        if self.gazebo_available:
            return True
        if now - self.last_gazebo_probe < 2.0:
            return False

        self.last_gazebo_probe = now
        try:
            result = subprocess.run(
                ["gz", "service", "-l"],
                check=False,
                capture_output=True,
                text=True,
                timeout=2.0,
            )
        except (OSError, subprocess.TimeoutExpired):
            return False

        self.gazebo_available = f"/world/{self.world_name}/create" in result.stdout
        return self.gazebo_available

    def _spawn_gazebo_box(self, box: MovingBox, position: Point, yaw: float) -> bool:
        req = (
            f'name: "{box.model_name}"\n'
            f'sdf_filename: "{self.box_model_path}"\n'
            f"pose {{ position {{ x: {position[0]} y: {position[1]} z: {position[2]} }} "
            f"{_orientation_req(yaw)} }}"
        )
        ok, stderr = _call_gz_service(
            f"/world/{self.world_name}/create",
            "gz.msgs.EntityFactory",
            "gz.msgs.Boolean",
            req,
        )
        if not ok and stderr:
            self.get_logger().warning(f"Gazebo create failed for {box.model_name}: {stderr[:220]}")
        return ok

    def _set_gazebo_poses(self, updates: list[tuple[str, Point, float]]) -> bool:
        if not updates:
            return True

        req = "\n".join(
            (
                "pose { "
                f'name: "{model_name}" '
                f"position {{ x: {position[0]} y: {position[1]} z: {position[2]} }} "
                f"{_orientation_req(yaw)} "
                "}"
            )
            for model_name, position, yaw in updates
        )
        ok, _ = _call_gz_service(
            f"/world/{self.world_name}/set_pose_vector",
            "gz.msgs.Pose_V",
            "gz.msgs.Boolean",
            req,
        )
        return ok

    @staticmethod
    def _box_model_path() -> str:
        share = Path(get_package_share_directory("robozon_sorter_sim"))
        installed_model = share / "models" / "ozon_box" / "model.sdf"
        if installed_model.is_file():
            return str(installed_model)

        workspace_model = Path(
            "/workspace/ros2_ws/src/robozon_sorter_sim/models/ozon_box/model.sdf"
        )
        return str(workspace_model)


def _call_gz_service(
    service: str, request_type: str, response_type: str, request: str
) -> tuple[bool, str]:
    try:
        result = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                service,
                "--reqtype",
                request_type,
                "--reptype",
                response_type,
                "--timeout",
                "5000",
                "--req",
                request,
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=7.0,
        )
    except OSError as exc:
        return False, str(exc)
    except subprocess.TimeoutExpired:
        return False, "gz service subprocess timeout"

    ok = result.returncode == 0 and "data: true" in result.stdout
    return ok, result.stderr or result.stdout


def _position_on_path(path: list[Point], distance_m: float) -> tuple[float, Point, float]:
    if len(path) == 1:
        return 1.0, path[0], 0.0

    segments: list[tuple[Point, Point, float]] = []
    total = 0.0
    for start, end in zip(path, path[1:]):
        length = _distance(start, end)
        segments.append((start, end, length))
        total += length

    if total <= 0.0:
        return 1.0, path[-1], 0.0
    if distance_m >= total:
        yaw = _yaw(path[-2], path[-1])
        return 1.0, path[-1], yaw

    remaining = distance_m
    for start, end, length in segments:
        if remaining <= length:
            ratio = remaining / max(length, 0.001)
            point = (
                start[0] + (end[0] - start[0]) * ratio,
                start[1] + (end[1] - start[1]) * ratio,
                start[2] + (end[2] - start[2]) * ratio,
            )
            return distance_m / total, point, _yaw(start, end)
        remaining -= length

    return 1.0, path[-1], _yaw(path[-2], path[-1])


def _dedupe_path(path: list[Point]) -> list[Point]:
    out: list[Point] = []
    for point in path:
        if not out or _distance(out[-1], point) > 0.03:
            out.append(point)
    return out


def _distance(start: Point, end: Point) -> float:
    return math.sqrt(
        (end[0] - start[0]) ** 2
        + (end[1] - start[1]) ** 2
        + (end[2] - start[2]) ** 2
    )


def _yaw(start: Point, end: Point) -> float:
    return math.atan2(end[1] - start[1], end[0] - start[0])


def _orientation_req(yaw: float) -> str:
    half = yaw / 2.0
    return f"orientation {{ z: {math.sin(half)} w: {math.cos(half)} }}"


def _safe_model_name(value: str) -> str:
    safe = re.sub(r"[^a-zA-Z0-9_]", "_", value)
    return safe[:64]


def _as_bool(value: object) -> bool:
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in {"1", "true", "yes", "on"}


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = BoxMotionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
