from __future__ import annotations

import re
import subprocess
import time

import rclpy
from rclpy.node import Node

from .physics_world import ITEM_EXPECTED_ROUTES
from .routing_schedule import scheduled_stage_commands, stage_commands_for_item_positions


POSE_TOPIC = "/world/roller_conveyor_physics/pose/info"


class DivertDemoController(Node):
    def __init__(self) -> None:
        super().__init__("divert_demo_controller")
        self.declare_parameter("enabled", True)
        self._enabled = bool(self.get_parameter("enabled").value)
        self._started_at = time.monotonic()
        self._timer = self.create_timer(0.25, self._send_commands)
        if self._enabled:
            self.get_logger().info("Gazebo divert demo controller is using pose-based C/D/B filter zones.")

    def _send_commands(self) -> None:
        if not self._enabled:
            return
        elapsed_s = time.monotonic() - self._started_at
        positions = self._read_item_positions()
        commands = stage_commands_for_item_positions(positions) if positions else scheduled_stage_commands(elapsed_s)
        for topic, angle_rad in commands.items():
            try:
                subprocess.run(
                    [
                        "gz",
                        "topic",
                        "-t",
                        topic,
                        "-m",
                        "gz.msgs.Double",
                        "-p",
                        f"data: {angle_rad:.9f}",
                    ],
                    check=False,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=1.0,
                )
            except (subprocess.SubprocessError, OSError) as exc:
                self.get_logger().warning(f"Could not publish Gazebo steer command on {topic}: {exc}")

    def _read_item_positions(self) -> dict[str, tuple[float, float, float]]:
        try:
            result = subprocess.run(
                ["gz", "topic", "-e", "-t", POSE_TOPIC, "-n", "1"],
                capture_output=True,
                text=True,
                timeout=0.7,
            )
        except (subprocess.SubprocessError, OSError):
            return {}
        if result.returncode != 0:
            return {}
        return _pose_positions(result.stdout + result.stderr)


def _pose_positions(text: str) -> dict[str, tuple[float, float, float]]:
    positions = {}
    for item_name in ITEM_EXPECTED_ROUTES:
        match = re.search(
            rf'pose\s*\{{\s*name: "{re.escape(item_name)}".*?position\s*\{{(?P<body>.*?)\}}',
            text,
            re.DOTALL,
        )
        if match is None:
            continue
        values = {
            name: float(value)
            for name, value in re.findall(r"\b(x|y|z): ([^\s]+)", match.group("body"))
        }
        positions[item_name] = (values.get("x", 0.0), values.get("y", 0.0), values.get("z", 0.0))
    return positions


def main() -> None:
    rclpy.init()
    node = DivertDemoController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
