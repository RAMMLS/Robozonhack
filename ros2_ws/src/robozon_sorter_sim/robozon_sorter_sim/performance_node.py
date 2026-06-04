from __future__ import annotations

from datetime import datetime, timezone
import json
import re
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class PerformanceNode(Node):
    """Publish Gazebo update FPS and real-time factor."""

    def __init__(self) -> None:
        super().__init__("performance_node")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("sample_period_sec", 2.0)
        self.publisher = self.create_publisher(String, "/sorter/performance", 10)
        period = max(float(self.get_parameter("sample_period_sec").value), 1.0)
        self.timer = self.create_timer(period, self.publish_performance)
        self.get_logger().info("Performance node started")

    def publish_performance(self) -> None:
        sample = _read_gazebo_stats()
        sample["published_at"] = datetime.now(timezone.utc).isoformat()
        msg = String()
        msg.data = json.dumps(sample, ensure_ascii=False)
        self.publisher.publish(msg)


def _read_gazebo_stats() -> dict:
    try:
        result = subprocess.run(
            ["bash", "-lc", "timeout 0.7 gz topic -e -t /stats"],
            check=False,
            capture_output=True,
            text=True,
            timeout=1.5,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"gazebo_available": False, "error": str(exc)}

    if not result.stdout.strip():
        return {
            "gazebo_available": False,
            "error": (result.stderr or "no /stats sample").strip()[:160],
        }

    return _parse_stats(result.stdout)


def _parse_stats(text: str) -> dict:
    rtf = _last_float(r"real_time_factor:\s*([0-9.eE+-]+)", text)
    iterations = _last_int(r"iterations:\s*([0-9]+)", text)
    step_nsec = _last_int(r"step_size\s*\{\s*nsec:\s*([0-9]+)", text)
    sim_sec = _last_int(r"sim_time\s*\{\s*sec:\s*([0-9]+)", text)
    real_sec = _last_int(r"real_time\s*\{\s*sec:\s*([0-9]+)", text)

    target_update_hz = 1_000_000_000.0 / step_nsec if step_nsec else None
    physics_fps = target_update_hz * rtf if target_update_hz is not None and rtf is not None else None

    return {
        "gazebo_available": True,
        "physics_fps": round(physics_fps, 1) if physics_fps is not None else None,
        "target_update_hz": round(target_update_hz, 1) if target_update_hz is not None else None,
        "real_time_factor": round(rtf, 3) if rtf is not None else None,
        "iterations": iterations,
        "sim_time_sec": sim_sec,
        "real_time_sec": real_sec,
    }


def _last_float(pattern: str, text: str) -> float | None:
    values = re.findall(pattern, text, flags=re.MULTILINE)
    return float(values[-1]) if values else None


def _last_int(pattern: str, text: str) -> int | None:
    values = re.findall(pattern, text, flags=re.MULTILINE)
    return int(values[-1]) if values else None


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PerformanceNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
