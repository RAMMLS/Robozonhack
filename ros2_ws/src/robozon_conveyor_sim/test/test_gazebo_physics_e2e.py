from __future__ import annotations

from pathlib import Path
import math
import os
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import time
import uuid

import pytest

from robozon_conveyor_sim.physics_world import (
    CHUTE_ROLLER_SPEED_RADPS,
    DIVERT_ANGLE_RAD,
    DIVERT_CHUTE_ENTRY_OVERLAP_M,
    DIVERT_CHUTE_LENGTH_M,
    DIVERT_CHUTE_WIDTH_M,
    ROLLER_SPEED_RADPS,
    ROLLER_LENGTH_M,
    ROLLER_TOP_Z_M,
    SIDE_RAIL_CLEARANCE_M,
    STAGES,
    arc_centerline,
    ITEM_EXPECTED_ROUTES,
    ITEM_START_FRACTIONS,
    item_pose_on_arc,
)
from robozon_conveyor_sim.routing_schedule import scheduled_stage_commands, stage_commands_for_item_positions


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORLD = PACKAGE_ROOT / "worlds" / "roller_conveyor_physics.sdf"
JOINT_STATE_TOPIC = "/world/roller_conveyor_physics/model/roller_conveyor_physics/joint_state"
POSE_TOPIC = "/world/roller_conveyor_physics/pose/info"
STATS_TOPIC = "/world/roller_conveyor_physics/stats"
STAGE_TOPICS = (
    "/robozon/diverters/stage_1_size/cmd_pos",
    "/robozon/diverters/stage_2_round/cmd_pos",
    "/robozon/diverters/stage_3_sortable/cmd_pos",
)
STEER_JOINTS = (
    "C_patch_platform_steer_joint",
    "D_patch_platform_steer_joint",
    "B_patch_platform_steer_joint",
)
SPIN_JOINTS = (
    ("C_patch_roller_04_spin_joint", ROLLER_SPEED_RADPS),
    ("D_patch_roller_04_spin_joint", ROLLER_SPEED_RADPS),
    ("B_patch_roller_04_spin_joint", ROLLER_SPEED_RADPS),
    ("C_chute_roller_00_spin_joint", CHUTE_ROLLER_SPEED_RADPS),
)
ROUTE_MIN_Z_M = ROLLER_TOP_Z_M - 0.280
INITIAL_ITEM_POSES = {
    "test_wrong_dimensions_box": item_pose_on_arc(ITEM_START_FRACTIONS["test_wrong_dimensions_box"], 0.200, 0.004, 0.02),
    "test_round_bottle": item_pose_on_arc(ITEM_START_FRACTIONS["test_round_bottle"], 0.305, 0.004),
    "test_sortable_box": item_pose_on_arc(ITEM_START_FRACTIONS["test_sortable_box"], 0.062, 0.004, -0.02),
}
ROUTED_ITEM_EXPECTATIONS = {
    "test_wrong_dimensions_box": ITEM_EXPECTED_ROUTES["test_wrong_dimensions_box"],
    "test_round_bottle": ITEM_EXPECTED_ROUTES["test_round_bottle"],
    "test_sortable_box": ITEM_EXPECTED_ROUTES["test_sortable_box"],
}


@pytest.mark.skipif(shutil.which("gz") is None, reason="Gazebo gz CLI is not available")
@pytest.mark.skipif(os.environ.get("ROBOZON_SKIP_GZ_E2E") == "1", reason="Gazebo E2E disabled")
def test_gazebo_physics_e2e_diverter_joints_roll_items_without_falling_through():
    gz = shutil.which("gz")
    assert gz is not None
    assert WORLD.exists()

    env = os.environ.copy()
    env["GZ_PARTITION"] = f"robozon_e2e_{uuid.uuid4().hex}"

    log = tempfile.NamedTemporaryFile("w+", encoding="utf-8", delete=False)
    log_path = Path(log.name)
    started_at = time.monotonic()
    process = subprocess.Popen(
        [gz, "sim", "-s", "-r", str(WORLD)],
        stdout=log,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=os.name != "nt",
        text=True,
    )
    stop_publisher = threading.Event()
    publisher = threading.Thread(
        target=_scheduled_command_worker,
        args=(gz, env, started_at, stop_publisher),
        daemon=True,
    )
    publisher.start()

    try:
        _wait_for_topic(gz, STATS_TOPIC, env, process, log_path)
        joint_state = _wait_for_driven_joints(gz, env, process, log_path, started_at)
        pose_samples = _collect_pose_samples(gz, env, process, log_path, started_at)

        for joint_name, target_velocity in SPIN_JOINTS:
            velocity = abs(_joint_axis_value(joint_state, joint_name, "velocity"))
            assert velocity >= target_velocity * 0.75, (joint_name, velocity, target_velocity)

        moved_distances = []
        for item_name, initial_pose in INITIAL_ITEM_POSES.items():
            trajectory = [sample[item_name] for sample in pose_samples if item_name in sample]
            assert len(trajectory) >= 3, (item_name, trajectory)

            final_position = trajectory[-1]
            moved_distances.append(math.hypot(final_position[0] - initial_pose[0], final_position[1] - initial_pose[1]))
            assert all(position[2] >= ROLLER_TOP_Z_M - 0.120 for position in trajectory), (item_name, trajectory)

            vertical_steps = [
                abs(right[2] - left[2])
                for left, right in zip(trajectory, trajectory[1:])
            ]
            assert max(vertical_steps, default=0.0) <= 0.090, (item_name, vertical_steps, trajectory)

            path_length = sum(
                math.hypot(right[0] - left[0], right[1] - left[1])
                for left, right in zip(trajectory, trajectory[1:])
            )
            net_distance = math.hypot(final_position[0] - trajectory[0][0], final_position[1] - trajectory[0][1])
            if path_length >= 0.080:
                assert path_length / max(net_distance, 0.010) <= 2.5, (item_name, path_length, net_distance, trajectory)

        assert max(moved_distances) >= 0.080
        assert sum(distance >= 0.025 for distance in moved_distances) >= 2

        route_snapshot, route_histories = _wait_for_expected_routes(gz, env, process, log_path, started_at)
        assert set(route_snapshot) == set(ROUTED_ITEM_EXPECTATIONS)
        _assert_route_histories_are_physical(route_histories)
    finally:
        stop_publisher.set()
        publisher.join(timeout=3.0)
        _stop_process(process)
        log.close()
        if os.environ.get("ROBOZON_KEEP_GZ_E2E_LOG") != "1":
            log_path.unlink(missing_ok=True)


def _wait_for_driven_joints(
    gz: str,
    env: dict[str, str],
    process: subprocess.Popen[str],
    log_path: Path,
    started_at: float,
) -> str:
    deadline = time.monotonic() + 5.0
    last_joint_state = ""
    while time.monotonic() < deadline:
        _assert_process_running(process, log_path)
        _publish_scheduled_commands(gz, env, started_at)
        time.sleep(0.5)
        last_joint_state = _gz_echo(gz, JOINT_STATE_TOPIC, env, timeout_s=5.0)
        if not last_joint_state:
            continue
        spin_ready = all(
            abs(_joint_axis_value(last_joint_state, joint_name, "velocity", default=0.0)) >= target_velocity * 0.75
            for joint_name, target_velocity in SPIN_JOINTS
        )
        if spin_ready:
            return _gz_echo(gz, JOINT_STATE_TOPIC, env, timeout_s=5.0)

    _fail_with_log("Gazebo joints did not reach commanded physical state", log_path, last_joint_state)


def _wait_for_topic(
    gz: str,
    topic: str,
    env: dict[str, str],
    process: subprocess.Popen[str],
    log_path: Path,
) -> None:
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        _assert_process_running(process, log_path)
        if _gz_echo(gz, topic, env, timeout_s=3.0):
            return
    _fail_with_log(f"Gazebo topic did not become readable: {topic}", log_path, "")


def _collect_pose_samples(
    gz: str,
    env: dict[str, str],
    process: subprocess.Popen[str],
    log_path: Path,
    started_at: float,
) -> list[dict[str, tuple[float, float, float]]]:
    samples = []
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline and len(samples) < 6:
        _assert_process_running(process, log_path)
        _publish_scheduled_commands(gz, env, started_at)
        pose_info = _gz_echo(gz, POSE_TOPIC, env, timeout_s=5.0)
        sample = {item_name: _pose_position(pose_info, item_name) for item_name in INITIAL_ITEM_POSES}
        samples.append(sample)
        time.sleep(0.35)
    if len(samples) < 3:
        _fail_with_log("Gazebo did not provide enough pose samples", log_path, str(samples))
    return samples


def _wait_for_expected_routes(
    gz: str,
    env: dict[str, str],
    process: subprocess.Popen[str],
    log_path: Path,
    started_at: float,
) -> tuple[
    dict[str, tuple[str, tuple[float, float, float]]],
    dict[str, list[tuple[float, tuple[float, float, float]]]],
]:
    deadline = time.monotonic() + 55.0
    last_details = ""
    consecutive_passes = 0
    histories: dict[str, list[tuple[float, tuple[float, float, float]]]] = {
        item_name: [] for item_name in ROUTED_ITEM_EXPECTATIONS
    }
    while time.monotonic() < deadline:
        _assert_process_running(process, log_path)
        _publish_scheduled_commands(gz, env, started_at)

        sample_time = time.monotonic()
        pose_info = _gz_echo(gz, POSE_TOPIC, env, timeout_s=7.0)
        positions = _pose_positions(pose_info, ROUTED_ITEM_EXPECTATIONS)
        for item_name, position in positions.items():
            histories[item_name].append((sample_time, position))
        if set(positions) != set(ROUTED_ITEM_EXPECTATIONS):
            last_details = f"missing={set(ROUTED_ITEM_EXPECTATIONS) - set(positions)} positions={positions}"
            consecutive_passes = 0
            time.sleep(0.5)
            continue

        classified = {
            item_name: (_classify_route(position), position)
            for item_name, position in positions.items()
        }
        failures = []
        for item_name, expected_route in ROUTED_ITEM_EXPECTATIONS.items():
            route_name, inside_route, longitudinal_m, lateral_m = classified[item_name][0]
            position = classified[item_name][1]
            if route_name != expected_route or not inside_route or position[2] < ROUTE_MIN_Z_M:
                failures.append(
                    (
                        item_name,
                        expected_route,
                        route_name,
                        inside_route,
                        round(longitudinal_m, 3),
                        round(lateral_m, 3),
                        tuple(round(value, 3) for value in position),
                    )
                )

        if not failures:
            consecutive_passes += 1
            if consecutive_passes >= 2:
                return (
                    {item_name: (classified[item_name][0][0], classified[item_name][1]) for item_name in classified},
                    histories,
                )
        else:
            consecutive_passes = 0
            last_details = "\n".join(str(failure) for failure in failures)

        time.sleep(0.5)

    _fail_with_log("Items did not settle in their expected route chutes", log_path, last_details)


def _assert_route_histories_are_physical(
    histories: dict[str, list[tuple[float, tuple[float, float, float]]]],
) -> None:
    for item_name, history in histories.items():
        assert len(history) >= 4, (item_name, history)
        positions = [position for _, position in history]
        assert all(position[2] >= ROUTE_MIN_Z_M for position in positions), (item_name, positions)

        xy_speeds = []
        z_speeds = []
        xy_accelerations = []
        z_accelerations = []
        for (left_time, left), (right_time, right) in zip(history, history[1:]):
            dt_s = max(right_time - left_time, 0.001)
            xy_speeds.append(math.hypot(right[0] - left[0], right[1] - left[1]) / dt_s)
            z_speeds.append(abs(right[2] - left[2]) / dt_s)
        for index in range(1, len(history) - 1):
            left_time, previous = history[index - 1]
            middle_time, middle = history[index]
            right_time, right = history[index + 1]
            left_dt_s = max(middle_time - left_time, 0.001)
            right_dt_s = max(right_time - middle_time, 0.001)
            previous_xy_speed = math.hypot(middle[0] - previous[0], middle[1] - previous[1]) / left_dt_s
            next_xy_speed = math.hypot(right[0] - middle[0], right[1] - middle[1]) / right_dt_s
            previous_z_speed = abs(middle[2] - previous[2]) / left_dt_s
            next_z_speed = abs(right[2] - middle[2]) / right_dt_s
            xy_accelerations.append(abs(next_xy_speed - previous_xy_speed) / max((left_dt_s + right_dt_s) / 2.0, 0.001))
            z_accelerations.append(abs(next_z_speed - previous_z_speed) / max((left_dt_s + right_dt_s) / 2.0, 0.001))

        assert max(xy_speeds, default=0.0) <= 1.400, (item_name, xy_speeds, positions)
        assert max(z_speeds, default=0.0) <= 0.700, (item_name, z_speeds, positions)
        assert max(xy_accelerations, default=0.0) <= 4.500, (item_name, xy_accelerations, positions)
        assert max(z_accelerations, default=0.0) <= 2.500, (item_name, z_accelerations, positions)

        path_length = sum(
            math.hypot(right[0] - left[0], right[1] - left[1])
            for left, right in zip(positions, positions[1:])
        )
        net_distance = math.hypot(positions[-1][0] - positions[0][0], positions[-1][1] - positions[0][1])
        if path_length >= 0.150:
            assert path_length / max(net_distance, 0.010) <= 3.5, (item_name, path_length, net_distance, positions)


def _gz_echo(gz: str, topic: str, env: dict[str, str], timeout_s: float) -> str:
    try:
        result = subprocess.run(
            [gz, "topic", "-e", "-t", topic, "-n", "1"],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            env=env,
        )
    except subprocess.TimeoutExpired:
        return ""
    return result.stdout + result.stderr if result.returncode == 0 else ""


def _gz_publish_double(gz: str, topic: str, value: float, env: dict[str, str]) -> None:
    subprocess.run(
        [gz, "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {value:.9f}"],
        capture_output=True,
        text=True,
        timeout=4.0,
        env=env,
        check=True,
    )


def _publish_scheduled_commands(gz: str, env: dict[str, str], started_at: float) -> None:
    elapsed_s = time.monotonic() - started_at
    pose_info = _gz_echo(gz, POSE_TOPIC, env, timeout_s=0.7)
    positions = _pose_positions(pose_info, ROUTED_ITEM_EXPECTATIONS) if pose_info else {}
    commands = stage_commands_for_item_positions(positions) if positions else scheduled_stage_commands(elapsed_s)
    for topic, angle_rad in commands.items():
        _gz_publish_double(gz, topic, angle_rad, env)


def _scheduled_command_worker(
    gz: str,
    env: dict[str, str],
    started_at: float,
    stop_event: threading.Event,
) -> None:
    while not stop_event.is_set():
        try:
            _publish_scheduled_commands(gz, env, started_at)
        except (subprocess.SubprocessError, OSError):
            pass
        stop_event.wait(0.2)


def _pose_positions(
    text: str,
    item_names: dict[str, str],
) -> dict[str, tuple[float, float, float]]:
    positions = {}
    for item_name in item_names:
        try:
            positions[item_name] = _pose_position(text, item_name)
        except AssertionError:
            continue
    return positions


def _classify_route(position: tuple[float, float, float]) -> tuple[str, bool, float, float]:
    ranked_routes = []
    for _, route_name, start_fraction, end_fraction, branch_sign, _ in STAGES:
        center_x, center_y, angle = arc_centerline((start_fraction + end_fraction) / 2.0)
        normal_x = -math.sin(angle)
        normal_y = math.cos(angle)
        tangent_x = math.cos(angle)
        tangent_y = math.sin(angle)
        dx = position[0] - center_x
        dy = position[1] - center_y
        longitudinal_m = branch_sign * (dx * normal_x + dy * normal_y)
        lateral_m = dx * tangent_x + dy * tangent_y
        route_start_m = ROLLER_LENGTH_M / 2.0 + SIDE_RAIL_CLEARANCE_M - DIVERT_CHUTE_ENTRY_OVERLAP_M
        route_end_m = route_start_m + DIVERT_CHUTE_LENGTH_M
        inside_route = (
            route_start_m - 0.120 <= longitudinal_m <= route_end_m + 0.180
            and abs(lateral_m) <= DIVERT_CHUTE_WIDTH_M / 2.0 + 0.160
        )
        route_distance = (
            max(0.0, route_start_m - longitudinal_m, longitudinal_m - route_end_m)
            + max(0.0, abs(lateral_m) - DIVERT_CHUTE_WIDTH_M / 2.0)
        )
        ranked_routes.append((not inside_route, route_distance, route_name, inside_route, longitudinal_m, lateral_m))
    _, _, route_name, inside_route, longitudinal_m, lateral_m = min(ranked_routes)
    return route_name, inside_route, longitudinal_m, lateral_m


def _joint_axis_value(text: str, joint_name: str, field: str, default: float | None = None) -> float:
    for block in text.split("\njoint {"):
        if f'name: "{joint_name}"' not in block:
            continue
        if "axis1 {" not in block:
            break
        axis_block = block.split("axis1 {", 1)[1]
        match = re.search(rf"\b{field}: ([^\s]+)", axis_block)
        if match is not None:
            return float(match.group(1))
    if default is not None:
        return default
    raise AssertionError(f"Joint field not found: {joint_name}.{field}")


def _pose_position(text: str, model_name: str) -> tuple[float, float, float]:
    for block in text.split("\npose {"):
        if f'name: "{model_name}"' not in block:
            continue
        return (
            _named_float(block, "x", 0.0),
            _named_float(block, "y", 0.0),
            _named_float(block, "z", 0.0),
        )
    raise AssertionError(f"Pose not found for {model_name}")


def _named_float(text: str, name: str, default: float) -> float:
    match = re.search(rf"\b{name}: ([^\s]+)", text)
    if match is None:
        return default
    return float(match.group(1))


def _assert_process_running(process: subprocess.Popen[str], log_path: Path) -> None:
    if process.poll() is not None:
        _fail_with_log(f"Gazebo exited early with code {process.returncode}", log_path, "")


def _fail_with_log(message: str, log_path: Path, extra: str) -> None:
    log_tail = log_path.read_text(encoding="utf-8", errors="replace")[-4000:] if log_path.exists() else ""
    pytest.fail(f"{message}\n\nLast topic output:\n{extra[-2000:]}\n\nGazebo log tail:\n{log_tail}")


def _stop_process(process: subprocess.Popen[str]) -> None:
    if process.poll() is not None:
        return
    if os.name == "nt":
        process.terminate()
    else:
        os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=8.0)
    except subprocess.TimeoutExpired:
        if os.name == "nt":
            process.kill()
        else:
            os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5.0)
