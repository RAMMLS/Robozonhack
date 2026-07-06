from __future__ import annotations

from collections.abc import Mapping

from .physics_world import (
    BELT_SPEED_MPS,
    DIVERT_ANGLE_RAD,
    ITEM_EXPECTED_ROUTES,
    ITEM_START_FRACTIONS,
    LENGTH_M,
    ROLLER_LENGTH_M,
    STAGES,
)


COMMAND_LEAD_S = 0.5
COMMAND_TRAIL_S = 8.0
POSITION_COMMAND_LEAD_FRACTION = 0.040
POSITION_COMMAND_TRAIL_FRACTION = 0.220
LANE_COMMAND_HALF_WIDTH_M = ROLLER_LENGTH_M / 2.0 + 0.18
STAGE_TOPIC_BY_ROUTE = {
    route_name: f"/robozon/diverters/{stage_name}/cmd_pos"
    for stage_name, route_name, *_ in STAGES
}
STAGE_ANGLE_BY_ROUTE = {
    route_name: branch_sign * DIVERT_ANGLE_RAD
    for stage_name, route_name, _, _, branch_sign, _ in STAGES
}
STAGE_CENTER_BY_ROUTE = {
    route_name: (start_fraction + end_fraction) / 2.0
    for _, route_name, start_fraction, end_fraction, *_ in STAGES
}
STAGE_SPAN_BY_ROUTE = {
    route_name: (start_fraction, end_fraction)
    for _, route_name, start_fraction, end_fraction, *_ in STAGES
}


def scheduled_stage_commands(elapsed_s: float) -> dict[str, float]:
    commands = {topic: 0.0 for topic in STAGE_TOPIC_BY_ROUTE.values()}
    for item_name, route_name in ITEM_EXPECTED_ROUTES.items():
        start_s, end_s = item_stage_window_s(item_name, route_name)
        if start_s <= elapsed_s <= end_s:
            commands[STAGE_TOPIC_BY_ROUTE[route_name]] = STAGE_ANGLE_BY_ROUTE[route_name]
    return commands


def stage_commands_for_item_positions(
    positions: Mapping[str, tuple[float, float, float]],
) -> dict[str, float]:
    commands = {topic: 0.0 for topic in STAGE_TOPIC_BY_ROUTE.values()}
    stage_active = {route_name: False for route_name in STAGE_TOPIC_BY_ROUTE}

    for item_name, position in positions.items():
        expected_route = ITEM_EXPECTED_ROUTES.get(item_name)
        if expected_route is None:
            continue
        fraction = item_fraction_from_x(position[0])
        if abs(position[1]) > LANE_COMMAND_HALF_WIDTH_M:
            continue

        for route_name, (stage_start, stage_end) in STAGE_SPAN_BY_ROUTE.items():
            in_command_window = (
                stage_start - POSITION_COMMAND_LEAD_FRACTION
                <= fraction
                <= stage_end + POSITION_COMMAND_TRAIL_FRACTION
            )
            if expected_route == route_name and in_command_window:
                stage_active[route_name] = True

    for route_name, active in stage_active.items():
        if active:
            commands[STAGE_TOPIC_BY_ROUTE[route_name]] = STAGE_ANGLE_BY_ROUTE[route_name]
    return commands


def item_fraction_from_x(x_m: float) -> float:
    return max(0.0, min(1.0, x_m / LENGTH_M + 0.5))


def item_arrival_time_s(item_name: str, route_name: str) -> float:
    start_fraction = ITEM_START_FRACTIONS[item_name]
    target_fraction = STAGE_CENTER_BY_ROUTE[route_name]
    return max(0.0, (target_fraction - start_fraction) * LENGTH_M / BELT_SPEED_MPS)


def item_stage_window_s(item_name: str, route_name: str) -> tuple[float, float]:
    start_fraction = ITEM_START_FRACTIONS[item_name]
    stage_start_fraction, stage_end_fraction = STAGE_SPAN_BY_ROUTE[route_name]
    start_s = max(0.0, (stage_start_fraction - start_fraction) * LENGTH_M / BELT_SPEED_MPS - COMMAND_LEAD_S)
    end_s = max(start_s, (stage_end_fraction - start_fraction) * LENGTH_M / BELT_SPEED_MPS + COMMAND_TRAIL_S)
    return start_s, end_s


def all_stage_commands(angle_rad: float) -> Mapping[str, float]:
    return {topic: angle_rad for topic in STAGE_TOPIC_BY_ROUTE.values()}
