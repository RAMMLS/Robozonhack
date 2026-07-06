import math

from robozon_conveyor_sim.physics_world import DIVERT_ANGLE_RAD, ITEM_EXPECTED_ROUTES
from robozon_conveyor_sim.routing_schedule import (
    STAGE_ANGLE_BY_ROUTE,
    STAGE_TOPIC_BY_ROUTE,
    stage_commands_for_item_positions,
    item_stage_window_s,
    scheduled_stage_commands,
)


def test_scheduled_commands_preserve_branch_direction_signs():
    item_by_route = {}
    for item_name, route_name in ITEM_EXPECTED_ROUTES.items():
        item_by_route.setdefault(route_name, item_name)

    for route_name, item_name in item_by_route.items():
        start_s, end_s = item_stage_window_s(item_name, route_name)
        commands = scheduled_stage_commands((start_s + end_s) / 2.0)
        angle_rad = commands[STAGE_TOPIC_BY_ROUTE[route_name]]

        assert math.isclose(abs(angle_rad), DIVERT_ANGLE_RAD)
        assert math.isclose(angle_rad, STAGE_ANGLE_BY_ROUTE[route_name])


def test_position_commands_ignore_non_target_items_without_a_target():
    commands = stage_commands_for_item_positions(
        {
            "test_sortable_box": (2.54, 0.0, 0.80),
        }
    )

    assert commands[STAGE_TOPIC_BY_ROUTE["D"]] == 0.0
