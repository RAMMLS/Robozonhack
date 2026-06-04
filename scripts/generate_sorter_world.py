from __future__ import annotations

from pathlib import Path
from typing import Any
import html
import math

import yaml


SCENARIO = Path("simulation/scenarios/pzpn_warehouse.yaml")
OUT = Path("ros2_ws/src/robozon_sorter_sim/worlds/sorter_center.sdf")

CONVEYOR_TYPES = {
    "conveyor",
    "outbound_lane",
    "exception_lane",
    "metering_belt",
    "nbs_belt",
    "three_d_branch",
}

STEEL = [0.34, 0.38, 0.40, 1.0]
DARK_STEEL = [0.12, 0.15, 0.17, 1.0]
ROLLER = [0.66, 0.69, 0.70, 1.0]
YELLOW = [0.95, 0.74, 0.12, 1.0]
OZON_BLUE = [0.0, 0.32, 1.0, 1.0]
GLASS_BLUE = [0.10, 0.55, 0.90, 0.35]
BLACK = [0.02, 0.025, 0.03, 1.0]
WHITE = [0.92, 0.95, 0.96, 1.0]


def main() -> None:
    scenario = yaml.safe_load(SCENARIO.read_text(encoding="utf-8"))
    layout = scenario["layout"]
    world = layout.get("world", {})
    modules = layout.get("modules", [])

    world_name = world.get("name", "robozon_sorter_center")
    floor_size = world.get("floor_size", [28.0, 16.0, 0.05])

    lines = [
        '<?xml version="1.0"?>',
        '<sdf version="1.9">',
        f'  <world name="{_xml(world_name)}">',
        '    <physics name="default_physics" type="ode">',
        '      <max_step_size>0.01</max_step_size>',
        '      <real_time_factor>1.0</real_time_factor>',
        '      <real_time_update_rate>100</real_time_update_rate>',
        '    </physics>',
        '',
        '    <scene>',
        '      <ambient>0.58 0.60 0.62 1</ambient>',
        '      <background>0.80 0.84 0.86 1</background>',
        '      <shadows>true</shadows>',
        '    </scene>',
        '',
        '    <gui fullscreen="0">',
        '      <camera name="warehouse_camera">',
        '        <pose>-8 -7 6.2 1.02 0 0.74</pose>',
        '        <projection_type>perspective</projection_type>',
        '      </camera>',
        '    </gui>',
        '',
        '    <light name="warehouse_key_light" type="directional">',
        '      <pose>-2 -4 8 0 0 0</pose>',
        '      <diffuse>0.92 0.92 0.86 1</diffuse>',
        '      <specular>0.25 0.25 0.22 1</specular>',
        '      <direction>0.25 0.35 -1</direction>',
        '    </light>',
        '    <light name="scan_area_fill_light" type="point">',
        '      <pose>-0.5 0 3.2 0 0 0</pose>',
        '      <diffuse>0.35 0.55 0.85 1</diffuse>',
        '      <specular>0.15 0.25 0.35 1</specular>',
        '      <attenuation>',
        '        <range>12</range>',
        '        <constant>0.8</constant>',
        '        <linear>0.08</linear>',
        '        <quadratic>0.01</quadratic>',
        '      </attenuation>',
        '    </light>',
        '',
    ]

    for module in modules:
        lines.extend(_module_sdf(module))
        lines.append("")

    lines.extend(_warehouse_context_sdf([float(value) for value in floor_size]))
    lines.extend(["  </world>", "</sdf>", ""])
    OUT.write_text("\n".join(lines), encoding="utf-8")
    print(OUT.resolve())


def _module_sdf(module: dict[str, Any]) -> list[str]:
    module_id = str(module["module_id"])
    module_type = str(module.get("module_type", "generic"))
    pose = [float(value) for value in module["pose"]]
    size = [float(value) for value in module["size"]]
    color = [float(value) for value in module.get("color", [0.25, 0.25, 0.25, 1.0])]

    if module_type == "floor":
        parts = _floor_parts(size, color)
    elif module_type in CONVEYOR_TYPES:
        parts = _conveyor_parts(module_id, module_type, pose, size, color)
    elif module_type == "scanner_frame":
        parts = _scanner_parts(module_id, size, color)
    elif module_type == "dws_station":
        parts = _dws_parts(module_id, size, color)
    elif module_type == "tote":
        parts = _tote_parts(size, color)
    elif module_type == "workstation":
        parts = _workstation_parts(size, color)
    elif module_type == "buffer":
        parts = _buffer_parts(size, color)
    else:
        parts = [
            *_collision_box("body_collision", [0, 0, 0, 0, 0, 0], size),
            *_box_visual("body", [0, 0, 0, 0, 0, 0], size, color),
        ]

    return _model_sdf(module_id, pose, parts)


def _floor_parts(size: list[float], color: list[float]) -> list[str]:
    sx, sy, sz = size
    parts = [
        *_collision_box("floor_collision", [0, 0, 0, 0, 0, 0], size),
        *_box_visual("floor_slab", [0, 0, 0, 0, 0, 0], size, color),
    ]

    top_z = sz / 2 + 0.006
    for index, x in enumerate(_frange(-sx / 2, sx / 2, 1.0)):
        line_color = [0.50, 0.53, 0.53, 1.0] if index % 2 == 0 else [0.45, 0.48, 0.48, 1.0]
        parts.extend(
            _box_visual(
                f"floor_grid_x_{index}",
                [x, 0, top_z, 0, 0, 0],
                [0.018, sy, 0.008],
                line_color,
                cast_shadows=False,
            )
        )
    for index, y in enumerate(_frange(-sy / 2, sy / 2, 1.0)):
        parts.extend(
            _box_visual(
                f"floor_grid_y_{index}",
                [0, y, top_z + 0.002, 0, 0, 0],
                [sx, 0.018, 0.008],
                [0.48, 0.51, 0.51, 1.0],
                cast_shadows=False,
            )
        )

    for index, y in enumerate([-0.88, 0.88, -4.65, 4.65]):
        parts.extend(
            _box_visual(
                f"safety_lane_{index}",
                [0, y, top_z + 0.006, 0, 0, 0],
                [22.0, 0.055, 0.012],
                YELLOW,
                cast_shadows=False,
            )
        )

    for index, y in enumerate([-2.6, 0.0, 2.6]):
        parts.extend(
            _box_visual(
                f"inbound_dock_marker_{index}",
                [-12.2, y, top_z + 0.01, 0, 0, 0],
                [1.2, 0.85, 0.014],
                [0.12, 0.28, 0.52, 1.0],
                cast_shadows=False,
            )
        )

    return parts


def _conveyor_parts(
    module_id: str,
    module_type: str,
    pose: list[float],
    size: list[float],
    color: list[float],
) -> list[str]:
    sx, sy, sz = size
    base_color = DARK_STEEL if module_type != "outbound_lane" else [0.16, 0.18, 0.19, 1.0]
    belt_color = color
    parts = [
        *_collision_box("base_collision", [0, 0, 0, 0, 0, 0], [sx, sy, sz]),
        *_box_visual("base_frame", [0, 0, -0.01, 0, 0, 0], [sx, sy, sz], base_color),
        *_box_visual(
            "moving_belt",
            [0, 0, sz / 2 + 0.032, 0, 0, 0],
            [sx * 0.95, sy * 0.72, 0.035],
            belt_color,
        ),
    ]

    rail_height = 0.22 if sy >= 0.42 else 0.14
    rail_width = 0.055 if sy >= 0.42 else 0.035
    rail_z = sz / 2 + rail_height / 2 + 0.04
    for side, y in [("left", -sy * 0.52), ("right", sy * 0.52)]:
        parts.extend(
            _box_visual(
                f"side_rail_{side}",
                [0, y, rail_z, 0, 0, 0],
                [sx * 0.98, rail_width, rail_height],
                STEEL,
            )
        )

    roller_count = max(4, min(24, int(sx / 0.42) + 1))
    roller_z = sz / 2 + 0.065
    for index in range(roller_count):
        ratio = index / max(roller_count - 1, 1)
        x = -sx * 0.43 + sx * 0.86 * ratio
        parts.extend(
            _cylinder_visual(
                f"roller_{index:02d}",
                [x, 0, roller_z, math.pi / 2, 0, 0],
                radius=0.045 if sy >= 0.42 else 0.028,
                length=sy * 0.76,
                color=ROLLER if index % 2 == 0 else [0.52, 0.55, 0.56, 1.0],
            )
        )

    arrow_count = max(1, min(6, int(sx / 2.2)))
    for index in range(arrow_count):
        x = -sx * 0.35 + index * (sx * 0.70 / max(arrow_count - 1, 1))
        parts.extend(_flow_arrow_parts(index, x, sz / 2 + 0.058, sy))

    leg_height = max(pose[2] - sz / 2, 0.15)
    leg_z = -sz / 2 - leg_height / 2
    if module_type not in {"metering_belt", "nbs_belt"}:
        for index, (x, y) in enumerate(
            [
                (-sx * 0.42, -sy * 0.38),
                (-sx * 0.42, sy * 0.38),
                (sx * 0.42, -sy * 0.38),
                (sx * 0.42, sy * 0.38),
            ]
        ):
            parts.extend(
                _box_visual(
                    f"support_leg_{index}",
                    [x, y, leg_z, 0, 0, 0],
                    [0.08, 0.08, leg_height],
                    STEEL,
                )
            )

    if module_type == "outbound_lane":
        parts.extend(
            _box_visual(
                "route_color_tag",
                [sx * 0.36, 0, sz / 2 + 0.12, 0, 0, 0],
                [0.26, sy * 0.92, 0.09],
                color,
            )
        )

    if module_type == "three_d_branch" and "deck" in module_id:
        parts.extend(_sorter_deck_tiles(sx, sy, sz))

    return parts


def _flow_arrow_parts(index: int, x: float, z: float, sy: float) -> list[str]:
    color = OZON_BLUE if index % 2 == 0 else WHITE
    width = min(0.28, sy * 0.38)
    return [
        *_box_visual(
            f"flow_arrow_{index}_shaft",
            [x - 0.09, 0, z, 0, 0, 0],
            [0.28, width * 0.34, 0.014],
            color,
            cast_shadows=False,
        ),
        *_box_visual(
            f"flow_arrow_{index}_head_l",
            [x + 0.08, -width * 0.13, z + 0.002, 0, 0, -0.72],
            [0.22, width * 0.26, 0.014],
            color,
            cast_shadows=False,
        ),
        *_box_visual(
            f"flow_arrow_{index}_head_r",
            [x + 0.08, width * 0.13, z + 0.002, 0, 0, 0.72],
            [0.22, width * 0.26, 0.014],
            color,
            cast_shadows=False,
        ),
    ]


def _sorter_deck_tiles(sx: float, sy: float, sz: float) -> list[str]:
    parts: list[str] = []
    columns = 5
    rows = 3
    for col in range(columns):
        for row in range(rows):
            x = -sx * 0.36 + col * (sx * 0.72 / max(columns - 1, 1))
            y = -sy * 0.30 + row * (sy * 0.30)
            parts.extend(
                _box_visual(
                    f"crossbelt_tile_{col}_{row}",
                    [x, y, sz / 2 + 0.075, 0, 0, 0],
                    [sx * 0.11, sy * 0.20, 0.025],
                    [0.18, 0.20, 0.36, 1.0] if (col + row) % 2 else [0.42, 0.32, 0.68, 1.0],
                )
            )
    return parts


def _scanner_parts(module_id: str, size: list[float], color: list[float]) -> list[str]:
    sx, sy, sz = size
    parts = [
        *_collision_box("frame_collision", [0, 0, 0, 0, 0, 0], size),
        *_box_visual("frame_body", [0, 0, 0, 0, 0, 0], size, color),
    ]
    if "top" in module_id:
        parts.extend(
            _box_visual(
                "blue_scan_volume",
                [0, 0, -0.55, 0, 0, 0],
                [0.035, max(sy * 0.95, 1.0), 1.05],
                GLASS_BLUE,
                transparency=0.45,
                cast_shadows=False,
            )
        )
        for index, y in enumerate([-0.48, 0.0, 0.48]):
            parts.extend(
                _sphere_visual(
                    f"camera_lens_{index}",
                    [0.0, y, -0.08, 0, 0, 0],
                    radius=0.075,
                    color=[0.02, 0.03, 0.08, 1.0],
                )
            )
    else:
        parts.extend(
            _box_visual(
                "status_strip",
                [0, 0, sz * 0.32, 0, 0, 0],
                [sx * 1.05, sy * 1.05, 0.12],
                OZON_BLUE,
                cast_shadows=False,
            )
        )
    return parts


def _dws_parts(module_id: str, size: list[float], color: list[float]) -> list[str]:
    sx, sy, sz = size
    parts = [
        *_collision_box("dws_collision", [0, 0, 0, 0, 0, 0], size),
        *_box_visual("dws_body", [0, 0, 0, 0, 0, 0], size, color),
    ]
    if "scale" in module_id:
        parts.extend(
            [
                *_box_visual(
                    "load_cell_plate",
                    [0, 0, sz / 2 + 0.018, 0, 0, 0],
                    [sx * 0.88, sy * 0.80, 0.025],
                    [0.72, 0.74, 0.76, 1.0],
                ),
                *_box_visual(
                    "barcode_trigger_line",
                    [0.25, 0, sz / 2 + 0.035, 0, 0, 0],
                    [0.04, sy * 0.86, 0.016],
                    OZON_BLUE,
                    cast_shadows=False,
                ),
            ]
        )
    else:
        for index, y in enumerate([-0.42, 0.0, 0.42]):
            parts.extend(
                _sphere_visual(
                    f"ovh_sensor_{index}",
                    [0, y, -0.05, 0, 0, 0],
                    radius=0.06,
                    color=[0.03, 0.03, 0.05, 1.0],
                )
            )
        parts.extend(
            _box_visual(
                "magenta_scan_sheet",
                [0, 0, -0.55, 0, 0, 0],
                [0.035, sy * 0.92, 0.95],
                [0.85, 0.18, 0.95, 0.42],
                transparency=0.45,
                cast_shadows=False,
            )
        )
    return parts


def _tote_parts(size: list[float], color: list[float]) -> list[str]:
    sx, sy, sz = size
    wall = 0.08
    parts = [
        *_collision_box("tote_collision", [0, 0, 0, 0, 0, 0], size),
        *_box_visual("bottom", [0, 0, -sz / 2 + wall / 2, 0, 0, 0], [sx, sy, wall], color),
        *_box_visual("left_wall", [0, -sy / 2 + wall / 2, 0, 0, 0, 0], [sx, wall, sz], color),
        *_box_visual("right_wall", [0, sy / 2 - wall / 2, 0, 0, 0, 0], [sx, wall, sz], color),
        *_box_visual("front_wall", [-sx / 2 + wall / 2, 0, 0, 0, 0, 0], [wall, sy, sz], color),
        *_box_visual("back_wall", [sx / 2 - wall / 2, 0, 0, 0, 0, 0], [wall, sy, sz], color),
        *_box_visual(
            "white_route_label",
            [-sx / 2 - 0.006, 0, sz * 0.18, 0, 0, 0],
            [0.014, sy * 0.55, sz * 0.28],
            WHITE,
            cast_shadows=False,
        ),
    ]
    return parts


def _workstation_parts(size: list[float], color: list[float]) -> list[str]:
    sx, sy, sz = size
    parts = [
        *_collision_box("station_collision", [0, 0, 0, 0, 0, 0], size),
        *_box_visual("desk", [0, 0, 0, 0, 0, 0], size, color),
        *_box_visual(
            "screen",
            [0.18, -sy * 0.22, sz / 2 + 0.34, 0, 0, 0],
            [0.52, 0.05, 0.36],
            [0.02, 0.03, 0.05, 1.0],
        ),
        *_box_visual(
            "screen_glow",
            [0.18, -sy * 0.255, sz / 2 + 0.34, 0, 0, 0],
            [0.44, 0.012, 0.27],
            OZON_BLUE,
            cast_shadows=False,
        ),
        *_box_visual(
            "hand_scanner",
            [-0.35, sy * 0.18, sz / 2 + 0.16, 0, 0, -0.35],
            [0.28, 0.06, 0.08],
            BLACK,
        ),
    ]
    for index, (x, y) in enumerate(
        [(-sx * 0.40, -sy * 0.35), (-sx * 0.40, sy * 0.35), (sx * 0.40, -sy * 0.35), (sx * 0.40, sy * 0.35)]
    ):
        parts.extend(
            _box_visual(
                f"desk_leg_{index}",
                [x, y, -sz / 2 - 0.20, 0, 0, 0],
                [0.07, 0.07, 0.40],
                STEEL,
            )
        )
    return parts


def _buffer_parts(size: list[float], color: list[float]) -> list[str]:
    sx, sy, sz = size
    parts = [
        *_collision_box("buffer_collision", [0, 0, 0, 0, 0, 0], size),
        *_box_visual("pallet_base", [0, 0, -sz / 2 + 0.06, 0, 0, 0], [sx, sy, 0.12], color),
    ]
    for index, (x, y, z) in enumerate(
        [
            (-0.30, -0.22, -0.05),
            (0.22, -0.12, 0.06),
            (-0.10, 0.24, 0.10),
            (0.36, 0.22, 0.22),
        ]
    ):
        parts.extend(
            _box_visual(
                f"buffer_box_{index}",
                [x, y, z, 0, 0, 0.08 * index],
                [0.48, 0.32, 0.22],
                [0.58, 0.40, 0.23, 1.0],
            )
        )
        parts.extend(
            _box_visual(
                f"buffer_box_tape_{index}",
                [x, y, z + 0.115, 0, 0, 0.08 * index],
                [0.50, 0.055, 0.014],
                OZON_BLUE,
                cast_shadows=False,
            )
        )
    return parts


def _warehouse_context_sdf(floor_size: list[float]) -> list[str]:
    sx, sy, _ = floor_size
    parts: list[str] = []

    wall_color = [0.63, 0.67, 0.69, 1.0]
    parts.extend(_box_visual("left_wall", [-sx / 2 - 0.08, 0, 1.25, 0, 0, 0], [0.12, sy, 2.5], wall_color))
    parts.extend(_box_visual("rear_wall", [0, sy / 2 + 0.08, 1.25, 0, 0, 0], [sx, 0.12, 2.5], wall_color))
    parts.extend(_box_visual("front_low_guard", [0, -sy / 2 - 0.08, 0.55, 0, 0, 0], [sx, 0.10, 1.1], [0.50, 0.54, 0.55, 0.72], transparency=0.25))

    for index, y in enumerate([-2.6, 0.0, 2.6]):
        parts.extend(_dock_door_parts(index, -sx / 2 - 0.13, y))

    for shelf_index, y in enumerate([sy / 2 - 1.0, -sy / 2 + 1.0]):
        for bay in range(6):
            x = -3.5 + bay * 2.25
            parts.extend(_rack_bay_parts(shelf_index, bay, x, y))

    for index, (x, y) in enumerate(
        [
            (-7.5, -1.1),
            (-7.5, 1.1),
            (-1.6, -0.95),
            (-1.6, 0.95),
            (3.5, -0.95),
            (3.5, 0.95),
            (5.0, -4.4),
            (7.5, 4.1),
        ]
    ):
        parts.extend(
            _cylinder_visual(
                f"safety_bollard_{index}",
                [x, y, 0.36, 0, 0, 0],
                radius=0.075,
                length=0.72,
                color=YELLOW,
            )
        )

    parts.extend(_status_stack_parts(9.7, -5.0))

    return [
        '    <model name="warehouse_context">',
        "      <static>true</static>",
        "      <pose>0 0 0 0 0 0</pose>",
        '      <link name="warehouse_context_link">',
        *parts,
        "      </link>",
        "    </model>",
        "",
    ]


def _dock_door_parts(index: int, x: float, y: float) -> list[str]:
    return [
        *_box_visual(f"dock_{index}_door_panel", [x, y, 0.95, 0, 0, 0], [0.055, 1.35, 1.55], [0.18, 0.31, 0.46, 1.0]),
        *_box_visual(f"dock_{index}_header", [x - 0.015, y, 1.78, 0, 0, 0], [0.09, 1.55, 0.12], STEEL),
        *_box_visual(f"dock_{index}_left_post", [x - 0.015, y - 0.76, 0.92, 0, 0, 0], [0.09, 0.09, 1.62], STEEL),
        *_box_visual(f"dock_{index}_right_post", [x - 0.015, y + 0.76, 0.92, 0, 0, 0], [0.09, 0.09, 1.62], STEEL),
        *_box_visual(f"dock_{index}_number_plate", [x - 0.055, y, 1.95, 0, 0, 0], [0.035, 0.46, 0.18], WHITE, cast_shadows=False),
    ]


def _rack_bay_parts(shelf_index: int, bay: int, x: float, y: float) -> list[str]:
    parts: list[str] = []
    for post_index, dx in enumerate([-0.9, 0.9]):
        parts.extend(
            _box_visual(
                f"rack_{shelf_index}_{bay}_post_{post_index}",
                [x + dx, y, 0.95, 0, 0, 0],
                [0.08, 0.08, 1.90],
                STEEL,
            )
        )
    for level in range(3):
        z = 0.35 + level * 0.58
        parts.extend(
            _box_visual(
                f"rack_{shelf_index}_{bay}_shelf_{level}",
                [x, y, z, 0, 0, 0],
                [1.85, 0.22, 0.07],
                [0.22, 0.25, 0.27, 1.0],
            )
        )
        parts.extend(
            _box_visual(
                f"rack_{shelf_index}_{bay}_tote_{level}",
                [x - 0.28 + 0.18 * level, y, z + 0.20, 0, 0, 0],
                [0.48, 0.34, 0.24],
                [0.36, 0.47, 0.60, 1.0] if level % 2 else [0.55, 0.39, 0.22, 1.0],
            )
        )
    return parts


def _status_stack_parts(x: float, y: float) -> list[str]:
    return [
        *_box_visual("status_stack_pole", [x, y, 0.75, 0, 0, 0], [0.06, 0.06, 1.5], STEEL),
        *_sphere_visual("status_light_green", [x, y, 1.45, 0, 0, 0], 0.13, [0.10, 0.95, 0.30, 1.0], emissive=[0.05, 0.65, 0.10, 1.0]),
        *_sphere_visual("status_light_yellow", [x, y, 1.72, 0, 0, 0], 0.13, [0.95, 0.75, 0.12, 1.0], emissive=[0.55, 0.35, 0.02, 1.0]),
        *_sphere_visual("status_light_red", [x, y, 1.99, 0, 0, 0], 0.13, [0.95, 0.12, 0.08, 1.0], emissive=[0.55, 0.02, 0.02, 1.0]),
    ]


def _model_sdf(model_name: str, pose: list[float], link_children: list[str]) -> list[str]:
    safe_model = _xml(model_name)
    safe_link = _xml(f"{model_name}_link")
    return [
        f'    <model name="{safe_model}">',
        "      <static>true</static>",
        f"      <pose>{_pose(pose)}</pose>",
        f'      <link name="{safe_link}">',
        *link_children,
        "      </link>",
        "    </model>",
    ]


def _collision_box(name: str, pose: list[float], size: list[float]) -> list[str]:
    return [
        f'        <collision name="{_xml(name)}">',
        f"          <pose>{_pose6(pose)}</pose>",
        "          <geometry>",
        "            <box>",
        f"              <size>{_vec(size)}</size>",
        "            </box>",
        "          </geometry>",
        "        </collision>",
    ]


def _box_visual(
    name: str,
    pose: list[float],
    size: list[float],
    color: list[float],
    *,
    transparency: float | None = None,
    cast_shadows: bool = True,
) -> list[str]:
    return [
        f'        <visual name="{_xml(name)}">',
        f"          <pose>{_pose6(pose)}</pose>",
        f"          <cast_shadows>{str(cast_shadows).lower()}</cast_shadows>",
        "          <geometry>",
        "            <box>",
        f"              <size>{_vec(size)}</size>",
        "            </box>",
        "          </geometry>",
        *_material_lines(color, transparency=transparency),
        "        </visual>",
    ]


def _cylinder_visual(
    name: str,
    pose: list[float],
    *,
    radius: float,
    length: float,
    color: list[float],
    emissive: list[float] | None = None,
) -> list[str]:
    return [
        f'        <visual name="{_xml(name)}">',
        f"          <pose>{_pose6(pose)}</pose>",
        "          <geometry>",
        "            <cylinder>",
        f"              <radius>{radius:g}</radius>",
        f"              <length>{length:g}</length>",
        "            </cylinder>",
        "          </geometry>",
        *_material_lines(color, emissive=emissive),
        "        </visual>",
    ]


def _sphere_visual(
    name: str,
    pose: list[float],
    radius: float,
    color: list[float],
    *,
    emissive: list[float] | None = None,
) -> list[str]:
    return [
        f'        <visual name="{_xml(name)}">',
        f"          <pose>{_pose6(pose)}</pose>",
        "          <geometry>",
        "            <sphere>",
        f"              <radius>{radius:g}</radius>",
        "            </sphere>",
        "          </geometry>",
        *_material_lines(color, emissive=emissive),
        "        </visual>",
    ]


def _material_lines(
    color: list[float],
    *,
    transparency: float | None = None,
    emissive: list[float] | None = None,
) -> list[str]:
    spec = [0.18, 0.18, 0.18, 1.0]
    lines = [
        "          <material>",
        f"            <ambient>{_vec(color)}</ambient>",
        f"            <diffuse>{_vec(color)}</diffuse>",
        f"            <specular>{_vec(spec)}</specular>",
    ]
    if emissive is not None:
        lines.append(f"            <emissive>{_vec(emissive)}</emissive>")
    lines.append("          </material>")
    if transparency is not None:
        lines.append(f"          <transparency>{float(transparency):g}</transparency>")
    return lines


def _frange(start: float, stop: float, step: float) -> list[float]:
    values = []
    current = start
    while current <= stop + 1e-6:
        values.append(round(current, 4))
        current += step
    return values


def _pose(values: list[float]) -> str:
    x, y, z, yaw = [float(value) for value in values]
    return f"{x:g} {y:g} {z:g} 0 0 {yaw:g}"


def _pose6(values: list[float]) -> str:
    x, y, z, roll, pitch, yaw = [float(value) for value in values]
    return f"{x:g} {y:g} {z:g} {roll:g} {pitch:g} {yaw:g}"


def _vec(values: list[float]) -> str:
    return " ".join(f"{float(value):g}" for value in values)


def _xml(value: str) -> str:
    return html.escape(value, quote=True)


if __name__ == "__main__":
    main()
