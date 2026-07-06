from __future__ import annotations

from argparse import ArgumentParser
from pathlib import Path
import math


LENGTH_M = 7.6
HEIGHT_M = 0.7
ROLLER_COUNT = 109
ROLLER_RADIUS_M = 0.032
ROLLER_LENGTH_M = 0.58
ROLLER_PITCH_M = LENGTH_M / ROLLER_COUNT
ROLLER_CENTER_Z_M = HEIGHT_M + ROLLER_RADIUS_M
ROLLER_TOP_Z_M = ROLLER_CENTER_Z_M + ROLLER_RADIUS_M
BELT_SPEED_MPS = 0.14
ROLLER_SURFACE_SPEED_MPS = 3.0
ROLLER_SPEED_RADPS = ROLLER_SURFACE_SPEED_MPS / ROLLER_RADIUS_M
PHYSICS_STEP_S = 0.001
DIVERT_ANGLE_RAD = math.radians(45.0)
DIVERT_CLEARANCE_FRACTION = 0.055
TRANSFER_PLATE_OVERLAP_FRACTION = 0.010
MIN_CARGO_FOOTPRINT_M = 0.050
MAX_UNSUPPORTED_GAP_M = 0.020
GAP_FILLER_THICKNESS_M = 0.010
GAP_FILLER_TOP_DROP_M = 0.018
CIRCULAR_PATCH_RADIUS_M = 0.46
CIRCULAR_PATCH_ROLLER_COUNT = 12
CIRCULAR_PATCH_ROLLER_PITCH_M = 0.080
CIRCULAR_PATCH_EDGE_MARGIN_M = 0.035
CIRCULAR_PATCH_SUPPORT_THICKNESS_M = 0.024
ARC_TOTAL_RAD = 1.0
ARC_RADIUS_M = LENGTH_M
ARC_SAGITTA_M = 0.0
SIDE_RAIL_HEIGHT_M = 0.42
SIDE_RAIL_THICKNESS_M = 0.055
SIDE_RAIL_CLEARANCE_M = 0.055
RAIL_SEGMENT_COUNT = 24
END_GUARD_HEIGHT_M = 0.42
END_GUARD_THICKNESS_M = 0.070
END_GUARD_CLEARANCE_M = 0.080
EXIT_TRAY_LENGTH_M = 0.92
EXIT_TRAY_FLOOR_THICKNESS_M = 0.040
EXIT_TRAY_FLOOR_CLEARANCE_M = 0.035
EXIT_TRAY_SIDE_OVERLAP_M = 0.22
DIVERT_CHUTE_LENGTH_M = 2.60
DIVERT_CHUTE_WIDTH_M = 0.80
DIVERT_CHUTE_ENTRY_OVERLAP_M = 0.220
DIVERT_CHUTE_FLOOR_THICKNESS_M = 0.040
DIVERT_CHUTE_SLOPE_RAD = math.radians(5.0)
DIVERT_CHUTE_WALL_HEIGHT_M = 0.34
DIVERT_CHUTE_WALL_THICKNESS_M = 0.040
CHUTE_ROLLER_COUNT = 32
CHUTE_ROLLER_RADIUS_M = 0.025
CHUTE_ROLLER_START_OFFSET_M = (
    CIRCULAR_PATCH_RADIUS_M + ROLLER_RADIUS_M + CHUTE_ROLLER_RADIUS_M + MAX_UNSUPPORTED_GAP_M * 0.9
)
CHUTE_ROLLER_PITCH_M = 0.068
CHUTE_ROLLER_SPEED_RADPS = ROLLER_SURFACE_SPEED_MPS / CHUTE_ROLLER_RADIUS_M

STAGES = (
    ("stage_1_size", "C", 0.66, 0.72, 1.0, (0.95, 0.48, 0.15, 0.45)),
    ("stage_2_round", "D", 0.80, 0.86, 1.0, (0.58, 0.34, 0.95, 0.45)),
    ("stage_3_sortable", "B", 0.94, 1.00, 1.0, (0.10, 0.72, 0.36, 0.45)),
)
ITEM_START_FRACTIONS = {
    "queue_wrong_dimensions_00": 0.020,
    "test_wrong_dimensions_box": 0.080,
    "queue_round_bottle_c_00": 0.220,
    "test_round_bottle": 0.280,
    "queue_sortable_box_d_01": 0.340,
    "queue_sortable_box_d_00": 0.400,
    "queue_sortable_box_b_00": 0.540,
    "test_sortable_box": 0.620,
}
ITEM_EXPECTED_ROUTES = {
    "queue_wrong_dimensions_00": "C",
    "test_wrong_dimensions_box": "C",
    "queue_round_bottle_c_00": "D",
    "queue_sortable_box_d_00": "D",
    "test_round_bottle": "D",
    "queue_sortable_box_d_01": "D",
    "queue_sortable_box_b_00": "B",
    "test_sortable_box": "B",
}


def arc_angle_for_fraction(fraction: float) -> float:
    return 0.0


def arc_centerline(fraction: float) -> tuple[float, float, float]:
    clamped = max(0.0, min(1.0, fraction))
    x_m = (clamped - 0.5) * LENGTH_M
    return x_m, 0.0, 0.0


def stage_for_fraction(fraction: float) -> tuple[str, str, float, float, float, tuple[float, float, float, float]] | None:
    for stage in STAGES:
        _, _, start_fraction, end_fraction, _, _ = stage
        if start_fraction <= fraction <= end_fraction:
            return stage
    return None


def divert_target_for_fraction(fraction: float) -> float:
    stage = stage_for_fraction(fraction)
    if stage is not None:
        return stage[4] * DIVERT_ANGLE_RAD
    return 0.0


def is_divert_clearance_fraction(fraction: float) -> bool:
    for _, _, start_fraction, end_fraction, _, _ in STAGES:
        if start_fraction - DIVERT_CLEARANCE_FRACTION <= fraction < start_fraction:
            return True
        if end_fraction < fraction <= end_fraction + DIVERT_CLEARANCE_FRACTION:
            return True
    return False


def is_divert_patch_fraction(fraction: float) -> bool:
    for _, _, start_fraction, end_fraction, _, _ in STAGES:
        if start_fraction - DIVERT_CLEARANCE_FRACTION <= fraction <= end_fraction + DIVERT_CLEARANCE_FRACTION:
            return True
    return False


def roller_specs() -> list[tuple[int, float, float, float, float, str | None]]:
    return [
        (
            index,
            *arc_centerline(index / (ROLLER_COUNT - 1)),
            divert_target_for_fraction(index / (ROLLER_COUNT - 1)),
            stage_for_fraction(index / (ROLLER_COUNT - 1))[0]
            if stage_for_fraction(index / (ROLLER_COUNT - 1)) is not None
            else None,
        )
        for index in range(ROLLER_COUNT)
        if not is_divert_patch_fraction(index / (ROLLER_COUNT - 1))
    ]


def roller_positions() -> list[float]:
    return [spec[1] for spec in roller_specs()]


def circular_patch_specs() -> list[tuple[str, str, float, float, float, float, str]]:
    specs = []
    row_center = (CIRCULAR_PATCH_ROLLER_COUNT - 1) / 2.0
    for stage_name, route_name, start_fraction, end_fraction, branch_sign, _ in STAGES:
        center_fraction = (start_fraction + end_fraction) / 2.0
        center_x, center_y, base_angle = arc_centerline(center_fraction)
        spacing_axis_x = math.cos(base_angle)
        spacing_axis_y = math.sin(base_angle)
        for row_index in range(CIRCULAR_PATCH_ROLLER_COUNT):
            offset = (row_index - row_center) * CIRCULAR_PATCH_ROLLER_PITCH_M
            chord_half = math.sqrt(max(CIRCULAR_PATCH_RADIUS_M * CIRCULAR_PATCH_RADIUS_M - offset * offset, 0.0))
            length = max(0.18, 2.0 * chord_half - 2.0 * CIRCULAR_PATCH_EDGE_MARGIN_M)
            x_m = center_x + spacing_axis_x * offset
            y_m = center_y + spacing_axis_y * offset
            specs.append((f"{route_name}_patch_roller_{row_index:02d}", stage_name, x_m, y_m, base_angle, length, route_name))
    return specs


def circular_patch_platform_specs() -> list[tuple[str, str, float, float, float, float, tuple[float, float, float, float]]]:
    return [
        (
            stage_name,
            route_name,
            *arc_centerline((start_fraction + end_fraction) / 2.0),
            branch_sign,
            color,
        )
        for stage_name, route_name, start_fraction, end_fraction, branch_sign, color in STAGES
    ]


def side_rail_open_for_fraction(fraction: float, side_sign: float) -> bool:
    for _, _, start_fraction, end_fraction, branch_sign, _ in STAGES:
        opening_margin = 0.035
        if (
            branch_sign == side_sign
            and start_fraction - opening_margin <= fraction <= end_fraction + opening_margin
        ):
            return True
    return False


def cylinder_inertia(mass_kg: float, radius_m: float, length_m: float) -> tuple[float, float, float]:
    axial = 0.5 * mass_kg * radius_m * radius_m
    transverse = mass_kg * (3.0 * radius_m * radius_m + length_m * length_m) / 12.0
    return transverse, axial, transverse


def vertical_cylinder_inertia(mass_kg: float, radius_m: float, length_m: float) -> tuple[float, float, float]:
    axial = 0.5 * mass_kg * radius_m * radius_m
    transverse = mass_kg * (3.0 * radius_m * radius_m + length_m * length_m) / 12.0
    return transverse, transverse, axial


def box_inertia(mass_kg: float, size: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z = size
    return (
        mass_kg * (y * y + z * z) / 12.0,
        mass_kg * (x * x + z * z) / 12.0,
        mass_kg * (x * x + y * y) / 12.0,
    )


def inertial_xml(mass_kg: float, inertia: tuple[float, float, float], indent: str = "        ") -> str:
    ixx, iyy, izz = inertia
    return f"""
{indent}<inertial>
{indent}  <mass>{mass_kg:.6f}</mass>
{indent}  <inertia>
{indent}    <ixx>{ixx:.9f}</ixx>
{indent}    <ixy>0</ixy>
{indent}    <ixz>0</ixz>
{indent}    <iyy>{iyy:.9f}</iyy>
{indent}    <iyz>0</iyz>
{indent}    <izz>{izz:.9f}</izz>
{indent}  </inertia>
{indent}</inertial>"""


def friction_xml(mu: float = 1.8, mu2: float = 1.8, indent: str = "          ") -> str:
    return f"""
{indent}<surface>
{indent}  <friction>
{indent}    <ode>
{indent}      <mu>{mu:.3f}</mu>
{indent}      <mu2>{mu2:.3f}</mu2>
{indent}    </ode>
{indent}  </friction>
{indent}  <contact>
{indent}    <ode>
{indent}      <kp>500000</kp>
{indent}      <kd>80</kd>
{indent}      <max_vel>0.050</max_vel>
{indent}      <min_depth>0.002</min_depth>
{indent}    </ode>
{indent}  </contact>
{indent}</surface>"""


def material_xml(color: tuple[float, float, float, float], indent: str = "          ") -> str:
    r, g, b, a = color
    return f"""
{indent}<material>
{indent}  <ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient>
{indent}  <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse>
{indent}  <specular>0.25 0.25 0.25 1</specular>
{indent}</material>"""


def roller_xml(
    index: int,
    x_m: float,
    y_m: float,
    angle: float,
    target_steer_rad: float,
    stage_name: str | None,
) -> str:
    ixx, iyy, izz = cylinder_inertia(0.34, ROLLER_RADIUS_M, ROLLER_LENGTH_M)
    return f"""
      <link name="roller_{index:02d}">
        <pose>{x_m:.6f} {y_m:.6f} {ROLLER_CENTER_Z_M:.6f} 0 0 {angle:.9f}</pose>
{inertial_xml(0.34, (ixx, iyy, izz), "        ")}
        <collision name="roller_collision">
          <pose>0 0 0 1.570796327 0 0</pose>
          <geometry>
            <cylinder>
              <radius>{ROLLER_RADIUS_M:.6f}</radius>
              <length>{ROLLER_LENGTH_M:.6f}</length>
            </cylinder>
          </geometry>{friction_xml(4.8, 4.8, "          ")}
        </collision>
        <visual name="roller_visual">
          <pose>0 0 0 1.570796327 0 0</pose>
          <geometry>
            <cylinder>
              <radius>{ROLLER_RADIUS_M:.6f}</radius>
              <length>{ROLLER_LENGTH_M:.6f}</length>
            </cylinder>
          </geometry>{material_xml((0.58, 0.61, 0.64, 1.0), "          ")}
        </visual>
        <visual name="roller_stripe">
          <pose>{ROLLER_RADIUS_M * 0.70:.6f} 0 {ROLLER_RADIUS_M * 0.70:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>0.014 {ROLLER_LENGTH_M + 0.010:.6f} 0.010</size>
            </box>
          </geometry>{material_xml((0.02, 0.08, 0.12, 1.0), "          ")}
        </visual>
      </link>
      <joint name="roller_{index:02d}_spin_joint" type="revolute">
        <parent>base_link</parent>
        <child>roller_{index:02d}</child>
        <axis>
          <xyz>0 1 0</xyz>
          <dynamics>
            <damping>0.0002</damping>
            <friction>0.0001</friction>
          </dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-controller-system"
              name="gz::sim::systems::JointController">
        <joint_name>roller_{index:02d}_spin_joint</joint_name>
        <initial_velocity>{ROLLER_SPEED_RADPS:.9f}</initial_velocity>
        <use_force_commands>true</use_force_commands>
        <p_gain>0.18</p_gain>
        <i_gain>0.02</i_gain>
        <d_gain>0</d_gain>
        <i_max>8</i_max>
        <i_min>-8</i_min>
        <cmd_max>30</cmd_max>
        <cmd_min>-30</cmd_min>
      </plugin>"""


def circular_patch_roller_xml(
    name: str,
    stage_name: str,
    x_m: float,
    y_m: float,
    base_angle: float,
    length_m: float,
    route_name: str,
) -> str:
    ixx, iyy, izz = cylinder_inertia(0.28, ROLLER_RADIUS_M, length_m)
    return f"""
      <link name="{name}">
        <pose>{x_m:.6f} {y_m:.6f} {ROLLER_CENTER_Z_M:.6f} 0 0 {base_angle:.9f}</pose>
{inertial_xml(0.28, (ixx, iyy, izz), "        ")}
        <collision name="roller_collision">
          <pose>0 0 0 1.570796327 0 0</pose>
          <geometry>
            <cylinder>
              <radius>{ROLLER_RADIUS_M:.6f}</radius>
              <length>{length_m:.6f}</length>
            </cylinder>
          </geometry>{friction_xml(4.8, 4.8, "          ")}
        </collision>
        <visual name="roller_visual">
          <pose>0 0 0 1.570796327 0 0</pose>
          <geometry>
            <cylinder>
              <radius>{ROLLER_RADIUS_M:.6f}</radius>
              <length>{length_m:.6f}</length>
            </cylinder>
          </geometry>{material_xml((0.58, 0.61, 0.64, 1.0), "          ")}
        </visual>
        <visual name="route_tip">
          <pose>{ROLLER_RADIUS_M * 0.70:.6f} 0 {ROLLER_RADIUS_M * 0.70:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>0.014 {length_m + 0.010:.6f} 0.010</size>
            </box>
          </geometry>{material_xml((0.03, 0.10, 0.16, 1.0), "          ")}
        </visual>
      </link>
      <joint name="{name}_spin_joint" type="revolute">
        <parent>{route_name}_patch_platform</parent>
        <child>{name}</child>
        <axis>
          <xyz>0 1 0</xyz>
          <dynamics>
            <damping>0.0002</damping>
            <friction>0.0001</friction>
          </dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-controller-system"
              name="gz::sim::systems::JointController">
        <joint_name>{name}_spin_joint</joint_name>
        <initial_velocity>{ROLLER_SPEED_RADPS:.9f}</initial_velocity>
        <use_force_commands>true</use_force_commands>
        <p_gain>0.18</p_gain>
        <i_gain>0.02</i_gain>
        <d_gain>0</d_gain>
        <i_max>8</i_max>
        <i_min>-8</i_min>
        <cmd_max>30</cmd_max>
        <cmd_min>-30</cmd_min>
      </plugin>"""


def circular_patch_gap_fillers_xml(platform_z: float) -> str:
    parts = []
    row_center = (CIRCULAR_PATCH_ROLLER_COUNT - 1) / 2.0
    filler_x = roller_gap_filler_length(CIRCULAR_PATCH_ROLLER_PITCH_M, ROLLER_RADIUS_M)
    filler_z = gap_filler_center_z() - platform_z
    for gap_index in range(CIRCULAR_PATCH_ROLLER_COUNT - 1):
        left_offset = (gap_index - row_center) * CIRCULAR_PATCH_ROLLER_PITCH_M
        right_offset = (gap_index + 1 - row_center) * CIRCULAR_PATCH_ROLLER_PITCH_M
        offset = (left_offset + right_offset) / 2.0
        chord_half = math.sqrt(max(CIRCULAR_PATCH_RADIUS_M * CIRCULAR_PATCH_RADIUS_M - offset * offset, 0.0))
        filler_y = max(0.12, 2.0 * chord_half - 2.0 * CIRCULAR_PATCH_EDGE_MARGIN_M)
        parts.append(
            f"""
        <collision name="patch_gap_filler_{gap_index:02d}_collision">
          <pose>{offset:.6f} 0 {filler_z:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{filler_x:.6f} {filler_y:.6f} {GAP_FILLER_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{friction_xml(0.28, 0.28, "          ")}
        </collision>
        <visual name="patch_gap_filler_{gap_index:02d}_visual">
          <pose>{offset:.6f} 0 {filler_z:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{filler_x:.6f} {filler_y:.6f} {GAP_FILLER_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.23, 0.26, 0.28, 0.70), "          ")}
        </visual>"""
        )
    return "".join(parts)


def circular_patch_platform_xml(
    stage_name: str,
    route_name: str,
    center_x: float,
    center_y: float,
    base_angle: float,
    branch_sign: float,
    color: tuple[float, float, float, float],
) -> str:
    platform_radius = CIRCULAR_PATCH_RADIUS_M + ROLLER_RADIUS_M
    platform_z = ROLLER_TOP_Z_M - 0.078
    ixx, iyy, izz = vertical_cylinder_inertia(2.4, platform_radius, CIRCULAR_PATCH_SUPPORT_THICKNESS_M)
    return f"""
      <link name="{route_name}_patch_platform">
        <pose>{center_x:.6f} {center_y:.6f} {platform_z:.6f} 0 0 {base_angle:.9f}</pose>
{inertial_xml(2.4, (ixx, iyy, izz), "        ")}
        <collision name="platform_collision">
          <geometry>
            <cylinder>
              <radius>{platform_radius:.6f}</radius>
              <length>{CIRCULAR_PATCH_SUPPORT_THICKNESS_M:.6f}</length>
            </cylinder>
          </geometry>{friction_xml(1.1, 1.1, "          ")}
        </collision>
        <visual name="platform_visual">
          <geometry>
            <cylinder>
              <radius>{platform_radius:.6f}</radius>
              <length>{CIRCULAR_PATCH_SUPPORT_THICKNESS_M:.6f}</length>
            </cylinder>
          </geometry>{material_xml((color[0], color[1], color[2], 0.42), "          ")}
        </visual>
        <visual name="direction_arrow">
          <pose>{platform_radius * 0.40:.6f} 0 {CIRCULAR_PATCH_SUPPORT_THICKNESS_M / 2.0 + 0.004:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{platform_radius * 0.72:.6f} 0.030 0.010</size>
            </box>
          </geometry>{material_xml((0.04, 0.10, 0.13, 1.0), "          ")}
        </visual>
{circular_patch_gap_fillers_xml(platform_z)}
      </link>
      <joint name="{route_name}_patch_platform_steer_joint" type="revolute">
        <parent>base_link</parent>
        <child>{route_name}_patch_platform</child>
        <axis>
          <xyz>0 0 1</xyz>
          <limit>
            <lower>{-DIVERT_ANGLE_RAD:.9f}</lower>
            <upper>{DIVERT_ANGLE_RAD:.9f}</upper>
            <effort>160</effort>
            <velocity>2.8</velocity>
          </limit>
          <dynamics>
            <damping>0.8</damping>
            <friction>0.08</friction>
          </dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>{route_name}_patch_platform_steer_joint</joint_name>
        <topic>/robozon/diverters/{stage_name}/cmd_pos</topic>
        <p_gain>28</p_gain>
        <i_gain>0</i_gain>
        <d_gain>1.2</d_gain>
        <cmd_max>160</cmd_max>
        <cmd_min>-160</cmd_min>
      </plugin>"""


def hinge_visuals_xml() -> str:
    parts = []
    for index, x_m, y_m, angle, _, _ in roller_specs():
        axis_x = -math.sin(angle)
        axis_y = math.cos(angle)
        bearing_offset = ROLLER_LENGTH_M / 2.0 + 0.035
        parts.append(
            f"""
        <visual name="hinge_{index:02d}">
          <pose>{x_m:.6f} {y_m:.6f} {HEIGHT_M - 0.010:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <cylinder>
              <radius>0.030</radius>
              <length>0.020</length>
            </cylinder>
          </geometry>{material_xml((0.36, 0.40, 0.45, 1.0), "          ")}
        </visual>
        <visual name="bearing_left_{index:02d}">
          <pose>{x_m - bearing_offset * axis_x:.6f} {y_m - bearing_offset * axis_y:.6f} {ROLLER_CENTER_Z_M:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>0.054 0.034 0.058</size>
            </box>
          </geometry>{material_xml((0.36, 0.40, 0.45, 1.0), "          ")}
        </visual>
        <visual name="bearing_right_{index:02d}">
          <pose>{x_m + bearing_offset * axis_x:.6f} {y_m + bearing_offset * axis_y:.6f} {ROLLER_CENTER_Z_M:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>0.054 0.034 0.058</size>
            </box>
          </geometry>{material_xml((0.36, 0.40, 0.45, 1.0), "          ")}
        </visual>"""
        )
    return "".join(parts)


def side_rails_xml() -> str:
    parts = []
    rail_offset = ROLLER_LENGTH_M / 2.0 + SIDE_RAIL_CLEARANCE_M + SIDE_RAIL_THICKNESS_M / 2.0
    segment_length = ARC_RADIUS_M * ARC_TOTAL_RAD / (RAIL_SEGMENT_COUNT - 1) * 1.18
    rail_z = ROLLER_TOP_Z_M + SIDE_RAIL_HEIGHT_M / 2.0
    for index in range(RAIL_SEGMENT_COUNT):
        fraction = index / (RAIL_SEGMENT_COUNT - 1)
        x_m, y_m, angle = arc_centerline(fraction)
        normal_x = -math.sin(angle)
        normal_y = math.cos(angle)
        for side_name, sign in (("inner", -1.0), ("outer", 1.0)):
            if side_rail_open_for_fraction(fraction, sign):
                continue
            rail_x = x_m + sign * normal_x * rail_offset
            rail_y = y_m + sign * normal_y * rail_offset
            parts.append(
                f"""
        <collision name="{side_name}_side_rail_{index:02d}_collision">
          <pose>{rail_x:.6f} {rail_y:.6f} {rail_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{segment_length:.6f} {SIDE_RAIL_THICKNESS_M:.6f} {SIDE_RAIL_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{friction_xml(1.2, 1.2, "          ")}
        </collision>
        <visual name="{side_name}_side_rail_{index:02d}_visual">
          <pose>{rail_x:.6f} {rail_y:.6f} {rail_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{segment_length:.6f} {SIDE_RAIL_THICKNESS_M:.6f} {SIDE_RAIL_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.18, 0.20, 0.22, 0.72), "          ")}
        </visual>"""
            )
    return "".join(parts)


def divert_chutes_xml() -> str:
    parts = []
    floor_z = (
        ROLLER_TOP_Z_M
        - DIVERT_CHUTE_FLOOR_THICKNESS_M / 2.0
        - math.sin(DIVERT_CHUTE_SLOPE_RAD) * DIVERT_CHUTE_LENGTH_M / 2.0
    )
    wall_z = ROLLER_TOP_Z_M + DIVERT_CHUTE_WALL_HEIGHT_M / 2.0
    chute_start_offset = ROLLER_LENGTH_M / 2.0 + SIDE_RAIL_CLEARANCE_M - DIVERT_CHUTE_ENTRY_OVERLAP_M
    center_offset = chute_start_offset + DIVERT_CHUTE_LENGTH_M / 2.0
    for stage_name, route_name, start_fraction, end_fraction, branch_sign, color in STAGES:
        center_fraction = (start_fraction + end_fraction) / 2.0
        center_x, center_y, angle = arc_centerline(center_fraction)
        normal_x = -math.sin(angle)
        normal_y = math.cos(angle)
        tangent_x = math.cos(angle)
        tangent_y = math.sin(angle)
        yaw = angle + branch_sign * math.pi / 2.0
        chute_x = center_x + branch_sign * normal_x * center_offset
        chute_y = center_y + branch_sign * normal_y * center_offset
        chute_width = DIVERT_CHUTE_WIDTH_M
        wall_side_offset = chute_width / 2.0 + DIVERT_CHUTE_WALL_THICKNESS_M / 2.0
        front_offset = chute_start_offset + DIVERT_CHUTE_LENGTH_M
        front_x = center_x + branch_sign * normal_x * (front_offset + DIVERT_CHUTE_WALL_THICKNESS_M / 2.0)
        front_y = center_y + branch_sign * normal_y * (front_offset + DIVERT_CHUTE_WALL_THICKNESS_M / 2.0)
        parts.append(
            f"""
        <collision name="{route_name}_divert_chute_floor_collision">
          <pose>{chute_x:.6f} {chute_y:.6f} {floor_z:.6f} 0 {DIVERT_CHUTE_SLOPE_RAD:.9f} {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{DIVERT_CHUTE_LENGTH_M:.6f} {chute_width:.6f} {DIVERT_CHUTE_FLOOR_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{friction_xml(0.7, 0.7, "          ")}
        </collision>
        <visual name="{route_name}_divert_chute_floor_visual">
          <pose>{chute_x:.6f} {chute_y:.6f} {floor_z:.6f} 0 {DIVERT_CHUTE_SLOPE_RAD:.9f} {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{DIVERT_CHUTE_LENGTH_M:.6f} {chute_width:.6f} {DIVERT_CHUTE_FLOOR_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{material_xml(color, "          ")}
        </visual>"""
        )
        for wall_name, wall_sign in (("entry", -1.0), ("exit", 1.0)):
            wall_x = chute_x + wall_sign * tangent_x * wall_side_offset
            wall_y = chute_y + wall_sign * tangent_y * wall_side_offset
            parts.append(
                f"""
        <collision name="{route_name}_divert_chute_{wall_name}_wall_collision">
          <pose>{wall_x:.6f} {wall_y:.6f} {wall_z:.6f} 0 0 {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{DIVERT_CHUTE_LENGTH_M:.6f} {DIVERT_CHUTE_WALL_THICKNESS_M:.6f} {DIVERT_CHUTE_WALL_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{friction_xml(1.2, 1.2, "          ")}
        </collision>
        <visual name="{route_name}_divert_chute_{wall_name}_wall_visual">
          <pose>{wall_x:.6f} {wall_y:.6f} {wall_z:.6f} 0 0 {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{DIVERT_CHUTE_LENGTH_M:.6f} {DIVERT_CHUTE_WALL_THICKNESS_M:.6f} {DIVERT_CHUTE_WALL_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.13, 0.15, 0.17, 0.72), "          ")}
        </visual>"""
            )
        parts.append(
            f"""
        <collision name="{route_name}_divert_chute_front_guard_collision">
          <pose>{front_x:.6f} {front_y:.6f} {wall_z:.6f} 0 0 {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{DIVERT_CHUTE_WALL_THICKNESS_M:.6f} {chute_width:.6f} {DIVERT_CHUTE_WALL_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{friction_xml(1.2, 1.2, "          ")}
        </collision>
        <visual name="{route_name}_divert_chute_front_guard_visual">
          <pose>{front_x:.6f} {front_y:.6f} {wall_z:.6f} 0 0 {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{DIVERT_CHUTE_WALL_THICKNESS_M:.6f} {chute_width:.6f} {DIVERT_CHUTE_WALL_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.13, 0.15, 0.17, 0.72), "          ")}
        </visual>"""
        )
    return "".join(parts)


def chute_roller_specs() -> list[tuple[str, float, float, float, float]]:
    specs = []
    for _, route_name, start_fraction, end_fraction, branch_sign, _ in STAGES:
        center_fraction = (start_fraction + end_fraction) / 2.0
        center_x, center_y, angle = arc_centerline(center_fraction)
        normal_x = -math.sin(angle)
        normal_y = math.cos(angle)
        chute_width = DIVERT_CHUTE_WIDTH_M
        yaw = angle + branch_sign * math.pi / 2.0
        for roller_index in range(CHUTE_ROLLER_COUNT):
            offset = CHUTE_ROLLER_START_OFFSET_M + roller_index * CHUTE_ROLLER_PITCH_M
            x_m = center_x + branch_sign * normal_x * offset
            y_m = center_y + branch_sign * normal_y * offset
            specs.append((f"{route_name}_chute_roller_{roller_index:02d}", x_m, y_m, yaw, chute_width))
    return specs


def chute_gap_filler_specs() -> list[tuple[str, float, float, float, float, float]]:
    specs = []
    filler_length = roller_gap_filler_length(CHUTE_ROLLER_PITCH_M, CHUTE_ROLLER_RADIUS_M)
    for _, route_name, start_fraction, end_fraction, branch_sign, _ in STAGES:
        center_fraction = (start_fraction + end_fraction) / 2.0
        center_x, center_y, angle = arc_centerline(center_fraction)
        normal_x = -math.sin(angle)
        normal_y = math.cos(angle)
        yaw = angle + branch_sign * math.pi / 2.0
        for gap_index in range(CHUTE_ROLLER_COUNT - 1):
            offset = CHUTE_ROLLER_START_OFFSET_M + (gap_index + 0.5) * CHUTE_ROLLER_PITCH_M
            x_m = center_x + branch_sign * normal_x * offset
            y_m = center_y + branch_sign * normal_y * offset
            specs.append(
                (
                    f"{route_name}_chute_gap_{gap_index:02d}",
                    x_m,
                    y_m,
                    yaw,
                    filler_length,
                    DIVERT_CHUTE_WIDTH_M,
                )
            )
    return specs


def transfer_plate_specs() -> list[tuple[str, float, float, float, float, float, float, float, str]]:
    specs = []
    plate_width = ROLLER_LENGTH_M + 2.0 * SIDE_RAIL_CLEARANCE_M
    for _, route_name, start_fraction, end_fraction, _, _ in STAGES:
        gap_specs = (
            (
                f"{route_name}_entry_transfer",
                start_fraction - DIVERT_CLEARANCE_FRACTION - TRANSFER_PLATE_OVERLAP_FRACTION,
                start_fraction + TRANSFER_PLATE_OVERLAP_FRACTION,
            ),
            (
                f"{route_name}_exit_transfer",
                end_fraction - TRANSFER_PLATE_OVERLAP_FRACTION,
                end_fraction + DIVERT_CLEARANCE_FRACTION + TRANSFER_PLATE_OVERLAP_FRACTION,
            ),
        )
        for plate_name, gap_start, gap_end in gap_specs:
            gap_start = max(0.0, gap_start)
            gap_end = min(1.0, gap_end)
            if gap_end <= gap_start:
                continue
            center_fraction = (gap_start + gap_end) / 2.0
            center_x, center_y, center_angle = arc_centerline(center_fraction)
            plate_length = ARC_RADIUS_M * ARC_TOTAL_RAD * (gap_end - gap_start)
            specs.append(
                (plate_name, gap_start, gap_end, center_x, center_y, center_angle, plate_length, plate_width, route_name)
            )
    return specs


def gap_filler_center_z() -> float:
    return ROLLER_TOP_Z_M - GAP_FILLER_TOP_DROP_M - GAP_FILLER_THICKNESS_M / 2.0


def roller_gap_filler_length(center_distance_m: float, radius_m: float) -> float:
    vertical_offset_m = max(0.0, radius_m - GAP_FILLER_TOP_DROP_M)
    roller_half_span_m = math.sqrt(max(radius_m * radius_m - vertical_offset_m * vertical_offset_m, 0.0))
    available_m = center_distance_m - 2.0 * roller_half_span_m - 0.004
    return max(0.004, min(MAX_UNSUPPORTED_GAP_M * 0.8, available_m))


def lane_deck_specs() -> list[tuple[str, float, float, float, float, float, float]]:
    specs = []
    deck_width = ROLLER_LENGTH_M + 2.0 * SIDE_RAIL_CLEARANCE_M
    rollers = roller_specs()
    for left, right in zip(rollers, rollers[1:]):
        left_index, left_x, left_y, left_angle, _, _ = left
        right_index, right_x, right_y, right_angle, _, _ = right
        if right_index - left_index != 1:
            continue
        center_x = (left_x + right_x) / 2.0
        center_y = (left_y + right_y) / 2.0
        center_angle = (left_angle + right_angle) / 2.0
        center_distance_m = math.hypot(right_x - left_x, right_y - left_y)
        filler_length_m = roller_gap_filler_length(center_distance_m, ROLLER_RADIUS_M)
        center_fraction = ((left_index + right_index) / 2.0) / (ROLLER_COUNT - 1)
        specs.append(
            (
                f"lane_deck_gap_{left_index:02d}_{right_index:02d}",
                center_x,
                center_y,
                center_angle,
                filler_length_m,
                deck_width,
                center_fraction,
            )
        )
    return specs


def lane_deck_xml() -> str:
    parts = []
    deck_z = gap_filler_center_z()
    for name, center_x, center_y, center_angle, filler_length_m, deck_width, _ in lane_deck_specs():
        parts.append(
            f"""
        <collision name="{name}_collision">
          <pose>{center_x:.6f} {center_y:.6f} {deck_z:.6f} 0 0 {center_angle:.9f}</pose>
          <geometry>
            <box>
              <size>{filler_length_m:.6f} {deck_width:.6f} {GAP_FILLER_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{friction_xml(0.28, 0.28, "          ")}
        </collision>
        <visual name="{name}_visual">
          <pose>{center_x:.6f} {center_y:.6f} {deck_z:.6f} 0 0 {center_angle:.9f}</pose>
          <geometry>
            <box>
              <size>{filler_length_m:.6f} {deck_width:.6f} {GAP_FILLER_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.30, 0.33, 0.35, 0.62), "          ")}
        </visual>"""
        )
    return "".join(parts)


def chute_roller_xml(name: str, x_m: float, y_m: float, yaw: float, length_m: float) -> str:
    ixx, iyy, izz = cylinder_inertia(0.22, CHUTE_ROLLER_RADIUS_M, length_m)
    center_z = ROLLER_TOP_Z_M - CHUTE_ROLLER_RADIUS_M
    return f"""
      <link name="{name}">
        <pose>{x_m:.6f} {y_m:.6f} {center_z:.6f} 0 0 {yaw:.9f}</pose>
{inertial_xml(0.22, (ixx, iyy, izz), "        ")}
        <collision name="roller_collision">
          <pose>0 0 0 1.570796327 0 0</pose>
          <geometry>
            <cylinder>
              <radius>{CHUTE_ROLLER_RADIUS_M:.6f}</radius>
              <length>{length_m:.6f}</length>
            </cylinder>
          </geometry>{friction_xml(2.2, 2.2, "          ")}
        </collision>
        <visual name="roller_visual">
          <pose>0 0 0 1.570796327 0 0</pose>
          <geometry>
            <cylinder>
              <radius>{CHUTE_ROLLER_RADIUS_M:.6f}</radius>
              <length>{length_m:.6f}</length>
            </cylinder>
          </geometry>{material_xml((0.48, 0.52, 0.56, 1.0), "          ")}
        </visual>
      </link>
      <joint name="{name}_spin_joint" type="revolute">
        <parent>base_link</parent>
        <child>{name}</child>
        <axis>
          <xyz>0 1 0</xyz>
          <dynamics>
            <damping>0.0002</damping>
            <friction>0.0001</friction>
          </dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-controller-system"
              name="gz::sim::systems::JointController">
        <joint_name>{name}_spin_joint</joint_name>
        <initial_velocity>{CHUTE_ROLLER_SPEED_RADPS:.9f}</initial_velocity>
        <use_force_commands>true</use_force_commands>
        <p_gain>0.18</p_gain>
        <i_gain>0.02</i_gain>
        <d_gain>0</d_gain>
        <i_max>8</i_max>
        <i_min>-8</i_min>
        <cmd_max>30</cmd_max>
        <cmd_min>-30</cmd_min>
      </plugin>"""


def chute_gap_fillers_xml() -> str:
    parts = []
    filler_z = gap_filler_center_z()
    for name, x_m, y_m, yaw, filler_length, filler_width in chute_gap_filler_specs():
        parts.append(
            f"""
        <collision name="{name}_collision">
          <pose>{x_m:.6f} {y_m:.6f} {filler_z:.6f} 0 0 {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{filler_length:.6f} {filler_width:.6f} {GAP_FILLER_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{friction_xml(0.28, 0.28, "          ")}
        </collision>
        <visual name="{name}_visual">
          <pose>{x_m:.6f} {y_m:.6f} {filler_z:.6f} 0 0 {yaw:.9f}</pose>
          <geometry>
            <box>
              <size>{filler_length:.6f} {filler_width:.6f} {GAP_FILLER_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.30, 0.33, 0.35, 0.62), "          ")}
        </visual>"""
        )
    return "".join(parts)


def transfer_plates_xml() -> str:
    parts = []
    plate_z = ROLLER_TOP_Z_M - 0.018
    plate_thickness = 0.018
    colors_by_route = {route_name: color for _, route_name, _, _, _, color in STAGES}
    for (
        plate_name,
        _gap_start,
        _gap_end,
        center_x,
        center_y,
        center_angle,
        plate_length,
        plate_width,
        route_name,
    ) in transfer_plate_specs():
        color = colors_by_route[route_name]
        parts.append(
            f"""
        <collision name="{plate_name}_collision">
          <pose>{center_x:.6f} {center_y:.6f} {plate_z:.6f} 0 0 {center_angle:.9f}</pose>
          <geometry>
            <box>
              <size>{plate_length:.6f} {plate_width:.6f} {plate_thickness:.6f}</size>
            </box>
          </geometry>{friction_xml(1.0, 1.0, "          ")}
        </collision>
        <visual name="{plate_name}_visual">
          <pose>{center_x:.6f} {center_y:.6f} {plate_z:.6f} 0 0 {center_angle:.9f}</pose>
          <geometry>
            <box>
              <size>{plate_length:.6f} {plate_width:.6f} {plate_thickness:.6f}</size>
            </box>
          </geometry>{material_xml((color[0], color[1], color[2], 0.34), "          ")}
        </visual>"""
        )
    return "".join(parts)


def circular_patch_supports_xml() -> str:
    return ""


def end_guards_xml() -> str:
    parts = []
    guard_width = ROLLER_LENGTH_M + 2.0 * (SIDE_RAIL_CLEARANCE_M + SIDE_RAIL_THICKNESS_M + SIDE_RAIL_THICKNESS_M)
    guard_z = ROLLER_TOP_Z_M + END_GUARD_HEIGHT_M / 2.0
    x_m, y_m, angle = arc_centerline(0.0)
    tangent_x = math.cos(angle)
    tangent_y = math.sin(angle)
    guard_offset = END_GUARD_CLEARANCE_M + END_GUARD_THICKNESS_M / 2.0
    guard_x = x_m - tangent_x * guard_offset
    guard_y = y_m - tangent_y * guard_offset
    parts.append(
        f"""
        <collision name="entry_end_guard_collision">
          <pose>{guard_x:.6f} {guard_y:.6f} {guard_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{END_GUARD_THICKNESS_M:.6f} {guard_width:.6f} {END_GUARD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{friction_xml(1.2, 1.2, "          ")}
        </collision>
        <visual name="entry_end_guard_visual">
          <pose>{guard_x:.6f} {guard_y:.6f} {guard_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{END_GUARD_THICKNESS_M:.6f} {guard_width:.6f} {END_GUARD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.13, 0.15, 0.17, 0.72), "          ")}
        </visual>"""
    )
    return "".join(parts)


def exit_tray_xml() -> str:
    parts = []
    lane_width = ROLLER_LENGTH_M + 2.0 * SIDE_RAIL_CLEARANCE_M
    guard_width = lane_width + 2.0 * SIDE_RAIL_THICKNESS_M
    x_m, y_m, angle = arc_centerline(1.0)
    tangent_x = math.cos(angle)
    tangent_y = math.sin(angle)
    normal_x = -math.sin(angle)
    normal_y = math.cos(angle)
    tray_center_offset = EXIT_TRAY_FLOOR_CLEARANCE_M + EXIT_TRAY_LENGTH_M / 2.0
    tray_x = x_m + tangent_x * tray_center_offset
    tray_y = y_m + tangent_y * tray_center_offset
    floor_z = ROLLER_TOP_Z_M - EXIT_TRAY_FLOOR_THICKNESS_M / 2.0
    wall_z = ROLLER_TOP_Z_M + END_GUARD_HEIGHT_M / 2.0
    parts.append(
        f"""
        <collision name="exit_tray_floor_collision">
          <pose>{tray_x:.6f} {tray_y:.6f} {floor_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{EXIT_TRAY_LENGTH_M:.6f} {lane_width:.6f} {EXIT_TRAY_FLOOR_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{friction_xml(2.6, 2.6, "          ")}
        </collision>
        <visual name="exit_tray_floor_visual">
          <pose>{tray_x:.6f} {tray_y:.6f} {floor_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{EXIT_TRAY_LENGTH_M:.6f} {lane_width:.6f} {EXIT_TRAY_FLOOR_THICKNESS_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.22, 0.24, 0.25, 0.82), "          ")}
        </visual>"""
    )
    wall_length = EXIT_TRAY_LENGTH_M + EXIT_TRAY_SIDE_OVERLAP_M
    wall_center_offset = EXIT_TRAY_FLOOR_CLEARANCE_M + EXIT_TRAY_LENGTH_M / 2.0 - EXIT_TRAY_SIDE_OVERLAP_M / 2.0
    wall_center_x = x_m + tangent_x * wall_center_offset
    wall_center_y = y_m + tangent_y * wall_center_offset
    wall_offset = lane_width / 2.0 + SIDE_RAIL_THICKNESS_M / 2.0
    for side_name, sign in (("left", -1.0), ("right", 1.0)):
        wall_x = wall_center_x + sign * normal_x * wall_offset
        wall_y = wall_center_y + sign * normal_y * wall_offset
        parts.append(
            f"""
        <collision name="exit_tray_{side_name}_wall_collision">
          <pose>{wall_x:.6f} {wall_y:.6f} {wall_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{wall_length:.6f} {SIDE_RAIL_THICKNESS_M:.6f} {END_GUARD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{friction_xml(1.2, 1.2, "          ")}
        </collision>
        <visual name="exit_tray_{side_name}_wall_visual">
          <pose>{wall_x:.6f} {wall_y:.6f} {wall_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{wall_length:.6f} {SIDE_RAIL_THICKNESS_M:.6f} {END_GUARD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.13, 0.15, 0.17, 0.72), "          ")}
        </visual>"""
        )
    front_offset = EXIT_TRAY_FLOOR_CLEARANCE_M + EXIT_TRAY_LENGTH_M + END_GUARD_THICKNESS_M / 2.0
    front_x = x_m + tangent_x * front_offset
    front_y = y_m + tangent_y * front_offset
    parts.append(
        f"""
        <collision name="exit_tray_front_guard_collision">
          <pose>{front_x:.6f} {front_y:.6f} {wall_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{END_GUARD_THICKNESS_M:.6f} {guard_width:.6f} {END_GUARD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{friction_xml(1.2, 1.2, "          ")}
        </collision>
        <visual name="exit_tray_front_guard_visual">
          <pose>{front_x:.6f} {front_y:.6f} {wall_z:.6f} 0 0 {angle:.9f}</pose>
          <geometry>
            <box>
              <size>{END_GUARD_THICKNESS_M:.6f} {guard_width:.6f} {END_GUARD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>{material_xml((0.13, 0.15, 0.17, 0.72), "          ")}
        </visual>"""
    )
    return "".join(parts)


def base_link_xml() -> str:
    base_inertia = box_inertia(60.0, (LENGTH_M + 0.24, 1.08, 0.08))
    stage_visuals = []
    for name, route_name, start_fraction, end_fraction, _, color in STAGES:
        center_fraction = (start_fraction + end_fraction) / 2.0
        center_x, center_y, center_angle = arc_centerline(center_fraction)
        stage_length = ARC_RADIUS_M * ARC_TOTAL_RAD * (end_fraction - start_fraction)
        stage_visuals.append(
            f"""
        <visual name="{name}_zone">
          <pose>{center_x:.6f} {center_y:.6f} {ROLLER_TOP_Z_M + 0.004:.6f} 0 0 {center_angle:.9f}</pose>
          <geometry>
            <box>
              <size>{stage_length:.6f} 0.96 0.006</size>
            </box>
          </geometry>{material_xml(color, "          ")}
        </visual>"""
        )
    return f"""
      <link name="base_link">
        <pose>0 0 0 0 0 0</pose>
{inertial_xml(60.0, base_inertia, "        ")}
        <collision name="frame_collision">
          <pose>0 0 {HEIGHT_M - 0.095:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{LENGTH_M + 0.24:.6f} 1.08 0.08</size>
            </box>
          </geometry>
        </collision>
        <visual name="frame_visual">
          <pose>0 0 {HEIGHT_M - 0.095:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{LENGTH_M + 0.24:.6f} 1.08 0.08</size>
            </box>
          </geometry>{material_xml((0.18, 0.20, 0.22, 1.0), "          ")}
        </visual>
{''.join(stage_visuals)}
{hinge_visuals_xml()}
{side_rails_xml()}
{lane_deck_xml()}
{transfer_plates_xml()}
{circular_patch_supports_xml()}
{chute_gap_fillers_xml()}
{divert_chutes_xml()}
{end_guards_xml()}
{exit_tray_xml()}
      </link>
      <joint name="world_fixed" type="fixed">
        <parent>world</parent>
        <child>base_link</child>
      </joint>"""


def box_model_xml(
    name: str,
    pose: tuple[float, float, float, float, float, float],
    size: tuple[float, float, float],
    mass_kg: float,
    color: tuple[float, float, float, float],
) -> str:
    inertia = box_inertia(mass_kg, size)
    sx, sy, sz = size
    px, py, pz, rr, pp, yy = pose
    return f"""
    <model name="{name}">
      <pose>{px:.6f} {py:.6f} {pz:.6f} {rr:.6f} {pp:.6f} {yy:.6f}</pose>
      <link name="body">
{inertial_xml(mass_kg, inertia, "        ")}
        <velocity_decay>
          <linear>0.015</linear>
          <angular>0.040</angular>
        </velocity_decay>
        <collision name="collision">
          <geometry>
            <box>
              <size>{sx:.6f} {sy:.6f} {sz:.6f}</size>
            </box>
          </geometry>{friction_xml(1.6, 1.6, "          ")}
        </collision>
        <visual name="visual">
          <geometry>
            <box>
              <size>{sx:.6f} {sy:.6f} {sz:.6f}</size>
            </box>
          </geometry>{material_xml(color, "          ")}
        </visual>
      </link>
    </model>"""


def cylinder_item_xml(
    name: str,
    pose: tuple[float, float, float, float, float, float],
    radius_m: float,
    length_m: float,
    mass_kg: float,
    color: tuple[float, float, float, float],
) -> str:
    inertia = cylinder_inertia(mass_kg, radius_m, length_m)
    px, py, pz, rr, pp, yy = pose
    return f"""
    <model name="{name}">
      <pose>{px:.6f} {py:.6f} {pz:.6f} {rr:.6f} {pp:.6f} {yy:.6f}</pose>
      <link name="body">
{inertial_xml(mass_kg, inertia, "        ")}
        <velocity_decay>
          <linear>0.015</linear>
          <angular>0.040</angular>
        </velocity_decay>
        <collision name="collision">
          <geometry>
            <cylinder>
              <radius>{radius_m:.6f}</radius>
              <length>{length_m:.6f}</length>
            </cylinder>
          </geometry>{friction_xml(2.4, 2.4, "          ")}
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder>
              <radius>{radius_m:.6f}</radius>
              <length>{length_m:.6f}</length>
            </cylinder>
          </geometry>{material_xml(color, "          ")}
        </visual>
      </link>
    </model>"""


def item_pose_on_arc(
    fraction: float,
    item_height_m: float,
    clearance_m: float,
    yaw_offset_rad: float = 0.0,
) -> tuple[float, float, float, float, float, float]:
    x_m, y_m, angle = arc_centerline(fraction)
    return (x_m, y_m, ROLLER_TOP_Z_M + item_height_m / 2.0 + clearance_m, 0.0, 0.0, angle + yaw_offset_rad)


def items_xml() -> str:
    clearance = 0.004
    return "".join(
        [
            box_model_xml(
                "queue_wrong_dimensions_00",
                item_pose_on_arc(ITEM_START_FRACTIONS["queue_wrong_dimensions_00"], 0.180, clearance, -0.01),
                (0.260, 0.180, 0.180),
                0.48,
                (0.95, 0.58, 0.20, 1.0),
            ),
            box_model_xml(
                "test_wrong_dimensions_box",
                item_pose_on_arc(ITEM_START_FRACTIONS["test_wrong_dimensions_box"], 0.200, clearance, 0.02),
                (0.301, 0.200, 0.200),
                0.55,
                (0.92, 0.48, 0.18, 1.0),
            ),
            cylinder_item_xml(
                "queue_round_bottle_c_00",
                item_pose_on_arc(ITEM_START_FRACTIONS["queue_round_bottle_c_00"], 0.260, clearance),
                0.042,
                0.260,
                0.20,
                (0.32, 0.70, 0.58, 1.0),
            ),
            box_model_xml(
                "queue_sortable_box_d_00",
                item_pose_on_arc(ITEM_START_FRACTIONS["queue_sortable_box_d_00"], 0.070, clearance, 0.01),
                (0.220, 0.150, 0.070),
                0.34,
                (0.18, 0.46, 0.86, 1.0),
            ),
            cylinder_item_xml(
                "test_round_bottle",
                item_pose_on_arc(ITEM_START_FRACTIONS["test_round_bottle"], 0.305, clearance),
                0.046,
                0.305,
                0.24,
                (0.40, 0.73, 0.52, 1.0),
            ),
            box_model_xml(
                "queue_sortable_box_d_01",
                item_pose_on_arc(ITEM_START_FRACTIONS["queue_sortable_box_d_01"], 0.075, clearance, -0.015),
                (0.210, 0.160, 0.075),
                0.35,
                (0.24, 0.54, 0.92, 1.0),
            ),
            box_model_xml(
                "queue_sortable_box_b_00",
                item_pose_on_arc(ITEM_START_FRACTIONS["queue_sortable_box_b_00"], 0.068, clearance, 0.01),
                (0.190, 0.140, 0.068),
                0.33,
                (0.20, 0.50, 0.88, 1.0),
            ),
            box_model_xml(
                "test_sortable_box",
                item_pose_on_arc(ITEM_START_FRACTIONS["test_sortable_box"], 0.062, clearance, -0.02),
                (0.201, 0.152, 0.062),
                0.36,
                (0.16, 0.43, 0.82, 1.0),
            ),
        ]
    )


def world_xml() -> str:
    rollers = "\n".join(
        roller_xml(index, x_m, y_m, angle, target_steer_rad, stage_name)
        for index, x_m, y_m, angle, target_steer_rad, stage_name in roller_specs()
    )
    circular_patch_rollers = "\n".join(
        circular_patch_roller_xml(name, stage_name, x_m, y_m, base_angle, length_m, route_name)
        for name, stage_name, x_m, y_m, base_angle, length_m, route_name in circular_patch_specs()
    )
    circular_patch_platforms = "\n".join(
        circular_patch_platform_xml(stage_name, route_name, center_x, center_y, base_angle, branch_sign, color)
        for stage_name, route_name, center_x, center_y, base_angle, branch_sign, color in circular_patch_platform_specs()
    )
    chute_rollers = "\n".join(
        chute_roller_xml(name, x_m, y_m, yaw, length_m)
        for name, x_m, y_m, yaw, length_m in chute_roller_specs()
    )
    return f"""<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="roller_conveyor_physics">
    <gravity>0 0 -9.81</gravity>
    <physics name="physics_1ms" type="ignored">
      <max_step_size>{PHYSICS_STEP_S:.3f}</max_step_size>
      <real_time_update_rate>{1.0 / PHYSICS_STEP_S:.0f}</real_time_update_rate>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <scene>
      <ambient>0.7 0.7 0.7</ambient>
      <background>0.78 0.82 0.86</background>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 8 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.45 0.25 -0.86</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>20 20</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>20 20</size>
            </plane>
          </geometry>{material_xml((0.78, 0.78, 0.74, 1.0), "          ")}
        </visual>
      </link>
    </model>

    <model name="roller_conveyor_physics">
      <static>false</static>
{base_link_xml()}
{rollers}
{circular_patch_platforms}
{circular_patch_rollers}
{chute_rollers}
      <plugin filename="gz-sim-joint-state-publisher-system"
              name="gz::sim::systems::JointStatePublisher"/>
    </model>
{items_xml()}
  </world>
</sdf>
"""


def write_world(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(world_xml(), encoding="utf-8", newline="\n")


def main() -> None:
    parser = ArgumentParser(description="Generate the Gazebo physics roller conveyor SDF world.")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    write_world(args.output)


if __name__ == "__main__":
    main()
