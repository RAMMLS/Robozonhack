from pathlib import Path
import math
import xml.etree.ElementTree as ET

from robozon_conveyor_sim.physics_world import (
    ARC_RADIUS_M,
    ARC_TOTAL_RAD,
    CHUTE_ROLLER_RADIUS_M,
    CHUTE_ROLLER_PITCH_M,
    CIRCULAR_PATCH_ROLLER_COUNT,
    CIRCULAR_PATCH_ROLLER_PITCH_M,
    CIRCULAR_PATCH_RADIUS_M,
    DIVERT_ANGLE_RAD,
    DIVERT_CHUTE_ENTRY_OVERLAP_M,
    DIVERT_CHUTE_LENGTH_M,
    DIVERT_CHUTE_WALL_THICKNESS_M,
    DIVERT_CHUTE_WIDTH_M,
    ITEM_START_FRACTIONS,
    MAX_UNSUPPORTED_GAP_M,
    MIN_CARGO_FOOTPRINT_M,
    PHYSICS_STEP_S,
    RAIL_SEGMENT_COUNT,
    ROLLER_COUNT,
    ROLLER_LENGTH_M,
    ROLLER_RADIUS_M,
    SIDE_RAIL_CLEARANCE_M,
    STAGES,
    arc_centerline,
    chute_gap_filler_specs,
    chute_roller_specs,
    circular_patch_specs,
    lane_deck_specs,
    roller_specs,
    transfer_plate_specs,
    world_xml,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORLD = PACKAGE_ROOT / "worlds" / "roller_conveyor_physics.sdf"


def _root() -> ET.Element:
    return ET.fromstring(world_xml())


def test_conveyor_centerline_is_straight_for_observable_prototype():
    points = [arc_centerline(fraction / 10.0) for fraction in range(11)]

    assert all(abs(y_m) <= 1e-9 for _, y_m, _ in points)
    assert all(abs(yaw_rad) <= 1e-9 for *_, yaw_rad in points)
    assert points[0][0] < points[-1][0]


def test_all_items_spawn_before_first_diverter_zone():
    first_stage_start = min(start_fraction for _, _, start_fraction, *_ in STAGES)

    assert max(ITEM_START_FRACTIONS.values()) <= first_stage_start - 0.015


def test_gazebo_world_uses_physics_not_kinematic_markers():
    root = _root()
    plugin_names = {plugin.attrib.get("name") for plugin in root.findall(".//plugin")}
    physics = root.find(".//world[@name='roller_conveyor_physics']/physics")

    assert "gz::sim::systems::Physics" in plugin_names
    assert "gz::sim::systems::SceneBroadcaster" in plugin_names
    assert not root.findall(".//model[@name='roller_conveyor_node']")
    assert root.findtext(".//world[@name='roller_conveyor_physics']/gravity") == "0 0 -9.81"
    assert physics is not None
    assert physics.attrib["type"] == "ignored"
    assert float(physics.findtext("./max_step_size")) == PHYSICS_STEP_S


def test_world_file_is_generated_and_contains_rigid_bodies():
    assert WORLD.exists()
    root = ET.parse(WORLD).getroot()

    dynamic_items = [
        root.find(".//model[@name='test_wrong_dimensions_box']"),
        root.find(".//model[@name='test_round_bottle']"),
        root.find(".//model[@name='test_sortable_box']"),
    ]
    assert all(model is not None for model in dynamic_items)
    queue_items = [
        model
        for model in root.findall(".//model")
        if model.attrib.get("name", "").startswith(("test_", "queue_"))
    ]
    assert len(queue_items) >= 8
    for model in dynamic_items:
        assert model.find(".//inertial/mass") is not None
        assert model.find(".//collision//surface/friction/ode/mu") is not None


def test_items_are_dynamic_rigid_bodies_and_not_scripted_pose_motion():
    root = _root()
    item_models = [
        model
        for model in root.findall(".//model")
        if model.attrib.get("name", "").startswith(("test_", "queue_"))
    ]
    assert len(item_models) >= 8

    for model in item_models:
        model_name = model.attrib["name"]
        assert model.find("./static") is None, model_name
        assert model.findall("./plugin") == [], model_name
        link = model.find("./link[@name='body']")
        assert link is not None, model_name
        mass = float(link.findtext("./inertial/mass"))
        assert mass > 0.0, model_name
        assert link.find("./inertial/inertia") is not None, model_name
        collision = link.find("./collision")
        assert collision is not None, model_name
        assert collision.find("./surface/friction/ode/mu") is not None, model_name
        assert collision.find("./surface/contact/ode/kp") is not None, model_name
        assert link.find("./velocity_decay/linear") is not None, model_name


def test_items_start_with_clear_physical_spacing():
    root = _root()
    item_models = [
        model
        for model in root.findall(".//model")
        if model.attrib.get("name", "").startswith(("test_", "queue_"))
    ]
    footprints = [(model.attrib["name"], _item_footprint_corners(model)) for model in item_models]

    for left_index, (left_name, left_corners) in enumerate(footprints):
        for right_name, right_corners in footprints[left_index + 1 :]:
            separation = _rectangle_separation(left_corners, right_corners)
            assert separation >= 0.001, (left_name, right_name, separation)


def test_every_physics_roller_has_collision_joint_and_motor():
    root = _root()
    conveyor = root.find(".//model[@name='roller_conveyor_physics']")
    assert conveyor is not None

    roller_links = [
        link
        for link in conveyor.findall("./link")
        if link.attrib["name"].startswith("roller_") and not link.attrib["name"].endswith("_steer")
    ]
    spin_joints = [
        joint
        for joint in conveyor.findall("./joint")
        if joint.attrib["name"].startswith("roller_") and joint.attrib["name"].endswith("_spin_joint")
    ]
    joint_controllers = [
        plugin
        for plugin in conveyor.findall("./plugin")
        if plugin.attrib.get("name") == "gz::sim::systems::JointController"
    ]

    actual_roller_count = len(roller_specs())

    assert len(roller_links) == actual_roller_count
    assert len(spin_joints) == actual_roller_count
    assert len(joint_controllers) == actual_roller_count + len(circular_patch_specs()) + len(chute_roller_specs())
    assert all(joint.find("./axis/xyz") is not None for joint in spin_joints)
    assert all(link.find("./collision") is not None for link in roller_links)


def test_divert_zones_have_steer_joints_and_position_controllers():
    root = _root()
    conveyor = root.find(".//model[@name='roller_conveyor_physics']")
    assert conveyor is not None

    steer_joints = [joint for joint in conveyor.findall("./joint") if joint.attrib["name"].endswith("_steer_joint")]
    position_controllers = [
        plugin
        for plugin in conveyor.findall("./plugin")
        if plugin.attrib.get("name") == "gz::sim::systems::JointPositionController"
    ]
    controlled_topics = {plugin.findtext("./topic") for plugin in position_controllers}

    expected_platform_joints = {f"{route_name}_patch_platform_steer_joint" for _, route_name, *_ in STAGES}
    actual_platform_joints = {joint.attrib["name"] for joint in steer_joints}

    assert actual_platform_joints == expected_platform_joints
    assert len(position_controllers) == len(STAGES)
    for stage_name, route_name, *_ in STAGES:
        assert f"/robozon/diverters/{stage_name}/cmd_pos" in controlled_topics
        assert any(
            plugin.findtext("./joint_name") == f"{route_name}_patch_platform_steer_joint"
            for plugin in position_controllers
        )
    for joint in steer_joints:
        lower = float(joint.findtext("./axis/limit/lower"))
        upper = float(joint.findtext("./axis/limit/upper"))
        assert math.isclose(lower, -DIVERT_ANGLE_RAD)
        assert math.isclose(upper, DIVERT_ANGLE_RAD)


def test_divert_chutes_have_motorized_capture_rollers():
    root = _root()
    conveyor = root.find(".//model[@name='roller_conveyor_physics']")
    assert conveyor is not None

    chute_roller_names = {name for name, *_ in chute_roller_specs()}
    link_names = {link.attrib["name"] for link in conveyor.findall("./link")}
    spin_joint_names = {joint.attrib["name"] for joint in conveyor.findall("./joint")}
    controller_joint_names = {
        plugin.findtext("./joint_name")
        for plugin in conveyor.findall("./plugin")
        if plugin.attrib.get("name") == "gz::sim::systems::JointController"
    }

    assert chute_roller_names <= link_names
    for name in chute_roller_names:
        assert f"{name}_spin_joint" in spin_joint_names
        assert f"{name}_spin_joint" in controller_joint_names


def test_divert_zones_are_circular_roller_patches_with_support_plates():
    root = _root()
    conveyor = root.find(".//model[@name='roller_conveyor_physics']")
    assert conveyor is not None

    link_names = {link.attrib["name"] for link in conveyor.findall("./link")}
    patch_specs = circular_patch_specs()

    assert len(patch_specs) == len(STAGES) * CIRCULAR_PATCH_ROLLER_COUNT
    for name, *_ in patch_specs:
        assert name in link_names
    for _, route_name, *_ in STAGES:
        platform = conveyor.find(f"./link[@name='{route_name}_patch_platform']")
        assert platform is not None
        assert platform.find("./collision[@name='platform_collision']") is not None
        assert len([collision for collision in platform.findall("./collision") if "patch_gap_filler" in collision.attrib["name"]]) == (
            CIRCULAR_PATCH_ROLLER_COUNT - 1
        )
        lengths = [length for name, *_, length, route in patch_specs if route == route_name]
        assert min(lengths) < max(lengths)


def test_arc_roller_collision_capsules_do_not_overlap():
    min_clearance_m = 0.004
    rollers = []
    half_length = ROLLER_LENGTH_M / 2.0
    for index, x_m, y_m, base_yaw_rad, target_steer_rad, _ in roller_specs():
        yaw_rad = base_yaw_rad + target_steer_rad
        axis = (-math.sin(yaw_rad), math.cos(yaw_rad))
        start = (x_m - axis[0] * half_length, y_m - axis[1] * half_length)
        end = (x_m + axis[0] * half_length, y_m + axis[1] * half_length)
        rollers.append((index, start, end))

    required = 2.0 * ROLLER_RADIUS_M + min_clearance_m
    for left_offset, (left_index, left_start, left_end) in enumerate(rollers):
        for right_index, right_start, right_end in rollers[left_offset + 1 :]:
            distance = _segment_distance(left_start, left_end, right_start, right_end)
            assert distance >= required, (left_index, right_index, distance, required)


def test_circular_patch_chords_do_not_overlap_and_have_small_gaps():
    required = 2.0 * ROLLER_RADIUS_M + 0.004
    by_route: dict[str, list[tuple[str, tuple[float, float], tuple[float, float]]]] = {}
    half_lengths = {}
    for name, stage_name, x_m, y_m, base_yaw_rad, length_m, route_name in circular_patch_specs():
        yaw_rad = base_yaw_rad
        axis = (-math.sin(yaw_rad), math.cos(yaw_rad))
        half_length = length_m / 2.0
        start = (x_m - axis[0] * half_length, y_m - axis[1] * half_length)
        end = (x_m + axis[0] * half_length, y_m + axis[1] * half_length)
        by_route.setdefault(route_name, []).append((name, start, end))
        half_lengths[name] = half_length

    for route_name, rollers in by_route.items():
        distances = []
        for left_index, (left_name, left_start, left_end) in enumerate(rollers):
            for right_name, right_start, right_end in rollers[left_index + 1 :]:
                distance = _segment_distance(left_start, left_end, right_start, right_end)
                distances.append(distance)
                assert distance >= required, (route_name, left_name, right_name, distance, required)
        assert min(distances) - 2.0 * ROLLER_RADIUS_M <= MAX_UNSUPPORTED_GAP_M


def test_all_powered_roller_capsules_have_physical_clearance():
    min_clearance_m = 0.004
    capsules = []
    for index, x_m, y_m, base_yaw_rad, target_steer_rad, _ in roller_specs():
        capsules.append(
            _capsule(f"main_{index:02d}", ROLLER_RADIUS_M, x_m, y_m, base_yaw_rad + target_steer_rad, ROLLER_LENGTH_M)
        )

    for name, stage_name, x_m, y_m, base_yaw_rad, length_m, _ in circular_patch_specs():
        capsules.append(_capsule(name, ROLLER_RADIUS_M, x_m, y_m, base_yaw_rad, length_m))

    for name, x_m, y_m, yaw_rad, length_m in chute_roller_specs():
        capsules.append(_capsule(name, CHUTE_ROLLER_RADIUS_M, x_m, y_m, yaw_rad, length_m))

    for left_index, (left_name, left_radius, left_start, left_end) in enumerate(capsules):
        for right_name, right_radius, right_start, right_end in capsules[left_index + 1 :]:
            required = left_radius + right_radius + min_clearance_m
            distance = _segment_distance(left_start, left_end, right_start, right_end)
            assert distance >= required, (left_name, right_name, distance, required)


def test_transfer_plates_keep_centerline_support_gap_no_bigger_than_normal_roller_pitch():
    arc_length_m = ARC_RADIUS_M * ARC_TOTAL_RAD
    roller_radius_fraction = ROLLER_RADIUS_M / arc_length_m
    patch_radius_fraction = (CIRCULAR_PATCH_RADIUS_M + ROLLER_RADIUS_M) / arc_length_m
    intervals = []

    for index, *_ in roller_specs():
        fraction = index / (ROLLER_COUNT - 1)
        intervals.append((fraction - roller_radius_fraction, fraction + roller_radius_fraction))

    for _, _, start_fraction, end_fraction, _, _ in STAGES:
        center_fraction = (start_fraction + end_fraction) / 2.0
        intervals.append((center_fraction - patch_radius_fraction, center_fraction + patch_radius_fraction))

    for _, gap_start, gap_end, *_ in transfer_plate_specs():
        intervals.append((gap_start, gap_end))

    clipped = sorted((max(0.0, start), min(1.0, end)) for start, end in intervals)
    max_gap_fraction = 0.0
    cursor = 0.0
    for start, end in clipped:
        max_gap_fraction = max(max_gap_fraction, start - cursor)
        cursor = max(cursor, end)
    max_gap_fraction = max(max_gap_fraction, 1.0 - cursor)

    assert len(roller_specs()) >= 15
    assert max_gap_fraction * arc_length_m <= 0.060


def test_divert_chute_output_bodies_do_not_intersect_between_routes():
    chute_start_offset = ROLLER_LENGTH_M / 2.0 + SIDE_RAIL_CLEARANCE_M - DIVERT_CHUTE_ENTRY_OVERLAP_M
    center_offset = chute_start_offset + DIVERT_CHUTE_LENGTH_M / 2.0
    front_offset = chute_start_offset + DIVERT_CHUTE_LENGTH_M
    wall_side_offset = DIVERT_CHUTE_WIDTH_M / 2.0 + DIVERT_CHUTE_WALL_THICKNESS_M / 2.0
    boxes = []

    for _, route_name, start_fraction, end_fraction, branch_sign, _ in STAGES:
        center_x, center_y, angle = arc_centerline((start_fraction + end_fraction) / 2.0)
        normal_x = -math.sin(angle)
        normal_y = math.cos(angle)
        tangent_x = math.cos(angle)
        tangent_y = math.sin(angle)
        yaw = angle + branch_sign * math.pi / 2.0
        chute_x = center_x + branch_sign * normal_x * center_offset
        chute_y = center_y + branch_sign * normal_y * center_offset

        boxes.append(
            (
                route_name,
                f"{route_name}_floor",
                _rectangle_corners(chute_x, chute_y, yaw, DIVERT_CHUTE_LENGTH_M, DIVERT_CHUTE_WIDTH_M),
            )
        )
        for wall_name, wall_sign in (("entry", -1.0), ("exit", 1.0)):
            wall_x = chute_x + wall_sign * tangent_x * wall_side_offset
            wall_y = chute_y + wall_sign * tangent_y * wall_side_offset
            boxes.append(
                (
                    route_name,
                    f"{route_name}_{wall_name}_wall",
                    _rectangle_corners(
                        wall_x,
                        wall_y,
                        yaw,
                        DIVERT_CHUTE_LENGTH_M,
                        DIVERT_CHUTE_WALL_THICKNESS_M,
                    ),
                )
            )

        front_x = center_x + branch_sign * normal_x * (front_offset + DIVERT_CHUTE_WALL_THICKNESS_M / 2.0)
        front_y = center_y + branch_sign * normal_y * (front_offset + DIVERT_CHUTE_WALL_THICKNESS_M / 2.0)
        boxes.append(
            (
                route_name,
                f"{route_name}_front_guard",
                _rectangle_corners(
                    front_x,
                    front_y,
                    yaw,
                    DIVERT_CHUTE_WALL_THICKNESS_M,
                    DIVERT_CHUTE_WIDTH_M,
                ),
            )
        )

    for left_index, (left_route, left_name, left_corners) in enumerate(boxes):
        for right_route, right_name, right_corners in boxes[left_index + 1 :]:
            if left_route == right_route:
                continue
            separation = _rectangle_separation(left_corners, right_corners)
            assert separation >= 0.001, (left_name, right_name, separation)


def test_roller_pitch_keeps_small_round_items_supported_between_transfer_plates():
    centers = [(index, x_m, y_m) for index, x_m, y_m, _, _, _ in roller_specs()]
    max_center_spacing = max(
        math.hypot(right[1] - left[1], right[2] - left[2])
        for left, right in zip(centers, centers[1:])
        if right[0] - left[0] == 1
    )
    unsupported_gap = max_center_spacing - 2.0 * ROLLER_RADIUS_M

    assert unsupported_gap <= MAX_UNSUPPORTED_GAP_M


def test_support_gaps_are_sized_for_minimum_50mm_cargo():
    assert MIN_CARGO_FOOTPRINT_M == 0.050
    assert MAX_UNSUPPORTED_GAP_M <= MIN_CARGO_FOOTPRINT_M * 0.40

    main_surface_gaps = []
    rollers = roller_specs()
    for left, right in zip(rollers, rollers[1:]):
        if right[0] - left[0] != 1:
            continue
        center_distance_m = math.hypot(right[1] - left[1], right[2] - left[2])
        main_surface_gaps.append(center_distance_m - 2.0 * ROLLER_RADIUS_M)

    assert max(main_surface_gaps) <= MAX_UNSUPPORTED_GAP_M
    assert CIRCULAR_PATCH_ROLLER_PITCH_M - 2.0 * ROLLER_RADIUS_M <= MAX_UNSUPPORTED_GAP_M
    assert CHUTE_ROLLER_PITCH_M - 2.0 * CHUTE_ROLLER_RADIUS_M <= MAX_UNSUPPORTED_GAP_M


def test_gap_fillers_exist_between_dense_roller_rows():
    root = _root()
    base_link = root.find(".//model[@name='roller_conveyor_physics']/link[@name='base_link']")
    assert base_link is not None

    collision_names = {collision.attrib["name"] for collision in base_link.findall("./collision")}
    assert lane_deck_specs()
    assert chute_gap_filler_specs()
    for name, *_ in lane_deck_specs()[:8]:
        assert f"{name}_collision" in collision_names
    for name, *_ in chute_gap_filler_specs()[:8]:
        assert f"{name}_collision" in collision_names


def test_arc_world_has_physical_side_rails_route_chutes_and_end_guards():
    root = _root()
    base_link = root.find(".//model[@name='roller_conveyor_physics']/link[@name='base_link']")
    assert base_link is not None

    collision_names = {collision.attrib["name"] for collision in base_link.findall("./collision")}
    side_rails = [name for name in collision_names if "_side_rail_" in name and name.endswith("_collision")]

    assert RAIL_SEGMENT_COUNT <= len(side_rails) < RAIL_SEGMENT_COUNT * 2
    for _, route_name, *_ in STAGES:
        assert f"{route_name}_entry_transfer_collision" in collision_names
        assert f"{route_name}_exit_transfer_collision" in collision_names
        assert f"{route_name}_divert_chute_floor_collision" in collision_names
        assert f"{route_name}_divert_chute_entry_wall_collision" in collision_names
        assert f"{route_name}_divert_chute_exit_wall_collision" in collision_names
        assert f"{route_name}_divert_chute_front_guard_collision" in collision_names
    assert "entry_end_guard_collision" in collision_names
    assert "exit_tray_floor_collision" in collision_names
    assert "exit_tray_left_wall_collision" in collision_names
    assert "exit_tray_right_wall_collision" in collision_names
    assert "exit_tray_front_guard_collision" in collision_names


def _capsule(
    name: str,
    radius_m: float,
    x_m: float,
    y_m: float,
    yaw_rad: float,
    length_m: float,
) -> tuple[str, float, tuple[float, float], tuple[float, float]]:
    axis = (-math.sin(yaw_rad), math.cos(yaw_rad))
    half_length = length_m / 2.0
    start = (x_m - axis[0] * half_length, y_m - axis[1] * half_length)
    end = (x_m + axis[0] * half_length, y_m + axis[1] * half_length)
    return name, radius_m, start, end


def _model_xy(model: ET.Element) -> tuple[float, float]:
    pose = model.findtext("./pose")
    assert pose is not None
    values = [float(value) for value in pose.split()]
    return values[0], values[1]


def _item_footprint_corners(model: ET.Element) -> list[tuple[float, float]]:
    pose = model.findtext("./pose")
    assert pose is not None
    values = [float(value) for value in pose.split()]
    x_m, y_m, yaw_rad = values[0], values[1], values[5]
    box = model.find(".//collision/geometry/box/size")
    if box is not None and box.text is not None:
        sx, sy, _ = (float(value) for value in box.text.split())
        return _rectangle_corners(x_m, y_m, yaw_rad, sx, sy)
    cylinder = model.find(".//collision/geometry/cylinder/radius")
    if cylinder is not None and cylinder.text is not None:
        radius = float(cylinder.text)
        return _rectangle_corners(x_m, y_m, yaw_rad, 2.0 * radius, 2.0 * radius)
    raise AssertionError(f"Unsupported item geometry: {model.attrib['name']}")


def _rectangle_corners(
    center_x: float,
    center_y: float,
    yaw_rad: float,
    length_m: float,
    width_m: float,
) -> list[tuple[float, float]]:
    length_axis = (math.cos(yaw_rad), math.sin(yaw_rad))
    width_axis = (-math.sin(yaw_rad), math.cos(yaw_rad))
    return [
        (
            center_x + length_sign * length_axis[0] * length_m / 2.0 + width_sign * width_axis[0] * width_m / 2.0,
            center_y + length_sign * length_axis[1] * length_m / 2.0 + width_sign * width_axis[1] * width_m / 2.0,
        )
        for length_sign, width_sign in ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0))
    ]


def _rectangle_separation(
    first: list[tuple[float, float]],
    second: list[tuple[float, float]],
) -> float:
    min_penetration = math.inf
    for rectangle in (first, second):
        for index, point in enumerate(rectangle):
            next_point = rectangle[(index + 1) % len(rectangle)]
            edge = (next_point[0] - point[0], next_point[1] - point[1])
            axis = (-edge[1], edge[0])
            axis_length = math.hypot(axis[0], axis[1])
            axis = (axis[0] / axis_length, axis[1] / axis_length)
            first_projection = _project_rectangle(first, axis)
            second_projection = _project_rectangle(second, axis)
            if first_projection[1] < second_projection[0]:
                return second_projection[0] - first_projection[1]
            if second_projection[1] < first_projection[0]:
                return first_projection[0] - second_projection[1]
            min_penetration = min(
                min_penetration,
                min(first_projection[1], second_projection[1]) - max(first_projection[0], second_projection[0]),
            )
    return -min_penetration


def _project_rectangle(
    rectangle: list[tuple[float, float]],
    axis: tuple[float, float],
) -> tuple[float, float]:
    projections = [point[0] * axis[0] + point[1] * axis[1] for point in rectangle]
    return min(projections), max(projections)


def _segment_distance(
    first_start: tuple[float, float],
    first_end: tuple[float, float],
    second_start: tuple[float, float],
    second_end: tuple[float, float],
) -> float:
    if _segments_intersect(first_start, first_end, second_start, second_end):
        return 0.0
    return min(
        _point_segment_distance(first_start, second_start, second_end),
        _point_segment_distance(first_end, second_start, second_end),
        _point_segment_distance(second_start, first_start, first_end),
        _point_segment_distance(second_end, first_start, first_end),
    )


def _point_segment_distance(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    segment = (end[0] - start[0], end[1] - start[1])
    segment_len_sq = segment[0] * segment[0] + segment[1] * segment[1]
    if segment_len_sq == 0.0:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    t = ((point[0] - start[0]) * segment[0] + (point[1] - start[1]) * segment[1]) / segment_len_sq
    t = max(0.0, min(1.0, t))
    closest = (start[0] + segment[0] * t, start[1] + segment[1] * t)
    return math.hypot(point[0] - closest[0], point[1] - closest[1])


def _segments_intersect(
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
    d: tuple[float, float],
) -> bool:
    def orientation(p: tuple[float, float], q: tuple[float, float], r: tuple[float, float]) -> float:
        return (q[1] - p[1]) * (r[0] - q[0]) - (q[0] - p[0]) * (r[1] - q[1])

    o1 = orientation(a, b, c)
    o2 = orientation(a, b, d)
    o3 = orientation(c, d, a)
    o4 = orientation(c, d, b)
    return o1 * o2 < 0.0 and o3 * o4 < 0.0
