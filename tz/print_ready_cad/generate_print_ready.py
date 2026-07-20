from __future__ import annotations

import csv
import json
import math
import shutil
import struct
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Iterable

import cadquery as cq
from cadquery import exporters, importers


ROOT = Path(__file__).resolve().parent
REVISION = "C"
OUT = ROOT / "generated_revC"
STEP_ASM = OUT / "step" / "assemblies"
STEP_PART = OUT / "step" / "parts"
STL_PART = OUT / "stl" / "parts"
PREVIEW = OUT / "previews"
VALIDATION = OUT / "validation"
BOM_DIR = OUT / "bom"


@dataclass(frozen=True)
class Params:
    # Demonstrator architecture
    scale: float = 0.1
    printer_x: float = 220.0
    printer_y: float = 220.0
    printer_z: float = 220.0
    product_envelope: float = 50.0
    belt_clear_width: float = 65.0
    outer_frame_width: float = 94.0
    table_surface_z: float = 82.0

    # FDM and hardware
    moving_clearance_diametral: float = 0.4
    moving_clearance_axial: float = 0.4
    m3_clearance: float = 3.4
    m4_clearance: float = 4.4
    axle_diameter: float = 2.0
    axle_bore: float = 2.4
    heatset_m3_pilot: float = 4.2
    heatset_m4_pilot: float = 5.6
    circle_ratio_default: float = 0.8
    customer_min_x: float = 10.0
    customer_min_y: float = 10.0
    customer_min_z: float = 2.0
    customer_max_x: float = 450.0
    customer_max_y: float = 320.0
    customer_max_z: float = 320.0

    # Main modules
    input_length: float = 180.0
    cv_length: float = 140.0
    buffer_length: float = 140.0
    divert_length: float = 210.0
    b_centering_length: float = 200.0
    external_sorter_interface_length: float = 400.0
    foundation_panel_length: float = 200.0
    foundation_panel_width: float = 200.0
    foundation_tiles_x: int = 8
    foundation_tiles_y: int = 8
    foundation_thickness: float = 6.0
    foundation_joiner_thickness: float = 6.0
    foundation_y_offset: float = -20.0
    main_origin_x: float = 30.0
    transfer_plate_length: float = 4.2

    # Steering cassette
    cassette_count: int = 6
    cassette_pitch: float = 33.2
    cassette_length: float = 24.5
    cassette_width: float = 62.0
    cassette_centers: tuple[float, ...] = (22.0, 55.2, 88.4, 121.6, 154.8, 188.0)
    rollers_per_cassette: int = 3
    roller_diameter: float = 8.0
    roller_face: float = 54.0
    roller_pitch: float = 11.5
    roller_center_z: float = 78.0
    pivot_post_diameter: float = 8.0
    pivot_bore: float = 4.4
    crank_radius: float = 15.0
    crank_thickness: float = 4.0
    crank_z: float = 52.0
    tie_bar_z: float = 57.0
    c_angle_deg: float = 18.0
    d_angle_deg: float = 14.0

    # Branches and safety
    side_path_length: float = 44.0
    fence_height: float = 76.0
    c_branch_clear_width: float = 82.0
    c_branch_outer_width: float = 112.0
    c_branch_centered_width: float = 60.0
    d_branch_clear_width: float = 65.0
    d_branch_outer_width: float = 94.0
    d_branch_centered_width: float = 38.0
    branch_takeaway_length: float = 180.0
    branch_centering_length: float = 160.0
    branch_repack_length: float = 170.0
    branch_outfeed_length: float = 140.0
    repack_arch_height: float = 88.0
    external_sorter_width: float = 180.0
    external_sorter_height: float = 158.0

    # Control assumptions
    conveyor_speed_mps: float = 1.0
    cv_latency_s: float = 0.25
    controller_latency_s: float = 0.03
    actuator_latency_s: float = 0.07
    buffer_full_scale_mm: float = 700.0


P = Params()


@dataclass(frozen=True)
class PartRecord:
    code: str
    name: str
    quantity: int
    material: str
    process: str
    orientation: str
    supports: str
    assembly: str
    shape: cq.Workplane
    notes: str


@dataclass(frozen=True)
class PurchasedRecord:
    code: str
    name: str
    quantity: int
    assembly: str
    notes: str


def wp_from_solid(solid: cq.Shape) -> cq.Workplane:
    return cq.Workplane(obj=solid)


def centered_box(
    size_x: float,
    size_y: float,
    size_z: float,
    center: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> cq.Workplane:
    return (
        cq.Workplane("XY")
        .box(size_x, size_y, size_z, centered=(True, True, True))
        .translate(center)
    )


def cylinder_axis(
    diameter: float,
    length: float,
    center: tuple[float, float, float],
    direction: tuple[float, float, float],
) -> cq.Workplane:
    dx, dy, dz = direction
    start = cq.Vector(
        center[0] - dx * length / 2.0,
        center[1] - dy * length / 2.0,
        center[2] - dz * length / 2.0,
    )
    return wp_from_solid(
        cq.Solid.makeCylinder(
            diameter / 2.0,
            length,
            start,
            cq.Vector(dx, dy, dz),
        )
    )


def cylinder_x(diameter: float, length: float, center: tuple[float, float, float]) -> cq.Workplane:
    return cylinder_axis(diameter, length, center, (1.0, 0.0, 0.0))


def cylinder_y(diameter: float, length: float, center: tuple[float, float, float]) -> cq.Workplane:
    return cylinder_axis(diameter, length, center, (0.0, 1.0, 0.0))


def cylinder_z(diameter: float, length: float, center: tuple[float, float, float]) -> cq.Workplane:
    return cylinder_axis(diameter, length, center, (0.0, 0.0, 1.0))


def fuse(shapes: Iterable[cq.Workplane]) -> cq.Workplane:
    items = list(shapes)
    if not items:
        raise ValueError("At least one shape is required")
    result = items[0]
    for shape in items[1:]:
        result = result.union(shape)
    return result


def compound(shapes: Iterable[cq.Workplane]) -> cq.Workplane:
    solids: list[cq.Shape] = []
    for workplane in shapes:
        value = workplane.val()
        if isinstance(value, cq.Compound):
            solids.extend(value.Solids())
        elif isinstance(value, cq.Shape):
            solids.append(value)
        else:
            raise TypeError(f"Unsupported CadQuery value: {type(value)}")
    return wp_from_solid(cq.Compound.makeCompound(solids))


def rotate_z(shape: cq.Workplane, angle_deg: float, center: tuple[float, float, float]) -> cq.Workplane:
    return shape.rotate(center, (center[0], center[1], center[2] + 1.0), angle_deg)


def bbox(shape: cq.Workplane) -> tuple[float, float, float]:
    bb = shape.val().BoundingBox()
    return (bb.xlen, bb.ylen, bb.zlen)


def volume(shape: cq.Workplane) -> float:
    value = shape.val()
    if isinstance(value, cq.Compound):
        return sum(s.Volume() for s in value.Solids())
    return value.Volume()


def stadium_bar(
    length: float,
    width: float,
    thickness: float,
    center: tuple[float, float, float],
) -> cq.Workplane:
    x, y, z = center
    radius = width / 2.0
    body = centered_box(length - width, width, thickness, center)
    return fuse(
        [
            body,
            cylinder_z(width, thickness, (x - length / 2.0 + radius, y, z)),
            cylinder_z(width, thickness, (x + length / 2.0 - radius, y, z)),
        ]
    )


def link_between_xy(
    start: tuple[float, float],
    end: tuple[float, float],
    width: float,
    thickness: float,
    z: float,
    hole_diameter: float | None = None,
) -> cq.Workplane:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    angle = math.degrees(math.atan2(dy, dx))
    center = ((start[0] + end[0]) / 2.0, (start[1] + end[1]) / 2.0, z)
    link = stadium_bar(math.hypot(dx, dy) + width, width, thickness, center)
    link = rotate_z(link, angle, center)
    if hole_diameter is not None:
        for x, y in (start, end):
            link = link.cut(cylinder_z(hole_diameter, thickness + 4.0, (x, y, z)))
    return link


def make_standard_frame(length: float) -> cq.Workplane:
    y_rail = P.outer_frame_width / 2.0 - 3.0
    parts = [
        centered_box(length, 6.0, 16.0, (length / 2.0, y_rail, 70.0)),
        centered_box(length, 6.0, 16.0, (length / 2.0, -y_rail, 70.0)),
        centered_box(6.0, P.outer_frame_width, 16.0, (3.0, 0.0, 70.0)),
        centered_box(6.0, P.outer_frame_width, 16.0, (length - 3.0, 0.0, 70.0)),
    ]
    for x in (20.0, length - 20.0):
        parts.append(centered_box(8.0, P.outer_frame_width - 12.0, 6.0, (x, 0.0, 61.0)))
        for side in (-1.0, 1.0):
            y = side * (P.outer_frame_width / 2.0 - 8.0)
            parts.append(centered_box(8.0, 8.0, 58.0, (x, y, 31.0)))
            parts.append(centered_box(16.0, 16.0, 4.0, (x, y, 2.0)))
    for x in (8.0, length - 8.0):
        for side in (-1.0, 1.0):
            parts.append(
                centered_box(
                    18.0,
                    8.0,
                    20.0,
                    (x, side * y_rail, 76.4),
                )
            )
    frame = fuse(parts)
    for x in (3.0, length - 3.0):
        for y in (-32.0, 32.0):
            frame = frame.cut(cylinder_x(P.m3_clearance, 10.0, (x, y, 70.0)))
    for x in (8.0, length - 8.0):
        frame = frame.cut(cylinder_y(13.4, P.outer_frame_width + 12.0, (x, 0.0, 76.4)))
    for x in (20.0, length - 20.0):
        for side in (-1.0, 1.0):
            y = side * (P.outer_frame_width / 2.0 - 8.0)
            frame = frame.cut(cylinder_z(P.m4_clearance, 10.0, (x, y, 2.0)))
    return frame


def make_transfer_plate() -> cq.Workplane:
    plate = centered_box(
        P.transfer_plate_length,
        P.belt_clear_width,
        2.4,
        (0.0, 0.0, 80.8),
    )
    for y in (-25.0, 25.0):
        plate = plate.cut(cylinder_z(P.m3_clearance, 8.0, (0.0, y, 80.8)))
    return plate


def make_drive_bracket() -> cq.Workplane:
    foot = centered_box(34.0, 22.0, 4.0, (0.0, 0.0, 2.0))
    wall = centered_box(34.0, 4.0, 28.0, (0.0, 9.0, 16.0))
    brace_a = centered_box(5.0, 18.0, 22.0, (-14.5, 0.0, 13.0))
    brace_b = centered_box(5.0, 18.0, 22.0, (14.5, 0.0, 13.0))
    bracket = fuse([foot, wall, brace_a, brace_b])
    bracket = bracket.cut(cylinder_y(6.4, 10.0, (0.0, 9.0, 20.0)))
    for x in (-12.0, 12.0):
        bracket = bracket.cut(cylinder_z(P.m3_clearance, 8.0, (x, -5.0, 2.0)))
    return bracket


def make_gearmotor_envelope() -> cq.Workplane:
    body = cylinder_y(25.0, 38.0, (0.0, 0.0, 0.0))
    gearbox = centered_box(28.0, 12.0, 28.0, (0.0, 21.0, 0.0))
    shaft = cylinder_y(6.0, 16.0, (0.0, 33.0, 0.0))
    return compound([body, gearbox, shaft])


def make_conveyor_drum() -> cq.Workplane:
    drum = cylinder_y(10.0, P.belt_clear_width + 4.0, (0.0, 0.0, 0.0))
    return drum.cut(
        cylinder_y(4.2, P.belt_clear_width + 8.0, (0.0, 0.0, 0.0))
    )


def make_drum_shaft(length: float) -> cq.Workplane:
    return cylinder_y(4.0, length, (0.0, 0.0, 0.0))


def make_bearing_624() -> cq.Workplane:
    bearing = cylinder_y(13.0, 5.0, (0.0, 0.0, 0.0))
    return bearing.cut(cylinder_y(4.2, 7.0, (0.0, 0.0, 0.0)))


def make_belt_loop(length: float) -> cq.Workplane:
    drum_x = 8.0
    upper = centered_box(
        length - 2.0 * drum_x,
        P.belt_clear_width,
        1.2,
        (length / 2.0, 0.0, 81.4),
    )
    lower = centered_box(
        length - 2.0 * drum_x,
        P.belt_clear_width,
        1.2,
        (length / 2.0, 0.0, 71.4),
    )
    wraps = [
        cylinder_y(11.2, P.belt_clear_width, (drum_x, 0.0, 76.4)),
        cylinder_y(11.2, P.belt_clear_width, (length - drum_x, 0.0, 76.4)),
    ]
    return compound([upper, lower] + wraps)


def make_drive_belt_guard(length: float) -> cq.Workplane:
    start = (length - 34.0, 20.0)
    end = (length - 8.0, 76.4)
    dx = end[0] - start[0]
    dz = end[1] - start[1]
    center = ((start[0] + end[0]) / 2.0, -52.0, (start[1] + end[1]) / 2.0)
    angle = -math.degrees(math.atan2(dz, dx))
    guard = centered_box(math.hypot(dx, dz), 10.0, 16.0, center)
    guard = guard.rotate(center, (center[0], center[1] + 1.0, center[2]), angle)
    pulleys = [
        cylinder_y(14.0, 10.0, (start[0], -52.0, start[1])),
        cylinder_y(14.0, 10.0, (end[0], -52.0, end[1])),
    ]
    outer = fuse([guard] + pulleys)
    inner_guard = centered_box(max(4.0, math.hypot(dx, dz) - 4.0), 14.0, 10.0, center)
    inner_guard = inner_guard.rotate(
        center,
        (center[0], center[1] + 1.0, center[2]),
        angle,
    )
    inner = fuse(
        [
            inner_guard,
            cylinder_y(10.0, 14.0, (start[0], -52.0, start[1])),
            cylinder_y(10.0, 14.0, (end[0], -52.0, end[1])),
        ]
    )
    return outer.cut(inner)


def make_deck(length: float, with_guides: bool = True) -> cq.Workplane:
    deck = centered_box(length - 32.0, P.belt_clear_width, 2.4, (length / 2.0, 0.0, 79.4))
    if with_guides:
        guides = [
            centered_box(length - 14.0, 3.0, 14.0, (length / 2.0, 34.0, 86.4)),
            centered_box(length - 14.0, 3.0, 14.0, (length / 2.0, -34.0, 86.4)),
        ]
        deck = fuse([deck] + guides)
    for x in (12.0, length - 12.0):
        for y in (-25.0, 25.0):
            deck = deck.cut(cylinder_z(P.m3_clearance, 8.0, (x, y, 79.4)))
    return deck


def make_input_nose() -> cq.Workplane:
    nose = centered_box(17.4, P.belt_clear_width, 3.0, (-9.0, 0.0, P.table_surface_z - 1.5))
    ramp = centered_box(17.4, P.belt_clear_width, 2.4, (-9.0, 0.0, P.table_surface_z - 2.0))
    ramp = ramp.rotate((0.0, 0.0, P.table_surface_z), (0.0, 1.0, P.table_surface_z), 5.0)
    return fuse([nose, ramp])


def make_cv_arch() -> cq.Workplane:
    parts = [
        centered_box(8.0, 10.0, 70.0, (0.0, 39.0, 115.0)),
        centered_box(8.0, 10.0, 70.0, (0.0, -39.0, 115.0)),
        centered_box(8.0, 88.0, 8.0, (0.0, 0.0, 150.0)),
    ]
    arch = fuse(parts)
    for y in (-39.0, 39.0):
        arch = arch.cut(cylinder_z(P.m3_clearance, 12.0, (0.0, y, 82.0)))
    return arch


def make_cv_top_bridge() -> cq.Workplane:
    bridge = centered_box(P.cv_length - 24.0, 10.0, 8.0, (P.cv_length / 2.0, 0.0, 150.0))
    for x in (12.0, P.cv_length - 12.0):
        bridge = bridge.cut(cylinder_z(P.m3_clearance, 12.0, (x, 0.0, 150.0)))
    return bridge


def make_camera_pod() -> cq.Workplane:
    pod = centered_box(24.0, 18.0, 14.0, (0.0, 0.0, 0.0))
    pod = pod.cut(cylinder_x(8.2, 30.0, (0.0, 0.0, 0.0)))
    for y in (-6.0, 6.0):
        pod = pod.cut(cylinder_z(P.m3_clearance, 20.0, (-8.0, y, 0.0)))
    return pod


def make_buffer_gate() -> cq.Workplane:
    arm = stadium_bar(74.0, 9.0, 4.0, (0.0, 0.0, 0.0))
    arm = arm.cut(cylinder_z(P.m4_clearance, 8.0, (-32.5, 0.0, 0.0)))
    arm = arm.cut(cylinder_z(P.m3_clearance, 8.0, (32.5, 0.0, 0.0)))
    return arm


def make_sensor_bracket() -> cq.Workplane:
    vertical = centered_box(6.0, 18.0, 32.0, (0.0, 0.0, 16.0))
    top = centered_box(18.0, 18.0, 4.0, (6.0, 0.0, 30.0))
    bracket = fuse([vertical, top])
    bracket = bracket.cut(cylinder_y(P.m3_clearance, 24.0, (0.0, 0.0, 10.0)))
    bracket = bracket.cut(cylinder_z(P.m3_clearance, 8.0, (8.0, 0.0, 30.0)))
    return bracket


def make_divert_frame(side: int) -> cq.Workplane:
    length = P.divert_length
    active_y = side * (P.outer_frame_width / 2.0 - 3.0)
    passive_y = -side * (P.outer_frame_width / 2.0 - 3.0)
    parts = [
        centered_box(length, 6.0, 16.0, (length / 2.0, passive_y, 70.0)),
        centered_box(22.0, 6.0, 16.0, (11.0, active_y, 70.0)),
        centered_box(22.0, 6.0, 16.0, (length - 11.0, active_y, 70.0)),
        centered_box(6.0, P.outer_frame_width, 16.0, (3.0, 0.0, 70.0)),
        centered_box(6.0, P.outer_frame_width, 16.0, (length - 3.0, 0.0, 70.0)),
        centered_box(length - 16.0, 3.0, 18.0, (length / 2.0, passive_y - side * 4.0, 86.5)),
    ]
    for x in P.cassette_centers:
        cross = centered_box(9.0, P.outer_frame_width - 10.0, 6.0, (x, 0.0, 62.0))
        cross = cross.cut(cylinder_z(P.pivot_post_diameter + P.moving_clearance_diametral, 12.0, (x, 0.0, 62.0)))
        parts.append(cross)
    for x in (20.0, length - 20.0):
        for leg_side in (-1.0, 1.0):
            y = leg_side * (P.outer_frame_width / 2.0 - 8.0)
            parts.append(centered_box(8.0, 8.0, 58.0, (x, y, 31.0)))
            parts.append(centered_box(16.0, 16.0, 4.0, (x, y, 2.0)))
    frame = fuse(parts)
    for x in (3.0, length - 3.0):
        for y in (-32.0, 32.0):
            frame = frame.cut(cylinder_x(P.m3_clearance, 10.0, (x, y, 70.0)))
    for x in (20.0, length - 20.0):
        for leg_side in (-1.0, 1.0):
            y = leg_side * (P.outer_frame_width / 2.0 - 8.0)
            frame = frame.cut(cylinder_z(P.m4_clearance, 10.0, (x, y, 2.0)))
    return frame


def make_roller_body() -> cq.Workplane:
    roller = cylinder_y(P.roller_diameter, P.roller_face, (0.0, 0.0, 0.0))
    return roller.cut(cylinder_y(P.axle_bore, P.roller_face + 4.0, (0.0, 0.0, 0.0)))


def make_cassette_frame() -> cq.Workplane:
    z_cheek = 74.0
    y_cheek = P.cassette_width / 2.0 - 2.0
    parts = [
        centered_box(P.cassette_length, 4.0, 8.0, (0.0, y_cheek, z_cheek)),
        centered_box(P.cassette_length, 4.0, 8.0, (0.0, -y_cheek, z_cheek)),
        centered_box(4.0, P.cassette_width, 6.0, (-P.cassette_length / 2.0 + 2.0, 0.0, 70.0)),
        centered_box(4.0, P.cassette_width, 6.0, (P.cassette_length / 2.0 - 2.0, 0.0, 70.0)),
    ]
    # Support combs sit 0.6 mm below roller crowns, leave 0.4 mm per side,
    # and extend down into the cheek frame so each cassette is one printable solid.
    comb_width = P.roller_pitch - P.roller_diameter - 0.8
    for x in (-P.roller_pitch / 2.0, P.roller_pitch / 2.0):
        parts.append(centered_box(comb_width, P.roller_face, 7.4, (x, 0.0, 77.7)))
    parts.append(
        centered_box(
            P.cassette_length - 4.0,
            6.0,
            5.0,
            (0.0, 0.0, 70.0),
        )
    )
    pivot = cylinder_z(P.pivot_post_diameter, 24.0, (0.0, 0.0, 60.0))
    pivot = pivot.cut(cylinder_z(P.pivot_bore, 30.0, (0.0, 0.0, 60.0)))
    key = centered_box(2.0, 2.2, 10.0, (P.pivot_post_diameter / 2.0, 0.0, 53.0))
    parts.extend([pivot, key])
    cassette = fuse(parts)
    for x in (-P.roller_pitch, 0.0, P.roller_pitch):
        cassette = cassette.cut(cylinder_y(P.axle_bore, P.cassette_width + 6.0, (x, 0.0, P.roller_center_z)))
    return cassette


def make_crank(side: int) -> cq.Workplane:
    arm_center_y = side * P.crank_radius / 2.0
    arm = stadium_bar(
        P.crank_radius + 12.0,
        8.0,
        P.crank_thickness,
        (0.0, arm_center_y, P.crank_z),
    ).rotate(
        (-P.crank_radius / 2.0, arm_center_y, P.crank_z),
        (-P.crank_radius / 2.0, arm_center_y, P.crank_z + 1.0),
        90.0,
    )
    arm = arm.cut(cylinder_z(P.pivot_post_diameter + P.moving_clearance_diametral, 8.0, (0.0, 0.0, P.crank_z)))
    arm = arm.cut(cylinder_z(P.m3_clearance, 8.0, (0.0, side * P.crank_radius, P.crank_z)))
    keyway = centered_box(2.4, 2.6, 8.0, (P.pivot_post_diameter / 2.0, 0.0, P.crank_z))
    return arm.cut(keyway)


def make_tie_bar() -> cq.Workplane:
    span = P.cassette_centers[-1] - P.cassette_centers[0]
    length = span + 12.0
    bar = stadium_bar(length, 8.0, 3.0, (length / 2.0, 0.0, P.tie_bar_z))
    for index in range(P.cassette_count):
        x = 6.0 + index * P.cassette_pitch
        bar = bar.cut(cylinder_z(P.m3_clearance, 8.0, (x, 0.0, P.tie_bar_z)))
    return bar


def make_servo_bracket() -> cq.Workplane:
    tower_height = 32.5
    parts = [
        centered_box(8.0, 40.0, 4.0, (-25.5, 0.0, 2.0)),
        centered_box(8.0, 40.0, 4.0, (25.5, 0.0, 2.0)),
        centered_box(7.0, 34.0, tower_height, (-25.5, 0.0, tower_height / 2.0)),
        centered_box(7.0, 34.0, tower_height, (25.5, 0.0, tower_height / 2.0)),
        centered_box(51.0, 8.0, 4.0, (0.0, 0.0, 2.0)),
    ]
    bracket = fuse(parts)
    for x in (-25.5, 25.5):
        for y in (-8.0, 8.0):
            bracket = bracket.cut(cylinder_z(P.m3_clearance, 10.0, (x, y, tower_height)))
    return bracket


def make_servo_mock() -> cq.Workplane:
    body = centered_box(40.5, 20.0, 43.0, (0.0, 0.0, 21.5))
    ears = centered_box(54.0, 20.0, 3.0, (0.0, 0.0, 34.0))
    horn = cylinder_z(20.0, 3.0, (13.0, 0.0, 46.0))
    return compound([body, ears, horn])


def crank_endpoint(side: int, angle_deg: float) -> tuple[float, float]:
    theta = math.radians(angle_deg)
    return (
        -side * P.crank_radius * math.sin(theta),
        side * P.crank_radius * math.cos(theta),
    )


def make_servo_drive_link(side: int, angle_deg: float) -> cq.Workplane:
    servo_horn = (P.divert_length / 2.0, -side * 58.0)
    dx, dy = crank_endpoint(side, angle_deg)
    driven_index = P.cassette_count // 2
    crank_pin = (P.cassette_centers[driven_index] + dx, dy)
    return link_between_xy(
        servo_horn,
        crank_pin,
        7.0,
        2.0,
        46.0,
        P.m3_clearance,
    )


def make_cassette_with_hardware(angle_deg: float, side: int) -> cq.Workplane:
    items = [make_cassette_frame(), make_crank(side)]
    for x in (-P.roller_pitch, 0.0, P.roller_pitch):
        items.append(make_roller_body().translate((x, 0.0, P.roller_center_z)))
        items.append(cylinder_y(P.axle_diameter, P.roller_face + 6.0, (x, 0.0, P.roller_center_z)))
    local = compound(items)
    return rotate_z(local, angle_deg, (0.0, 0.0, 0.0))


def make_divert_assembly(side: int, angle_deg: float) -> cq.Assembly:
    asm = cq.Assembly()
    asm.add(make_divert_frame(side), name="frame", color=cq.Color(0.18, 0.22, 0.28))
    dx, dy = crank_endpoint(side, angle_deg)
    for index, x in enumerate(P.cassette_centers, start=1):
        asm.add(
            make_cassette_with_hardware(angle_deg, side).translate((x, 0.0, 0.0)),
            name=f"cassette_{index:02d}",
            color=cq.Color(0.95, 0.58, 0.15) if side > 0 else cq.Color(0.52, 0.30, 0.90),
        )
    tie = make_tie_bar().translate((P.cassette_centers[0] + dx - 6.0, dy, 0.0))
    asm.add(tie, name="synchronizing_tie_bar", color=cq.Color(0.75, 0.76, 0.78))
    asm.add(
        make_servo_drive_link(side, angle_deg),
        name="servo_drive_link",
        color=cq.Color(0.86, 0.24, 0.18),
    )
    bracket_x = P.divert_length / 2.0 - 13.0
    bracket_y = -side * 58.0
    asm.add(
        make_servo_bracket().translate((bracket_x, bracket_y, 0.0)),
        name="servo_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_servo_mock().translate((bracket_x, bracket_y, 0.0)),
        name="servo_MG996R_envelope",
        color=cq.Color(0.16, 0.16, 0.18),
    )
    m4_screw = vendor_part("iso4762_socket_head_cap_screw_m4x25.step")
    m4_washer = vendor_part("flat_washer_normal_m4_simple.step")
    m4_nut = vendor_part("nylon_locknut_m4_simple.step")
    m3_screw = vendor_part("ISO4762_M3x12.step")
    m3_washer = vendor_part("din125_flat_washer_m3.step")
    m3_nut = vendor_part("nyloc_nut_m3.step")
    for index, x in enumerate(P.cassette_centers, start=1):
        asm.add(
            m4_screw.translate((x, 0.0, 74.0)),
            name=f"pivot_M4x25_{index:02d}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
        asm.add(
            m4_washer.translate((x, 0.0, 47.0)),
            name=f"pivot_washer_M4_{index:02d}",
            color=cq.Color(0.74, 0.75, 0.78),
        )
        asm.add(
            m4_nut.translate((x, 0.0, 43.8)),
            name=f"pivot_nyloc_M4_{index:02d}",
            color=cq.Color(0.58, 0.60, 0.63),
        )
        pin_x = x + dx
        pin_y = dy
        asm.add(
            m3_screw.translate((pin_x, pin_y, 62.0)),
            name=f"tie_M3x12_{index:02d}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
        asm.add(
            m3_washer.translate((pin_x, pin_y, 47.0)),
            name=f"tie_washer_M3_{index:02d}",
            color=cq.Color(0.74, 0.75, 0.78),
        )
        asm.add(
            m3_nut.translate((pin_x, pin_y, 43.1)),
            name=f"tie_nyloc_M3_{index:02d}",
            color=cq.Color(0.58, 0.60, 0.63),
        )
    for index, (sx, sy) in enumerate(
        (
            (bracket_x - 25.5, bracket_y - 8.0),
            (bracket_x - 25.5, bracket_y + 8.0),
            (bracket_x + 25.5, bracket_y - 8.0),
            (bracket_x + 25.5, bracket_y + 8.0),
        ),
        start=1,
    ):
        asm.add(
            m3_screw.translate((sx, sy, 35.5)),
            name=f"servo_mount_M3x12_{index:02d}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
    add_foundation_m4_screws(
        asm,
        (
            (20.0, -P.outer_frame_width / 2.0 + 8.0),
            (20.0, P.outer_frame_width / 2.0 - 8.0),
            (P.divert_length - 20.0, -P.outer_frame_width / 2.0 + 8.0),
            (P.divert_length - 20.0, P.outer_frame_width / 2.0 - 8.0),
        ),
        prefix="divert_frame_feet",
    )
    return asm


def make_centering_deck() -> cq.Workplane:
    length = P.b_centering_length
    deck = centered_box(length - 32.0, P.belt_clear_width, 2.4, (length / 2.0, 0.0, 79.4))
    left = (
        cq.Workplane("XY")
        .polyline([(6.0, 34.0), (length - 6.0, 23.0), (length - 6.0, 20.0), (6.0, 31.0)])
        .close()
        .extrude(18.0)
        .translate((0.0, 0.0, 80.0))
    )
    right = (
        cq.Workplane("XY")
        .polyline([(6.0, -34.0), (length - 6.0, -23.0), (length - 6.0, -20.0), (6.0, -31.0)])
        .close()
        .extrude(18.0)
        .translate((0.0, 0.0, 80.0))
    )
    return fuse([deck, left, right])


def make_fence_post() -> cq.Workplane:
    post = centered_box(8.0, 8.0, P.fence_height, (0.0, 0.0, P.fence_height / 2.0))
    foot = centered_box(22.0, 22.0, 4.0, (0.0, 0.0, 2.0))
    part = fuse([post, foot])
    for x in (-7.0, 7.0):
        part = part.cut(cylinder_z(P.m4_clearance, 8.0, (x, 0.0, 2.0)))
    return part


def make_fence_panel() -> cq.Workplane:
    length = 192.0
    height = 62.0
    border = [
        centered_box(length, 5.0, 5.0, (length / 2.0, 0.0, 2.5)),
        centered_box(length, 5.0, 5.0, (length / 2.0, 0.0, height - 2.5)),
        centered_box(5.0, 5.0, height, (2.5, 0.0, height / 2.0)),
        centered_box(5.0, 5.0, height, (length - 2.5, 0.0, height / 2.0)),
    ]
    for x in range(20, 191, 20):
        border.append(centered_box(2.0, 3.0, height - 10.0, (float(x), 0.0, height / 2.0)))
    return fuse(border)


def make_control_box() -> cq.Workplane:
    outer = centered_box(80.0, 52.0, 70.0, (0.0, 0.0, 35.0))
    inner = centered_box(72.0, 44.0, 66.0, (0.0, 0.0, 37.0))
    shell = outer.cut(inner)
    shell = shell.cut(centered_box(70.0, 8.0, 58.0, (0.0, -25.0, 38.0)))
    for x in (-30.0, 30.0):
        shell = shell.cut(cylinder_y(P.m3_clearance, 12.0, (x, -23.0, 60.0)))
    for x in (-30.0, 30.0):
        for y in (-18.0, 18.0):
            shell = shell.cut(cylinder_z(P.m3_clearance, 10.0, (x, y, 2.0)))
    return shell


def make_control_lid() -> cq.Workplane:
    lid = centered_box(76.0, 4.0, 66.0, (0.0, 0.0, 33.0))
    for x in (-30.0, 30.0):
        lid = lid.cut(cylinder_y(P.m3_clearance, 8.0, (x, 0.0, 56.0)))
    return lid


def make_estop_pedestal() -> cq.Workplane:
    foot = centered_box(30.0, 30.0, 4.0, (0.0, 0.0, 2.0))
    post = centered_box(12.0, 12.0, 84.0, (0.0, 0.0, 44.0))
    head = centered_box(34.0, 30.0, 24.0, (0.0, 0.0, 92.0))
    structure = fuse([foot, post, head])
    structure = structure.cut(cylinder_y(22.4, 40.0, (0.0, 0.0, 94.0)))
    for x in (-10.0, 10.0):
        for y in (-10.0, 10.0):
            structure = structure.cut(cylinder_z(P.m4_clearance, 10.0, (x, y, 2.0)))
    return structure


def make_estop_button_envelope() -> cq.Workplane:
    stem = cylinder_y(22.0, 8.0, (0.0, -19.0, 94.0))
    mushroom = cylinder_y(32.0, 14.0, (0.0, -29.0, 94.0))
    return fuse([stem, mushroom])


def make_foundation_panel(
    m4_anchor_positions: Iterable[tuple[float, float]] = (),
    m3_anchor_positions: Iterable[tuple[float, float]] = (),
) -> cq.Workplane:
    panel = centered_box(
        P.foundation_panel_length,
        P.foundation_panel_width,
        P.foundation_thickness,
        (P.foundation_panel_length / 2.0, 0.0, -P.foundation_thickness / 2.0),
    )
    for x, y in (
        (10.0, 0.0),
        (P.foundation_panel_length - 10.0, 0.0),
        (P.foundation_panel_length / 2.0, -P.foundation_panel_width / 2.0 + 10.0),
        (P.foundation_panel_length / 2.0, P.foundation_panel_width / 2.0 - 10.0),
    ):
        panel = panel.cut(
            cylinder_z(P.m4_clearance, P.foundation_thickness + 4.0, (x, y, -3.0))
        )
    for x, y in m4_anchor_positions:
        panel = panel.cut(
            cylinder_z(
                P.heatset_m4_pilot,
                P.foundation_thickness + 2.0,
                (x, y, -P.foundation_thickness / 2.0),
            )
        )
    for x, y in m3_anchor_positions:
        panel = panel.cut(
            cylinder_z(
                P.heatset_m3_pilot,
                P.foundation_thickness + 2.0,
                (x, y, -P.foundation_thickness / 2.0),
            )
        )
    return panel


def make_foundation_joiner_plate() -> cq.Workplane:
    plate = centered_box(
        32.0,
        12.0,
        P.foundation_joiner_thickness,
        (0.0, 0.0, P.foundation_joiner_thickness / 2.0),
    )
    for x in (-10.0, 10.0):
        plate = plate.cut(
            cylinder_z(
                P.heatset_m4_pilot,
                P.foundation_joiner_thickness + 4.0,
                (x, 0.0, P.foundation_joiner_thickness / 2.0),
            )
        )
    return plate


def make_heatset_insert_m4_envelope() -> cq.Workplane:
    insert = cylinder_z(5.4, 5.5, (0.0, 0.0, 0.0))
    return insert.cut(cylinder_z(3.8, 7.0, (0.0, 0.0, 0.0)))


def make_heatset_insert_m3_envelope() -> cq.Workplane:
    insert = cylinder_z(4.0, 5.5, (0.0, 0.0, 0.0))
    return insert.cut(cylinder_z(2.8, 7.0, (0.0, 0.0, 0.0)))


def assembly_standard(length: float, name: str, with_input_nose: bool = False) -> cq.Assembly:
    asm = cq.Assembly(name=name)
    asm.add(make_standard_frame(length), name="frame", color=cq.Color(0.18, 0.22, 0.28))
    asm.add(make_deck(length), name="belt_support_deck", color=cq.Color(0.64, 0.66, 0.68))
    asm.add(make_belt_loop(length), name="continuous_transport_belt", color=cq.Color(0.18, 0.58, 0.72))
    for index, x in enumerate((8.0, length - 8.0), start=1):
        asm.add(
            make_conveyor_drum().translate((x, 0.0, 76.4)),
            name=f"printed_belt_drum_{index}",
            color=cq.Color(0.72, 0.74, 0.76),
        )
        asm.add(
            make_drum_shaft(P.outer_frame_width + 8.0).translate((x, 0.0, 76.4)),
            name=f"steel_shaft_D4_{index}",
            color=cq.Color(0.48, 0.50, 0.54),
        )
        for side in (-1.0, 1.0):
            asm.add(
                make_bearing_624().translate(
                    (x, side * (P.outer_frame_width / 2.0 - 3.0), 76.4)
                ),
                name=f"bearing_624_drum_{index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.48, 0.50, 0.54),
            )
    if with_input_nose:
        asm.add(make_input_nose(), name="input_nose", color=cq.Color(0.70, 0.72, 0.75))
    drive_x = length - 34.0
    asm.add(
        make_drive_bracket().translate((drive_x, -55.0, 0.0)),
        name="drive_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_gearmotor_envelope().translate((drive_x, -55.0, 20.0)),
        name="gearmotor_envelope",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    asm.add(
        make_drive_belt_guard(length),
        name="drive_transmission_guard",
        color=cq.Color(0.92, 0.62, 0.12),
    )
    add_vertical_m3_fasteners(
        asm,
        length=length,
        clear_width=P.belt_clear_width,
        prefix="deck",
    )
    add_foundation_m3_screws(
        asm,
        ((drive_x - 12.0, -60.0), (drive_x + 12.0, -60.0)),
        prefix="drive_bracket",
    )
    add_foundation_m4_screws(
        asm,
        (
            (20.0, -P.outer_frame_width / 2.0 + 8.0),
            (20.0, P.outer_frame_width / 2.0 - 8.0),
            (length - 20.0, -P.outer_frame_width / 2.0 + 8.0),
            (length - 20.0, P.outer_frame_width / 2.0 - 8.0),
        ),
        prefix="frame_feet",
    )
    return asm


VENDOR_CACHE: dict[str, cq.Workplane] = {}


def vendor_part(filename: str) -> cq.Workplane:
    if filename not in VENDOR_CACHE:
        path = ROOT / "vendor" / filename
        if not path.exists():
            raise FileNotFoundError(path)
        VENDOR_CACHE[filename] = importers.importStep(str(path))
    return VENDOR_CACHE[filename]


def make_flow_arrow(length: float = 34.0, width: float = 22.0) -> cq.Workplane:
    shaft = centered_box(length * 0.58, width * 0.34, 0.8, (length * 0.29, 0.0, 82.4))
    head = (
        cq.Workplane("XY")
        .polyline(
            [
                (length * 0.58, -width / 2.0),
                (length, 0.0),
                (length * 0.58, width / 2.0),
            ]
        )
        .close()
        .extrude(0.8)
        .translate((0.0, 0.0, 82.0))
    )
    return fuse([shaft, head])


def make_engraved_label(text: str, width: float) -> cq.Workplane:
    height = 16.0
    plaque = centered_box(width, 2.4, height, (width / 2.0, 0.0, height / 2.0))
    font_size = min(9.0, max(5.0, 0.82 * width / max(len(text), 1)))
    engraving = (
        cq.Workplane("XZ")
        .text(text, font_size, 2.0, combine=False)
        .translate((width / 2.0, 1.3, height / 2.0))
    )
    return plaque.cut(engraving)


def make_secondary_frame(length: float, outer_width: float) -> cq.Workplane:
    rail_y = outer_width / 2.0 - 3.0
    parts = [
        centered_box(length, 6.0, 16.0, (length / 2.0, rail_y, 70.0)),
        centered_box(length, 6.0, 16.0, (length / 2.0, -rail_y, 70.0)),
        centered_box(6.0, outer_width, 16.0, (3.0, 0.0, 70.0)),
        centered_box(6.0, outer_width, 16.0, (length - 3.0, 0.0, 70.0)),
    ]
    for x in (18.0, length - 18.0):
        parts.append(centered_box(8.0, outer_width - 12.0, 6.0, (x, 0.0, 61.0)))
        for side in (-1.0, 1.0):
            y = side * (outer_width / 2.0 - 8.0)
            parts.append(centered_box(8.0, 8.0, 58.0, (x, y, 31.0)))
            parts.append(centered_box(16.0, 16.0, 4.0, (x, y, 2.0)))
    for x in (8.0, length - 8.0):
        for side in (-1.0, 1.0):
            parts.append(
                centered_box(
                    18.0,
                    8.0,
                    20.0,
                    (x, side * rail_y, 76.4),
                )
            )
    frame = fuse(parts)
    for x in (3.0, length - 3.0):
        for y in (-outer_width / 2.0 + 15.0, outer_width / 2.0 - 15.0):
            frame = frame.cut(cylinder_x(P.m3_clearance, 10.0, (x, y, 70.0)))
    for x in (8.0, length - 8.0):
        frame = frame.cut(cylinder_y(13.4, outer_width + 12.0, (x, 0.0, 76.4)))
    for x in (18.0, length - 18.0):
        for side in (-1.0, 1.0):
            y = side * (outer_width / 2.0 - 8.0)
            frame = frame.cut(cylinder_z(P.m4_clearance, 10.0, (x, y, 2.0)))
    return frame


def make_secondary_deck(
    length: float,
    clear_width: float,
    *,
    exit_width: float | None = None,
) -> cq.Workplane:
    deck = centered_box(length - 28.0, clear_width, 2.4, (length / 2.0, 0.0, 79.4))
    exit_w = clear_width if exit_width is None else exit_width
    left = (
        cq.Workplane("XY")
        .polyline(
            [
                (7.0, clear_width / 2.0 + 1.5),
                (length - 7.0, exit_w / 2.0 + 1.5),
                (length - 7.0, exit_w / 2.0 - 1.5),
                (7.0, clear_width / 2.0 - 1.5),
            ]
        )
        .close()
        .extrude(18.0)
        .translate((0.0, 0.0, 80.0))
    )
    right = left.mirror("XZ")
    result = fuse([deck, left, right])
    for x in (12.0, length - 12.0):
        for y in (-clear_width / 2.0 + 7.0, clear_width / 2.0 - 7.0):
            result = result.cut(cylinder_z(P.m3_clearance, 8.0, (x, y, 79.4)))
    return result


def make_secondary_belt_loop(length: float, clear_width: float) -> cq.Workplane:
    upper = centered_box(length - 16.0, clear_width, 1.2, (length / 2.0, 0.0, 81.4))
    lower = centered_box(length - 16.0, clear_width, 1.2, (length / 2.0, 0.0, 71.4))
    return compound(
        [
            upper,
            lower,
            cylinder_y(11.2, clear_width, (8.0, 0.0, 76.4)),
            cylinder_y(11.2, clear_width, (length - 8.0, 0.0, 76.4)),
        ]
    )


def make_secondary_drum(clear_width: float, outer_width: float) -> cq.Workplane:
    drum = cylinder_y(10.0, clear_width + 4.0, (0.0, 0.0, 0.0))
    return drum.cut(
        cylinder_y(4.2, clear_width + 8.0, (0.0, 0.0, 0.0))
    )


def make_secondary_drive_guard(length: float, motor_y: float) -> cq.Workplane:
    start = (length - 34.0, 20.0)
    end = (length - 8.0, 76.4)
    dx = end[0] - start[0]
    dz = end[1] - start[1]
    center = ((start[0] + end[0]) / 2.0, motor_y, (start[1] + end[1]) / 2.0)
    angle = -math.degrees(math.atan2(dz, dx))
    guard = centered_box(math.hypot(dx, dz), 10.0, 16.0, center)
    guard = guard.rotate(
        center,
        (center[0], center[1] + 1.0, center[2]),
        angle,
    )
    outer = fuse(
        [
            guard,
            cylinder_y(14.0, 10.0, (start[0], motor_y, start[1])),
            cylinder_y(14.0, 10.0, (end[0], motor_y, end[1])),
        ]
    )
    inner_guard = centered_box(
        max(4.0, math.hypot(dx, dz) - 4.0),
        14.0,
        10.0,
        center,
    ).rotate(
        center,
        (center[0], center[1] + 1.0, center[2]),
        angle,
    )
    inner = fuse(
        [
            inner_guard,
            cylinder_y(10.0, 14.0, (start[0], motor_y, start[1])),
            cylinder_y(10.0, 14.0, (end[0], motor_y, end[1])),
        ]
    )
    return outer.cut(inner)


def make_branch_transfer_bridge(clear_width: float) -> cq.Workplane:
    length = P.side_path_length
    deck = centered_box(length, clear_width, 2.4, (length / 2.0, 0.0, 80.8))
    rails = [
        centered_box(length, 3.0, 20.0, (length / 2.0, clear_width / 2.0 + 1.5, 91.0)),
        centered_box(length, 3.0, 20.0, (length / 2.0, -clear_width / 2.0 - 1.5, 91.0)),
    ]
    bridge = fuse([deck] + rails)
    for x in (12.0, length - 12.0):
        for y in (-clear_width / 2.0 + 7.0, clear_width / 2.0 - 7.0):
            bridge = bridge.cut(cylinder_z(P.m3_clearance, 8.0, (x, y, 80.8)))
    return bridge


def make_secondary_transfer_plate(clear_width: float) -> cq.Workplane:
    plate = centered_box(
        P.transfer_plate_length,
        clear_width,
        2.4,
        (0.0, 0.0, 80.8),
    )
    for y in (-clear_width / 2.0 + 7.0, clear_width / 2.0 - 7.0):
        plate = plate.cut(cylinder_z(P.m3_clearance, 8.0, (0.0, y, 80.8)))
    return plate


def add_secondary_transfer_with_hardware(
    asm: cq.Assembly,
    boundary_x: float,
    clear_width: float,
    *,
    prefix: str,
) -> None:
    asm.add(
        make_secondary_transfer_plate(clear_width).translate((boundary_x, 0.0, 0.0)),
        name=f"{prefix}_transfer_plate",
        color=cq.Color(0.72, 0.74, 0.76),
    )
    for index, y in enumerate(
        (-clear_width / 2.0 + 7.0, clear_width / 2.0 - 7.0),
        start=1,
    ):
        asm.add(
            vendor_part("ISO4762_M3x12.step").translate((boundary_x, y, 83.0)),
            name=f"{prefix}_M3x12_{index}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
        asm.add(
            vendor_part("din125_flat_washer_m3.step").translate((boundary_x, y, 68.0)),
            name=f"{prefix}_washer_M3_{index}",
            color=cq.Color(0.74, 0.75, 0.78),
        )
        asm.add(
            vendor_part("nyloc_nut_m3.step").translate((boundary_x, y, 64.1)),
            name=f"{prefix}_nyloc_M3_{index}",
            color=cq.Color(0.58, 0.60, 0.63),
        )


def add_vertical_m3_fasteners(
    asm: cq.Assembly,
    *,
    length: float,
    clear_width: float,
    prefix: str,
) -> None:
    screw = vendor_part("ISO4762_M3x12.step")
    washer = vendor_part("din125_flat_washer_m3.step")
    nut = vendor_part("nyloc_nut_m3.step")
    index = 0
    for x in (12.0, length - 12.0):
        for y in (-clear_width / 2.0 + 7.0, clear_width / 2.0 - 7.0):
            index += 1
            asm.add(
                screw.translate((x, y, 83.0)),
                name=f"{prefix}_M3x12_{index:02d}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            asm.add(
                washer.translate((x, y, 68.0)),
                name=f"{prefix}_washer_M3_{index:02d}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            asm.add(
                nut.translate((x, y, 64.1)),
                name=f"{prefix}_nyloc_M3_{index:02d}",
                color=cq.Color(0.58, 0.60, 0.63),
            )


def add_foundation_m3_screws(
    asm: cq.Assembly,
    positions: Iterable[tuple[float, float]],
    *,
    prefix: str,
) -> None:
    screw = vendor_part("ISO4762_M3x12.step")
    for index, (x, y) in enumerate(positions, start=1):
        asm.add(
            screw.translate((x, y, 6.0)),
            name=f"{prefix}_foundation_M3x12_{index:02d}",
            color=cq.Color(0.66, 0.68, 0.72),
        )


def add_foundation_m4_screws(
    asm: cq.Assembly,
    positions: Iterable[tuple[float, float]],
    *,
    prefix: str,
) -> None:
    screw = vendor_part("iso4762_socket_head_cap_screw_m4x12.step")
    for index, (x, y) in enumerate(positions, start=1):
        asm.add(
            screw.translate((x, y, 6.0)),
            name=f"{prefix}_foundation_M4x12_{index:02d}",
            color=cq.Color(0.66, 0.68, 0.72),
        )


def add_frame_joint_m3(
    asm: cq.Assembly,
    boundary_x: float,
    half_width: float,
    *,
    prefix: str,
) -> None:
    screw = vendor_part("ISO4762_M3x12.step").rotate(
        (0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        -90.0,
    )
    washer = vendor_part("din125_flat_washer_m3.step").rotate(
        (0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        -90.0,
    )
    nut = vendor_part("nyloc_nut_m3.step").rotate(
        (0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        -90.0,
    )
    for index, y in enumerate((-half_width, half_width), start=1):
        asm.add(
            screw.translate((boundary_x - 5.0, y, 70.0)),
            name=f"{prefix}_frame_M3x12_{index:02d}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
        asm.add(
            washer.translate((boundary_x + 8.0, y, 70.0)),
            name=f"{prefix}_frame_washer_M3_{index:02d}",
            color=cq.Color(0.74, 0.75, 0.78),
        )
        asm.add(
            nut.translate((boundary_x + 8.5, y, 70.0)),
            name=f"{prefix}_frame_nyloc_M3_{index:02d}",
            color=cq.Color(0.58, 0.60, 0.63),
        )


def make_centering_wheel() -> cq.Workplane:
    wheel = cylinder_z(22.0, 8.0, (0.0, 0.0, 0.0))
    hub = cylinder_z(8.0, 12.0, (0.0, 0.0, 0.0))
    bore = cylinder_z(P.m4_clearance, 16.0, (0.0, 0.0, 0.0))
    return fuse([wheel, hub]).cut(bore)


def make_repack_arch(kind: str, clear_width: float) -> cq.Workplane:
    length = P.branch_repack_length
    y = clear_width / 2.0 + 13.0
    column_h = P.repack_arch_height
    column_top = 82.0 + column_h
    column_from_foundation_h = column_top - 4.0
    column_from_foundation_z = 4.0 + column_from_foundation_h / 2.0
    parts = []
    for x in (42.0, length - 42.0):
        parts.extend(
            [
                centered_box(10.0, 10.0, column_from_foundation_h, (x, y, column_from_foundation_z)),
                centered_box(10.0, 10.0, column_from_foundation_h, (x, -y, column_from_foundation_z)),
                centered_box(10.0, 2.0 * y + 10.0, 10.0, (x, 0.0, column_top)),
                centered_box(22.0, 22.0, 4.0, (x, y, 2.0)),
                centered_box(22.0, 22.0, 4.0, (x, -y, 2.0)),
            ]
        )
    parts.append(
        centered_box(
            length - 74.0,
            10.0,
            10.0,
            (length / 2.0, 0.0, column_top - 3.0),
        )
    )
    if kind == "D":
        parts.extend(
            [
                cylinder_y(28.0, clear_width + 30.0, (length / 2.0, 0.0, 82.0 + column_h - 17.0)),
                cylinder_y(6.0, clear_width + 42.0, (length / 2.0, 0.0, 82.0 + column_h - 17.0)),
                centered_box(36.0, 12.0, 16.0, (length / 2.0, y + 5.0, 82.0 + column_h - 17.0)),
            ]
        )
    else:
        parts.extend(
            [
                cylinder_y(20.0, clear_width + 6.0, (length / 2.0, 0.0, 118.0)),
                centered_box(46.0, clear_width + 30.0, 6.0, (length / 2.0, 0.0, 145.0)),
                centered_box(34.0, 18.0, 20.0, (length / 2.0, y + 8.0, 145.0)),
                centered_box(10.0, 10.0, 16.0, (length / 2.0, 0.0, 135.0)),
                centered_box(10.0, 10.0, 20.0, (length / 2.0, 0.0, 157.0)),
            ]
        )
    arch = fuse(parts)
    for x in (42.0, length - 42.0):
        for side_y in (-y, y):
            arch = arch.cut(cylinder_z(P.m3_clearance, 12.0, (x, side_y, 2.0)))
    return arch


def secondary_conveyor_assembly(
    length: float,
    clear_width: float,
    outer_width: float,
    name: str,
    *,
    exit_width: float | None = None,
    flow_color: cq.Color | None = None,
) -> cq.Assembly:
    asm = cq.Assembly(name=name)
    asm.add(make_secondary_frame(length, outer_width), name="supported_frame", color=cq.Color(0.18, 0.22, 0.28))
    asm.add(
        make_secondary_deck(length, clear_width, exit_width=exit_width),
        name="transport_deck",
        color=cq.Color(0.64, 0.66, 0.68),
    )
    asm.add(
        make_secondary_belt_loop(length, clear_width),
        name="powered_belt_loop",
        color=cq.Color(0.18, 0.58, 0.72),
    )
    for index, x in enumerate((8.0, length - 8.0), start=1):
        asm.add(
            make_secondary_drum(clear_width, outer_width).translate((x, 0.0, 76.4)),
            name=f"printed_belt_drum_{index}",
            color=cq.Color(0.72, 0.74, 0.76),
        )
        asm.add(
            make_drum_shaft(outer_width + 8.0).translate((x, 0.0, 76.4)),
            name=f"steel_shaft_D4_{index}",
            color=cq.Color(0.48, 0.50, 0.54),
        )
        for side in (-1.0, 1.0):
            asm.add(
                make_bearing_624().translate(
                    (x, side * (outer_width / 2.0 - 3.0), 76.4)
                ),
                name=f"bearing_624_drum_{index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.48, 0.50, 0.54),
            )
    motor_y = -(outer_width / 2.0 + 8.0)
    asm.add(
        make_drive_bracket().translate((length - 34.0, motor_y, 0.0)),
        name="drive_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_gearmotor_envelope().translate((length - 34.0, motor_y, 20.0)),
        name="gearmotor_6_12V",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    asm.add(
        make_secondary_drive_guard(length, motor_y),
        name="drive_transmission_guard",
        color=cq.Color(0.92, 0.62, 0.12),
    )
    arrow_x = max(18.0, length / 2.0 - 17.0)
    asm.add(
        make_flow_arrow().translate((arrow_x, 0.0, 0.0)),
        name="belt_motion_vector_positive_X",
        color=flow_color or cq.Color(0.96, 0.84, 0.12),
    )
    add_vertical_m3_fasteners(
        asm,
        length=length,
        clear_width=clear_width,
        prefix="deck",
    )
    add_foundation_m3_screws(
        asm,
        (
            (length - 46.0, motor_y - 5.0),
            (length - 22.0, motor_y - 5.0),
        ),
        prefix="drive_bracket",
    )
    add_foundation_m4_screws(
        asm,
        (
            (18.0, -outer_width / 2.0 + 8.0),
            (18.0, outer_width / 2.0 - 8.0),
            (length - 18.0, -outer_width / 2.0 + 8.0),
            (length - 18.0, outer_width / 2.0 - 8.0),
        ),
        prefix="frame_feet",
    )
    return asm


def make_secondary_branch(kind: str) -> cq.Assembly:
    if kind not in {"C", "D"}:
        raise ValueError(kind)
    clear_width = P.c_branch_clear_width if kind == "C" else P.d_branch_clear_width
    outer_width = P.c_branch_outer_width if kind == "C" else P.d_branch_outer_width
    centered_width = (
        P.c_branch_centered_width if kind == "C" else P.d_branch_centered_width
    )
    accent = cq.Color(0.92, 0.34, 0.18) if kind == "C" else cq.Color(0.58, 0.36, 0.88)
    asm = cq.Assembly(name=f"RH3D-ASM-0{6 if kind == 'C' else 7}0")
    asm.add(
        make_engraved_label(
            f"{kind} POWERED / CENTER / REPACK",
            150.0,
        ).translate((P.side_path_length + 18.0, outer_width / 2.0, 78.0)),
        name=f"{kind}_functional_label",
        color=accent,
    )
    asm.add(
        make_branch_transfer_bridge(clear_width),
        name=f"{kind}_transfer_bridge_from_divert",
        color=accent,
    )
    add_vertical_m3_fasteners(
        asm,
        length=P.side_path_length,
        clear_width=clear_width,
        prefix=f"{kind}_transfer",
    )
    x = P.side_path_length
    takeaway = secondary_conveyor_assembly(
        P.branch_takeaway_length,
        clear_width,
        outer_width,
        f"{kind}_powered_takeaway",
        flow_color=accent,
    )
    asm.add(takeaway, name=f"{kind}_powered_takeaway", loc=cq.Location(cq.Vector(x, 0.0, 0.0)))
    x += P.branch_takeaway_length
    centering = secondary_conveyor_assembly(
        P.branch_centering_length,
        clear_width,
        outer_width,
        f"{kind}_powered_centering",
        exit_width=centered_width,
        flow_color=accent,
    )
    wheel_y = centered_width / 2.0 + 11.5
    for wheel_index, wheel_x in enumerate((54.0, 106.0), start=1):
        for wheel_side in (-1.0, 1.0):
            centering.add(
                make_centering_wheel().translate((wheel_x, wheel_side * wheel_y, 92.0)),
                name=f"centering_wheel_{wheel_index}_{'L' if wheel_side > 0 else 'R'}",
                color=cq.Color(0.14, 0.66, 0.42),
            )
            centering.add(
                vendor_part("iso4762_socket_head_cap_screw_m4x25.step").translate(
                    (wheel_x, wheel_side * wheel_y, 98.0)
                ),
                name=f"centering_axle_M4x25_{wheel_index}_{'L' if wheel_side > 0 else 'R'}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            centering.add(
                vendor_part("flat_washer_normal_m4_simple.step").translate(
                    (wheel_x, wheel_side * wheel_y, 72.5)
                ),
                name=f"centering_washer_M4_{wheel_index}_{'L' if wheel_side > 0 else 'R'}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            centering.add(
                vendor_part("nylon_locknut_m4_simple.step").translate(
                    (wheel_x, wheel_side * wheel_y, 69.3)
                ),
                name=f"centering_nyloc_M4_{wheel_index}_{'L' if wheel_side > 0 else 'R'}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
    asm.add(centering, name=f"{kind}_powered_centering", loc=cq.Location(cq.Vector(x, 0.0, 0.0)))
    x += P.branch_centering_length
    repack = secondary_conveyor_assembly(
        P.branch_repack_length,
        centered_width,
        outer_width,
        f"{kind}_repack_transport",
        flow_color=accent,
    )
    repack.add(make_repack_arch(kind, clear_width), name=f"{kind}_repack_machine", color=accent)
    arch_y = clear_width / 2.0 + 13.0
    add_foundation_m3_screws(
        repack,
        (
            (42.0, -arch_y),
            (42.0, arch_y),
            (P.branch_repack_length - 42.0, -arch_y),
            (P.branch_repack_length - 42.0, arch_y),
        ),
        prefix=f"{kind}_repack_arch",
    )
    asm.add(repack, name=f"{kind}_repack_cell", loc=cq.Location(cq.Vector(x, 0.0, 0.0)))
    x += P.branch_repack_length
    outfeed = secondary_conveyor_assembly(
        P.branch_outfeed_length,
        centered_width,
        outer_width,
        f"{kind}_powered_outfeed",
        flow_color=accent,
    )
    asm.add(outfeed, name=f"{kind}_powered_outfeed", loc=cq.Location(cq.Vector(x, 0.0, 0.0)))
    junctions = (
        (
            P.side_path_length + P.branch_takeaway_length,
            clear_width,
        ),
        (
            P.side_path_length + P.branch_takeaway_length + P.branch_centering_length,
            centered_width,
        ),
        (
            P.side_path_length
            + P.branch_takeaway_length
            + P.branch_centering_length
            + P.branch_repack_length,
            centered_width,
        ),
    )
    for index, (boundary, bridge_width) in enumerate(junctions, start=1):
        add_secondary_transfer_with_hardware(
            asm,
            boundary,
            bridge_width,
            prefix=f"{kind}_junction_{index}",
        )
        add_frame_joint_m3(
            asm,
            boundary,
            outer_width / 2.0 - 15.0,
            prefix=f"{kind}_junction_{index}",
        )
    return asm


def make_external_roof_segment() -> cq.Workplane:
    segment_length = P.external_sorter_interface_length / 2.0
    roof_parts = [
        centered_box(segment_length - 14.0, 10.0, 6.0, (segment_length / 2.0, 74.0, 3.0)),
        centered_box(segment_length - 14.0, 10.0, 6.0, (segment_length / 2.0, -74.0, 3.0)),
    ]
    for local_x in (18.0, 64.0, 110.0, 156.0):
        roof_parts.append(centered_box(8.0, 158.0, 6.0, (local_x, 0.0, 3.0)))
    return fuse(roof_parts)


def make_external_sorter_column() -> cq.Workplane:
    column = centered_box(
        12.0,
        12.0,
        P.external_sorter_height,
        (0.0, 0.0, P.external_sorter_height / 2.0),
    )
    foot = centered_box(24.0, 24.0, 4.0, (0.0, 0.0, 2.0))
    result = fuse([column, foot])
    for x in (-8.0, 8.0):
        result = result.cut(cylinder_z(P.m4_clearance, 10.0, (x, 0.0, 2.0)))
    return result


def make_external_portal_beam() -> cq.Workplane:
    beam = centered_box(12.0, P.external_sorter_width, 12.0, (0.0, 0.0, 6.0))
    side_y = P.external_sorter_width / 2.0 - 6.0
    for y in (-side_y, side_y):
        beam = beam.cut(cylinder_z(P.m3_clearance, 18.0, (0.0, y, 6.0)))
    return beam


def make_cable_tray_segment() -> cq.Workplane:
    segment = centered_box(200.0, 12.0, 8.0, (100.0, 0.0, 4.0))
    for x in (20.0, 180.0):
        segment = segment.cut(cylinder_z(P.m3_clearance, 12.0, (x, 0.0, 4.0)))
    return segment


def make_external_sorter_interface() -> cq.Assembly:
    length = P.external_sorter_interface_length
    segment_length = length / 2.0
    asm = cq.Assembly(name="RH3D-ASM-090")
    for index, offset in enumerate((0.0, segment_length), start=1):
        asm.add(
            assembly_standard(segment_length, f"RH3D-ASM-090-segment-{index}"),
            name=f"external_infeed_conveyor_segment_{index}",
            loc=cq.Location(cq.Vector(offset, 0.0, 0.0)),
        )
    asm.add(
        make_transfer_plate().translate((segment_length, 0.0, 0.0)),
        name="external_sorter_segment_transfer_bridge",
        color=cq.Color(0.72, 0.74, 0.76),
    )
    for index, y in enumerate((-25.0, 25.0), start=1):
        asm.add(
            vendor_part("ISO4762_M3x12.step").translate((segment_length, y, 83.0)),
            name=f"external_segment_bridge_M3x12_{index}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
        asm.add(
            vendor_part("din125_flat_washer_m3.step").translate((segment_length, y, 68.0)),
            name=f"external_segment_bridge_washer_M3_{index}",
            color=cq.Color(0.74, 0.75, 0.78),
        )
        asm.add(
            vendor_part("nyloc_nut_m3.step").translate((segment_length, y, 64.1)),
            name=f"external_segment_bridge_nyloc_M3_{index}",
            color=cq.Color(0.58, 0.60, 0.63),
        )
    add_frame_joint_m3(
        asm,
        segment_length,
        32.0,
        prefix="external_segment_joint",
    )
    side_y = P.external_sorter_width / 2.0 - 6.0
    for x in (10.0, length / 2.0, length - 10.0):
        for side in (-1.0, 1.0):
            asm.add(
                make_external_sorter_column().translate((x, side * side_y, 0.0)),
                name=f"external_sorter_column_{int(x)}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.10, 0.30, 0.58),
            )
        asm.add(
            make_external_portal_beam().translate(
                (x, 0.0, P.external_sorter_height - 12.0)
            ),
            name=f"external_sorter_portal_{int(x)}",
            color=cq.Color(0.10, 0.30, 0.58),
        )
        add_foundation_m4_screws(
            asm,
            (
                (x - 8.0, -side_y),
                (x + 8.0, -side_y),
                (x - 8.0, side_y),
                (x + 8.0, side_y),
            ),
            prefix=f"external_column_{int(x)}",
        )
        for index, y in enumerate((-side_y, side_y), start=1):
            asm.add(
                vendor_part("ISO4762_M3x12.step").translate(
                    (x, y, P.external_sorter_height + 3.0)
                ),
                name=f"external_portal_{int(x)}_M3x12_{index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
    for segment_index, offset in enumerate((0.0, segment_length), start=1):
        asm.add(
            make_external_roof_segment().translate(
                (offset, 0.0, P.external_sorter_height - 6.0)
            ),
            name=f"ROBOZON_TRACK_2_open_guard_roof_{segment_index}",
            color=cq.Color(0.12, 0.38, 0.70),
        )
        asm.add(
            centered_box(
                segment_length - 18.0,
                6.0,
                54.0,
                (offset + segment_length / 2.0, side_y, 118.0),
            ),
            name=f"external_sorter_interface_panel_{segment_index}",
            color=cq.Color(0.16, 0.48, 0.78),
        )
    asm.add(
        make_engraved_label("ROBOZON / TRACK 2", 170.0).translate((15.0, side_y + 4.2, 126.0)),
        name="ROBOZON_TRACK_2_label",
        color=cq.Color(0.94, 0.72, 0.12),
    )
    asm.add(
        make_engraved_label("400 DIRECTIONS", 150.0).translate((25.0, side_y + 4.2, 104.0)),
        name="external_400_directions_label",
        color=cq.Color(0.94, 0.72, 0.12),
    )
    asm.add(
        make_engraved_label("EXTERNAL TRACK 2 BOUNDARY", 180.0).translate((210.0, side_y + 4.2, 114.0)),
        name="external_scope_boundary_label",
        color=cq.Color(0.94, 0.72, 0.12),
    )
    return asm


def tile_anchor_schedule(
    anchor_positions: Iterable[tuple[float, float]],
) -> dict[tuple[int, int], tuple[tuple[float, float], ...]]:
    schedule: dict[tuple[int, int], list[tuple[float, float]]] = {
        (ix, iy): []
        for ix in range(P.foundation_tiles_x)
        for iy in range(P.foundation_tiles_y)
    }
    board_y_min = (
        P.foundation_y_offset
        - P.foundation_tiles_y * P.foundation_panel_width / 2.0
    )
    for global_x, global_y in anchor_positions:
        ix = math.floor(global_x / P.foundation_panel_length)
        iy = math.floor((global_y - board_y_min) / P.foundation_panel_width)
        if not (0 <= ix < P.foundation_tiles_x and 0 <= iy < P.foundation_tiles_y):
            raise RuntimeError(
                f"Foundation anchor outside tiled board: ({global_x:.3f}, {global_y:.3f})"
            )
        row_y = (
            (iy - (P.foundation_tiles_y - 1) / 2.0) * P.foundation_panel_width
            + P.foundation_y_offset
        )
        local = (
            round(global_x - ix * P.foundation_panel_length, 4),
            round(global_y - row_y, 4),
        )
        schedule[(ix, iy)].append(local)
    return {
        key: tuple(sorted(values))
        for key, values in schedule.items()
    }


def make_foundation_assembly(
    m4_anchor_positions: Iterable[tuple[float, float]] = (),
    m3_anchor_positions: Iterable[tuple[float, float]] = (),
) -> cq.Assembly:
    m4_anchors = tuple(m4_anchor_positions)
    m3_anchors = tuple(m3_anchor_positions)
    m4_tiles = tile_anchor_schedule(m4_anchors)
    m3_tiles = tile_anchor_schedule(m3_anchors)
    foundation = cq.Assembly(name="RH3D-ASM-005")
    for ix in range(P.foundation_tiles_x):
        for iy in range(P.foundation_tiles_y):
            y = (
                (iy - (P.foundation_tiles_y - 1) / 2.0) * P.foundation_panel_width
                + P.foundation_y_offset
            )
            foundation.add(
                make_foundation_panel(
                    m4_tiles[(ix, iy)],
                    m3_tiles[(ix, iy)],
                ).translate((ix * P.foundation_panel_length, y, 0.0)),
                name=f"baseboard_tile_X{ix + 1:02d}_Y{iy + 1:02d}",
                color=cq.Color(0.56, 0.40, 0.24),
            )
    foundation_screw = vendor_part("iso4762_socket_head_cap_screw_m4x12.step")
    insert = make_heatset_insert_m4_envelope()
    joiner_z = -(P.foundation_thickness + P.foundation_joiner_thickness)
    insert_z = -P.foundation_thickness - P.foundation_joiner_thickness / 2.0
    joint_index = 0
    for ix in range(P.foundation_tiles_x - 1):
        boundary_x = (ix + 1) * P.foundation_panel_length
        for iy in range(P.foundation_tiles_y):
            row_y = (
                (iy - (P.foundation_tiles_y - 1) / 2.0)
                * P.foundation_panel_width
                + P.foundation_y_offset
            )
            joint_index += 1
            foundation.add(
                make_foundation_joiner_plate().translate((boundary_x, row_y, joiner_z)),
                name=f"foundation_joiner_X_{joint_index:03d}",
                color=cq.Color(0.20, 0.26, 0.32),
            )
            for fastener_index, px in enumerate(
                (boundary_x - 10.0, boundary_x + 10.0),
                start=1,
            ):
                foundation.add(
                    foundation_screw.translate((px, row_y, 0.0)),
                    name=f"foundation_joiner_X_{joint_index:03d}_M4x12_{fastener_index}",
                    color=cq.Color(0.66, 0.68, 0.72),
                )
                foundation.add(
                    insert.translate((px, row_y, insert_z)),
                    name=f"foundation_joiner_X_{joint_index:03d}_heatset_M4_{fastener_index}",
                    color=cq.Color(0.72, 0.46, 0.18),
                )
    for iy in range(P.foundation_tiles_y - 1):
        boundary_y = (
            (iy - (P.foundation_tiles_y - 2) / 2.0)
            * P.foundation_panel_width
            + P.foundation_y_offset
        )
        for ix in range(P.foundation_tiles_x):
            column_x = ix * P.foundation_panel_length + P.foundation_panel_length / 2.0
            joint_index += 1
            foundation.add(
                rotate_z(
                    make_foundation_joiner_plate(),
                    90.0,
                    (0.0, 0.0, P.foundation_joiner_thickness / 2.0),
                ).translate((column_x, boundary_y, joiner_z)),
                name=f"foundation_joiner_Y_{joint_index:03d}",
                color=cq.Color(0.20, 0.26, 0.32),
            )
            for fastener_index, py in enumerate(
                (boundary_y - 10.0, boundary_y + 10.0),
                start=1,
            ):
                foundation.add(
                    foundation_screw.translate((column_x, py, 0.0)),
                    name=f"foundation_joiner_Y_{joint_index:03d}_M4x12_{fastener_index}",
                    color=cq.Color(0.66, 0.68, 0.72),
                )
                foundation.add(
                    insert.translate((column_x, py, insert_z)),
                    name=f"foundation_joiner_Y_{joint_index:03d}_heatset_M4_{fastener_index}",
                    color=cq.Color(0.72, 0.46, 0.18),
                )
    module_insert_z = -P.foundation_thickness / 2.0
    m4_insert = make_heatset_insert_m4_envelope()
    for index, (x, y) in enumerate(m4_anchors, start=1):
        foundation.add(
            m4_insert.translate((x, y, module_insert_z)),
            name=f"module_anchor_heatset_M4_{index:03d}",
            color=cq.Color(0.72, 0.46, 0.18),
        )
    m3_insert = make_heatset_insert_m3_envelope()
    for index, (x, y) in enumerate(m3_anchors, start=1):
        foundation.add(
            m3_insert.translate((x, y, module_insert_z)),
            name=f"module_anchor_heatset_M3_{index:03d}",
            color=cq.Color(0.72, 0.46, 0.18),
        )
    return foundation


def make_all_assemblies() -> dict[str, cq.Assembly]:
    assemblies: dict[str, cq.Assembly] = {}
    assemblies["RH3D-ASM-005_foundation"] = make_foundation_assembly()

    assemblies["RH3D-ASM-010_input_A"] = assembly_standard(P.input_length, "RH3D-ASM-010", True)

    cv = assembly_standard(P.cv_length, "RH3D-ASM-020")
    for index, x in enumerate((12.0, P.cv_length - 12.0), start=1):
        cv.add(make_cv_arch().translate((x, 0.0, 0.0)), name=f"portal_arch_{index}")
    cv.add(make_cv_top_bridge(), name="portal_top_bridge")
    for index, (x, y) in enumerate(((45.0, -22.0), (95.0, 22.0)), start=1):
        cv.add(
            make_camera_pod().translate((x, y, 140.0)),
            name=f"camera_pod_{index}",
            color=cq.Color(0.10, 0.22, 0.36),
        )
    assemblies["RH3D-ASM-020_cv_portal"] = cv

    buffer_asm = assembly_standard(P.buffer_length, "RH3D-ASM-030")
    buffer_asm.add(
        make_buffer_gate()
        .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
        .translate((P.buffer_length - 14.0, 0.0, 116.0)),
        name="metering_gate",
        color=cq.Color(0.88, 0.28, 0.18),
    )
    buffer_asm.add(
        make_sensor_bracket().translate((P.buffer_length - 42.0, 42.0, 82.0)),
        name="photo_sensor_bracket",
    )
    assemblies["RH3D-ASM-030_accumulator_buffer"] = buffer_asm

    assemblies["RH3D-ASM-040_divert_C_neutral"] = make_divert_assembly(1, 0.0)
    assemblies["RH3D-ASM-040_divert_C_active"] = make_divert_assembly(1, P.c_angle_deg)
    assemblies["RH3D-ASM-050_divert_D_neutral"] = make_divert_assembly(-1, 0.0)
    assemblies["RH3D-ASM-050_divert_D_active"] = make_divert_assembly(-1, -P.d_angle_deg)

    assemblies["RH3D-ASM-060_powered_center_repack_C"] = make_secondary_branch("C")
    assemblies["RH3D-ASM-070_powered_center_repack_D"] = make_secondary_branch("D")

    b_asm = cq.Assembly(name="RH3D-ASM-080")
    b_asm.add(make_standard_frame(P.b_centering_length), name="frame")
    b_asm.add(make_centering_deck(), name="centering_deck", color=cq.Color(0.20, 0.66, 0.30))
    b_asm.add(make_belt_loop(P.b_centering_length), name="continuous_transport_belt", color=cq.Color(0.18, 0.58, 0.72))
    for index, x in enumerate((8.0, P.b_centering_length - 8.0), start=1):
        b_asm.add(
            make_conveyor_drum().translate((x, 0.0, 76.4)),
            name=f"printed_belt_drum_{index}",
            color=cq.Color(0.72, 0.74, 0.76),
        )
        b_asm.add(
            make_drum_shaft(P.outer_frame_width + 8.0).translate((x, 0.0, 76.4)),
            name=f"steel_shaft_D4_{index}",
            color=cq.Color(0.48, 0.50, 0.54),
        )
        for side in (-1.0, 1.0):
            b_asm.add(
                make_bearing_624().translate(
                    (x, side * (P.outer_frame_width / 2.0 - 3.0), 76.4)
                ),
                name=f"bearing_624_drum_{index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.48, 0.50, 0.54),
            )
    b_asm.add(make_drive_bracket().translate((P.b_centering_length - 34.0, -55.0, 0.0)), name="drive_bracket")
    b_asm.add(
        make_gearmotor_envelope().translate((P.b_centering_length - 34.0, -55.0, 20.0)),
        name="gearmotor_envelope",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    b_asm.add(make_drive_belt_guard(P.b_centering_length), name="drive_transmission_guard")
    add_vertical_m3_fasteners(
        b_asm,
        length=P.b_centering_length,
        clear_width=P.belt_clear_width,
        prefix="centering_deck",
    )
    add_foundation_m3_screws(
        b_asm,
        (
            (P.b_centering_length - 46.0, -60.0),
            (P.b_centering_length - 22.0, -60.0),
        ),
        prefix="drive_bracket",
    )
    add_foundation_m4_screws(
        b_asm,
        (
            (20.0, -P.outer_frame_width / 2.0 + 8.0),
            (20.0, P.outer_frame_width / 2.0 - 8.0),
            (P.b_centering_length - 20.0, -P.outer_frame_width / 2.0 + 8.0),
            (P.b_centering_length - 20.0, P.outer_frame_width / 2.0 - 8.0),
        ),
        prefix="frame_feet",
    )
    assemblies["RH3D-ASM-080_path_B_centering"] = b_asm

    assemblies["RH3D-ASM-090_external_ROBOZON_sorter_interface"] = make_external_sorter_interface()

    service = cq.Assembly(name="RH3D-ASM-100")
    for index, x in enumerate((0.0, 200.0, 400.0), start=1):
        service.add(make_fence_post().translate((x, 0.0, 0.0)), name=f"fence_post_{index}")
        add_foundation_m4_screws(
            service,
            ((x - 7.0, 0.0), (x + 7.0, 0.0)),
            prefix=f"fence_post_{index}",
        )
    service.add(make_fence_panel().translate((4.0, 0.0, 8.0)), name="fence_panel_1")
    service.add(make_fence_panel().translate((204.0, 0.0, 8.0)), name="fence_panel_2")
    service.add(make_control_box().translate((100.0, -40.0, 0.0)), name="control_box")
    service.add(make_control_lid().translate((100.0, -67.0, 2.0)), name="control_lid")
    service.add(make_estop_pedestal().translate((330.0, -40.0, 0.0)), name="emergency_stop_pedestal")
    service.add(
        make_estop_button_envelope().translate((330.0, -40.0, 0.0)),
        name="purchased_emergency_stop_button_D22",
        color=cq.Color(0.86, 0.10, 0.08),
    )
    add_foundation_m3_screws(
        service,
        (
            (70.0, -58.0),
            (70.0, -22.0),
            (130.0, -58.0),
            (130.0, -22.0),
        ),
        prefix="control_box",
    )
    add_foundation_m4_screws(
        service,
        (
            (320.0, -50.0),
            (320.0, -30.0),
            (340.0, -50.0),
            (340.0, -30.0),
        ),
        prefix="emergency_stop",
    )
    lid_screw = vendor_part("ISO4762_M3x12.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    for index, x in enumerate((70.0, 130.0), start=1):
        service.add(
            lid_screw.translate((x, -70.0, 58.0)),
            name=f"control_lid_M3x12_{index}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
    panel_screw = lid_screw
    panel_index = 0
    for x in (4.0, 196.0, 204.0, 396.0):
        for z in (24.0, 58.0):
            panel_index += 1
            service.add(
                panel_screw.translate((x, -4.0, z)),
                name=f"fence_panel_M3x12_{panel_index:02d}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
    for index, offset in enumerate((0.0, 200.0), start=1):
        service.add(
            make_cable_tray_segment().translate((offset, -15.0, 8.0)),
            name=f"supported_control_cable_tray_segment_{index}",
            color=cq.Color(0.22, 0.24, 0.28),
        )
    for x in (20.0, 180.0, 220.0, 380.0):
        service.add(
            centered_box(8.0, 8.0, 12.0, (x, -15.0, 6.0)),
            name=f"cable_tray_support_{int(x)}",
            color=cq.Color(0.22, 0.24, 0.28),
        )
        service.add(
            vendor_part("ISO4762_M3x12.step").translate((x, -15.0, 16.0)),
            name=f"cable_tray_M3x12_{int(x)}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
    assemblies["RH3D-ASM-100_guarding_service"] = service
    return assemblies


def make_full_assembly(
    assemblies: dict[str, cq.Assembly],
    route: str = "B",
    *,
    include_foundation: bool = True,
) -> cq.Assembly:
    if route not in {"B", "C", "D"}:
        raise ValueError(f"Unsupported route: {route}")
    full = cq.Assembly(name=f"RH3D-ASM-000-route-{route}")
    c_state = "active" if route == "C" else "neutral"
    d_state = "active" if route == "D" else "neutral"
    c_key = f"RH3D-ASM-040_divert_C_{c_state}"
    d_key = f"RH3D-ASM-050_divert_D_{d_state}"
    if include_foundation:
        full.add(assemblies["RH3D-ASM-005_foundation"], name="common_foundation")
    x = P.main_origin_x
    module_sequence = [
        ("A_input", "RH3D-ASM-010_input_A", P.input_length),
        ("CV_portal", "RH3D-ASM-020_cv_portal", P.cv_length),
        ("ACC_buffer", "RH3D-ASM-030_accumulator_buffer", P.buffer_length),
        ("C_divert", c_key, P.divert_length),
        ("D_divert", d_key, P.divert_length),
        ("B_centering", "RH3D-ASM-080_path_B_centering", P.b_centering_length),
        (
            "external_ROBOZON_sorter_interface",
            "RH3D-ASM-090_external_ROBOZON_sorter_interface",
            P.external_sorter_interface_length,
        ),
    ]
    module_x: dict[str, float] = {}
    boundaries: list[float] = []
    for index, (name, key, length) in enumerate(module_sequence):
        module_x[key] = x
        full.add(assemblies[key], name=name, loc=cq.Location(cq.Vector(x, 0.0, 0.0)))
        x += length
        if index < len(module_sequence) - 1:
            boundaries.append(x)
    for index, boundary_x in enumerate(boundaries, start=1):
        full.add(
            make_transfer_plate().translate((boundary_x, 0.0, 0.0)),
            name=f"main_transfer_bridge_{index}",
            color=cq.Color(0.72, 0.74, 0.76),
        )
        for fastener_index, y in enumerate((-25.0, 25.0), start=1):
            full.add(
                vendor_part("ISO4762_M3x12.step").translate((boundary_x, y, 83.0)),
                name=f"main_bridge_{index}_M3x12_{fastener_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            full.add(
                vendor_part("din125_flat_washer_m3.step").translate((boundary_x, y, 68.0)),
                name=f"main_bridge_{index}_washer_M3_{fastener_index}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            full.add(
                vendor_part("nyloc_nut_m3.step").translate((boundary_x, y, 64.1)),
                name=f"main_bridge_{index}_nyloc_M3_{fastener_index}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
        add_frame_joint_m3(
            full,
            boundary_x,
            32.0,
            prefix=f"main_joint_{index}",
        )
    module_labels = (
        ("A INPUT", "RH3D-ASM-010_input_A", 92.0),
        ("CV DETECTION", "RH3D-ASM-020_cv_portal", 112.0),
        ("ACC BUFFER", "RH3D-ASM-030_accumulator_buffer", 104.0),
        ("DIVERT C", c_key, 96.0),
        ("DIVERT D", d_key, 96.0),
        ("B CENTER", "RH3D-ASM-080_path_B_centering", 96.0),
    )
    for index, (label, key, width) in enumerate(module_labels, start=1):
        full.add(
            make_engraved_label(label, width).translate(
                (module_x[key] + 10.0, P.outer_frame_width / 2.0, 78.0)
            ),
            name=f"module_identification_label_{index}_{label.replace(' ', '_')}",
            color=cq.Color(0.94, 0.72, 0.12),
        )
    c_center = module_x[c_key] + P.divert_length / 2.0
    d_center = module_x[d_key] + P.divert_length / 2.0
    c_loc = cq.Location(
        cq.Vector(c_center, P.belt_clear_width / 2.0, 0.0),
        cq.Vector(0.0, 0.0, 1.0),
        90.0,
    )
    d_loc = cq.Location(
        cq.Vector(d_center, -P.belt_clear_width / 2.0, 0.0),
        cq.Vector(0.0, 0.0, 1.0),
        -90.0,
    )
    full.add(
        assemblies["RH3D-ASM-060_powered_center_repack_C"],
        name="C_powered_center_repack_outfeed",
        loc=c_loc,
    )
    full.add(
        assemblies["RH3D-ASM-070_powered_center_repack_D"],
        name="D_powered_center_repack_outfeed",
        loc=d_loc,
    )
    full.add(
        assemblies["RH3D-ASM-100_guarding_service"],
        name="guarding_and_controls",
        loc=cq.Location(cq.Vector(P.main_origin_x, -105.0, 0.0)),
    )
    for index, (arrow_x, arrow_length) in enumerate(
        (
            (P.main_origin_x + 50.0, 34.0),
            (module_x[c_key] - 52.0, 34.0),
            (
                module_x["RH3D-ASM-090_external_ROBOZON_sorter_interface"] + 76.0,
                34.0,
            ),
        ),
        start=1,
    ):
        full.add(
            make_flow_arrow(arrow_length).translate((arrow_x, 0.0, 0.0)),
            name=f"main_belt_motion_vector_positive_X_{index}",
            color=cq.Color(0.96, 0.84, 0.12),
        )
    branch_product_x = (
        P.side_path_length
        + P.branch_takeaway_length
        + P.branch_centering_length
        + P.branch_repack_length
        + P.branch_outfeed_length * 0.55
    )
    if route == "C":
        product = centered_box(
            44.0,
            P.product_envelope,
            34.0,
            (branch_product_x, 0.0, 99.0),
        )
        full.add(
            product,
            name="route_C_oversize_product_supported_on_outfeed",
            loc=c_loc,
            color=cq.Color(0.92, 0.46, 0.12),
        )
    elif route == "D":
        product = cylinder_z(30.0, 42.0, (branch_product_x, 0.0, 103.0))
        full.add(
            product,
            name="route_D_round_product_supported_on_outfeed",
            loc=d_loc,
            color=cq.Color(0.70, 0.42, 0.92),
        )
    else:
        product_x = module_x["RH3D-ASM-090_external_ROBOZON_sorter_interface"] + 96.0
        full.add(
            centered_box(45.0, 30.0, 25.0, (product_x, 0.0, 94.5)),
            name="route_B_accepted_product_supported_on_external_infeed",
            color=cq.Color(0.20, 0.72, 0.36),
        )
    return full


def collect_foundation_anchor_positions(
    assembly: cq.Assembly,
    fastener: str,
) -> tuple[tuple[float, float], ...]:
    token = f"foundation_{fastener}"
    positions: list[tuple[float, float]] = []

    def walk(
        node: cq.Assembly,
        parent_location: cq.Location,
    ) -> None:
        location = parent_location * node.loc
        if node.obj is not None and not node.children and token in node.name:
            shape = node.obj.val().moved(location)
            bb = shape.BoundingBox()
            positions.append(
                (
                    round((bb.xmin + bb.xmax) / 2.0, 4),
                    round((bb.ymin + bb.ymax) / 2.0, 4),
                )
            )
        for child in node.children:
            walk(child, location)

    walk(assembly, cq.Location())
    unique = tuple(sorted(set(positions)))
    if len(unique) != len(positions):
        raise RuntimeError(
            f"Coincident {fastener} foundation anchors: "
            f"{len(positions)} screws but {len(unique)} unique coordinates"
        )
    return unique


def make_part_records(
    m4_anchor_positions: Iterable[tuple[float, float]] = (),
    m3_anchor_positions: Iterable[tuple[float, float]] = (),
) -> list[PartRecord]:
    records = [
        PartRecord("RH3D-PRT-001", "main_transfer_bridge", 6, "PETG", "FDM", "плашмя", "нет", "ASM-000", make_transfer_plate(), "по 0.3 мм с каждой стороны перехода"),
        PartRecord("RH3D-PRT-002", "gearmotor_drive_bracket", 14, "PETG", "FDM", "основанием вниз", "локально", "ASM-010/020/030/060/070/080/090", make_drive_bracket(), "M3 к основанию, посадка Ø6 вала"),
        PartRecord("RH3D-PRT-003", "main_conveyor_drum_10x69_bore4p2", 12, "PETG", "FDM", "ось вертикально", "обод", "ASM-010/020/030/080/090", make_conveyor_drum(), "односолидный барабан; отверстие Ø4.2 под покупной стальной вал Ø4"),
        PartRecord("RH3D-PRT-004", "main_drive_guard_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-010", make_drive_belt_guard(P.input_length), "кожух вертикальной передачи"),
        PartRecord("RH3D-PRT-005", "main_drive_guard_140", 2, "PETG", "FDM", "на боку", "локально", "ASM-020/030", make_drive_belt_guard(P.cv_length), "кожух вертикальной передачи"),
        PartRecord("RH3D-PRT-006", "main_drive_guard_200", 1, "PETG", "FDM", "на боку", "локально", "ASM-080", make_drive_belt_guard(P.b_centering_length), "кожух вертикальной передачи"),
        PartRecord("RH3D-PRT-007", "external_drive_guard_200", 2, "PETG", "FDM", "на боку", "локально", "ASM-090", make_drive_belt_guard(200.0), "два интерфейсных конвейера Track 2"),
        PartRecord("RH3D-PRT-009", "foundation_joiner_plate_32x12", 112, "PETG", "FDM", "плашмя", "нет", "ASM-005", make_foundation_joiner_plate(), "по одной планке на каждый внутренний стык 8x8; два M4 heat-set"),
        PartRecord("RH3D-PRT-011", "frame_input_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-010", make_standard_frame(P.input_length), "4 периметра, 30% gyroid"),
        PartRecord("RH3D-PRT-012", "deck_input_180", 1, "PETG", "FDM", "плашмя", "нет", "ASM-010", make_deck(P.input_length), "канал 65 мм"),
        PartRecord("RH3D-PRT-013", "input_nose", 1, "PETG", "FDM", "плашмя", "нет", "ASM-010", make_input_nose(), "переход без ступени"),
        PartRecord("RH3D-PRT-021", "frame_cv_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-020", make_standard_frame(P.cv_length), "модульные M3 стыки"),
        PartRecord("RH3D-PRT-022", "deck_cv_140", 1, "PETG", "FDM", "плашмя", "нет", "ASM-020", make_deck(P.cv_length), "непрерывная опора"),
        PartRecord("RH3D-PRT-023", "cv_arch", 2, "PETG", "FDM", "на боку", "нет", "ASM-020", make_cv_arch(), "крепление M3"),
        PartRecord("RH3D-PRT-024", "cv_top_bridge", 1, "PETG", "FDM", "плашмя", "нет", "ASM-020", make_cv_top_bridge(), "база камер"),
        PartRecord("RH3D-PRT-025", "camera_pod", 2, "PLA", "FDM", "задней стенкой вниз", "нет", "ASM-020", make_camera_pod(), "условная камера Ø8.2"),
        PartRecord("RH3D-PRT-031", "frame_buffer_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-030", make_standard_frame(P.buffer_length), "буфер 140 мм"),
        PartRecord("RH3D-PRT-032", "deck_buffer_140", 1, "PETG", "FDM", "плашмя", "нет", "ASM-030", make_deck(P.buffer_length), "непрерывная опора"),
        PartRecord("RH3D-PRT-033", "metering_gate", 1, "PETG", "FDM", "плашмя", "нет", "ASM-030", make_buffer_gate(), "M4 pivot, M3 link"),
        PartRecord("RH3D-PRT-034", "photo_sensor_bracket", 1, "PETG", "FDM", "на боку", "нет", "ASM-030", make_sensor_bracket(), "M3 slots"),
        PartRecord("RH3D-PRT-041", "divert_frame_C", 1, "PETG", "FDM", "на боку", "локально", "ASM-040", make_divert_frame(1), "активный выход +Y"),
        PartRecord("RH3D-PRT-042", "steering_cassette_frame", 12, "PETG", "FDM", "роликовой стороной вверх", "локально", "ASM-040/050", make_cassette_frame(), "шесть кассет на модуль; pivot Ø8/8.4, M4 retention"),
        PartRecord("RH3D-PRT-043", "roller_body_8x54", 36, "PETG", "FDM", "ось вертикально", "обод", "ASM-040/050", make_roller_body(), "bore 2.4 for Ø2 axle"),
        PartRecord("RH3D-PRT-044", "crank_C", 6, "PETG", "FDM", "плашмя", "нет", "ASM-040", make_crank(1), "keyed Ø8.4, M3 link"),
        PartRecord("RH3D-PRT-045", "synchronizing_tie_bar", 2, "PETG", "FDM", "плашмя", "нет", "ASM-040/050", make_tie_bar(), "M3 pivot holes"),
        PartRecord("RH3D-PRT-046", "servo_bracket_MG996R", 2, "PETG", "FDM", "основанием вниз", "локально", "ASM-040/050", make_servo_bracket(), "M3 mounting"),
        PartRecord("RH3D-PRT-047", "servo_drive_link", 2, "PETG", "FDM", "плашмя", "нет", "ASM-040/050", make_servo_drive_link(1, 0.0), "M3 shoulder joints, 0.4 мм axial play"),
        PartRecord("RH3D-PRT-051", "divert_frame_D", 1, "PETG", "FDM", "на боку", "локально", "ASM-050", make_divert_frame(-1), "активный выход -Y"),
        PartRecord("RH3D-PRT-054", "crank_D", 6, "PETG", "FDM", "плашмя", "нет", "ASM-050", make_crank(-1), "mirrored keyed crank"),
        PartRecord("RH3D-PRT-061", "transfer_bridge_C_82", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_branch_transfer_bridge(P.c_branch_clear_width), "непрерывный переход из C на приводную ветвь"),
        PartRecord("RH3D-PRT-062", "secondary_frame_C_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_takeaway_length, P.c_branch_outer_width), "takeaway, четыре опоры"),
        PartRecord("RH3D-PRT-063", "secondary_frame_C_160", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_centering_length, P.c_branch_outer_width), "центрирование, четыре опоры"),
        PartRecord("RH3D-PRT-064", "secondary_frame_C_170", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_repack_length, P.c_branch_outer_width), "доупаковка, четыре опоры"),
        PartRecord("RH3D-PRT-065", "secondary_frame_C_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_outfeed_length, P.c_branch_outer_width), "выход, четыре опоры"),
        PartRecord("RH3D-PRT-066", "secondary_deck_C_takeaway", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_takeaway_length, P.c_branch_clear_width), "прямые борта 82 мм"),
        PartRecord("RH3D-PRT-067", "secondary_deck_C_centering", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_centering_length, P.c_branch_clear_width, exit_width=P.c_branch_centered_width), "воронка 82→60 мм; проходит максимальный входной envelope 50 мм"),
        PartRecord("RH3D-PRT-068", "secondary_deck_C_repack", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_repack_length, P.c_branch_centered_width), "транспорт через доупаковщик; проход 60 мм"),
        PartRecord("RH3D-PRT-069", "secondary_deck_C_outfeed", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_outfeed_length, P.c_branch_centered_width), "выход после доупаковки; проход 60 мм"),
        PartRecord("RH3D-PRT-070", "repack_arch_C", 1, "PETG", "FDM", "стойками вниз", "локально", "ASM-060", make_repack_arch("C", P.c_branch_clear_width), "узел прижима/обвязки и четыре M3 основания"),
        PartRecord("RH3D-PRT-071", "transfer_bridge_D_65", 1, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_branch_transfer_bridge(P.d_branch_clear_width), "непрерывный переход из D на приводную ветвь"),
        PartRecord("RH3D-PRT-072", "secondary_frame_D_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-070", make_secondary_frame(P.branch_takeaway_length, P.d_branch_outer_width), "takeaway, четыре опоры"),
        PartRecord("RH3D-PRT-073", "secondary_frame_D_160", 1, "PETG", "FDM", "на боку", "локально", "ASM-070", make_secondary_frame(P.branch_centering_length, P.d_branch_outer_width), "центрирование, четыре опоры"),
        PartRecord("RH3D-PRT-074", "secondary_frame_D_170", 1, "PETG", "FDM", "на боку", "локально", "ASM-070", make_secondary_frame(P.branch_repack_length, P.d_branch_outer_width), "доупаковка, четыре опоры"),
        PartRecord("RH3D-PRT-075", "secondary_frame_D_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-070", make_secondary_frame(P.branch_outfeed_length, P.d_branch_outer_width), "выход, четыре опоры"),
        PartRecord("RH3D-PRT-076", "secondary_deck_D_takeaway", 1, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_deck(P.branch_takeaway_length, P.d_branch_clear_width), "мягкие борта 65 мм"),
        PartRecord("RH3D-PRT-077", "secondary_deck_D_centering", 1, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_deck(P.branch_centering_length, P.d_branch_clear_width, exit_width=P.d_branch_centered_width), "воронка 65→38 мм"),
        PartRecord("RH3D-PRT-078", "secondary_deck_D_repack", 1, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_deck(P.branch_repack_length, P.d_branch_centered_width), "транспорт через обёртку"),
        PartRecord("RH3D-PRT-079", "secondary_deck_D_outfeed", 1, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_deck(P.branch_outfeed_length, P.d_branch_centered_width), "выход после доупаковки"),
        PartRecord("RH3D-PRT-081", "frame_B_200", 1, "PETG", "FDM", "на боку", "локально", "ASM-080", make_standard_frame(P.b_centering_length), "M3 module joints"),
        PartRecord("RH3D-PRT-082", "centering_deck", 1, "PETG", "FDM", "плашмя", "нет", "ASM-080", make_centering_deck(), "65 to 40 mm funnel"),
        PartRecord("RH3D-PRT-083", "centering_wheel_TPU", 8, "TPU 95A", "FDM", "ось вертикально", "обод", "ASM-060/070", make_centering_wheel(), "M4 ось; четыре колеса на ветвь"),
        PartRecord("RH3D-PRT-084", "repack_arch_D", 1, "PETG", "FDM", "стойками вниз", "локально", "ASM-070", make_repack_arch("D", P.d_branch_clear_width), "плёнка/рукав и четыре M3 основания"),
        PartRecord("RH3D-PRT-085", "secondary_drum_C_86_bore4p2", 8, "PETG", "FDM", "ось вертикально", "обод", "ASM-060", make_secondary_drum(P.c_branch_clear_width, P.c_branch_outer_width), "по два барабана на четыре приводных секции; отверстие Ø4.2 под вал Ø4"),
        PartRecord("RH3D-PRT-086", "secondary_drum_D_69_bore4p2", 8, "PETG", "FDM", "ось вертикально", "обод", "ASM-070", make_secondary_drum(P.d_branch_clear_width, P.d_branch_outer_width), "по два барабана на четыре приводных секции; отверстие Ø4.2 под вал Ø4"),
        PartRecord("RH3D-PRT-087", "secondary_drive_guard_180", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_takeaway_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "takeaway C/D"),
        PartRecord("RH3D-PRT-088", "secondary_drive_guard_160", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_centering_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "центрирование C/D"),
        PartRecord("RH3D-PRT-089", "secondary_drive_guard_170", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_repack_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "доупаковка C/D"),
        PartRecord("RH3D-PRT-090", "secondary_drive_guard_140", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_outfeed_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "outfeed C/D"),
        PartRecord("RH3D-PRT-091", "external_sorter_interface_frame_200", 2, "PETG", "FDM", "на боку", "локально", "ASM-090", make_standard_frame(P.external_sorter_interface_length / 2.0), "двухсекционное продолжение ленты до границы Track 2"),
        PartRecord("RH3D-PRT-092", "external_sorter_column_with_foot", 6, "PETG", "FDM", "вертикально", "обод", "ASM-090", make_external_sorter_column(), "три портала по две стойки, два отверстия M4"),
        PartRecord("RH3D-PRT-093", "external_sorter_portal_beam", 3, "PETG", "FDM", "плашмя", "нет", "ASM-090", make_external_portal_beam(), "поперечина с двумя отверстиями M3"),
        PartRecord("RH3D-PRT-094", "external_sorter_open_roof_grid_200", 2, "PETG", "FDM", "плашмя", "нет", "ASM-090", make_external_roof_segment(), "открытая решётка сохраняет видимость ленты"),
        PartRecord("RH3D-PRT-095", "external_sorter_interface_panel_182", 2, "PLA", "FDM", "плашмя", "нет", "ASM-090", centered_box(P.external_sorter_interface_length / 2.0 - 18.0, 6.0, 54.0, (0.0, 0.0, 27.0)), "боковые панели внешнего Track 2"),
        PartRecord("RH3D-PRT-096", "flow_arrow", 11, "PLA", "FDM", "плашмя", "нет", "ASM-000/060/070", make_flow_arrow(), "визуальный вектор движения; клеится на ленту"),
        PartRecord("RH3D-PRT-097", "functional_label_C", 1, "PLA", "FDM", "плашмя", "нет", "ASM-060", make_engraved_label("C POWERED / CENTER / REPACK", 150.0), "крепится к боковой раме C"),
        PartRecord("RH3D-PRT-098", "functional_label_D", 1, "PLA", "FDM", "плашмя", "нет", "ASM-070", make_engraved_label("D POWERED / CENTER / REPACK", 150.0), "крепится к боковой раме D"),
        PartRecord("RH3D-PRT-099", "ROBOZON_TRACK2_label", 1, "PLA", "FDM", "плашмя", "нет", "ASM-090", make_engraved_label("ROBOZON / TRACK 2", 170.0), "маркировка внешнего сортцентра"),
        PartRecord("RH3D-PRT-101", "fence_post", 3, "PETG", "FDM", "вертикально", "обод", "ASM-100", make_fence_post(), "M4 mounting to baseboard"),
        PartRecord("RH3D-PRT-102", "fence_panel_192", 2, "PETG", "FDM", "плашмя", "нет", "ASM-100", make_fence_panel(), "панель касается стоек и стягивается M3"),
        PartRecord("RH3D-PRT-103", "control_box", 1, "PETG", "FDM", "дном вниз", "нет", "ASM-100", make_control_box(), "80x52x70 enclosure"),
        PartRecord("RH3D-PRT-104", "control_lid", 1, "PLA", "FDM", "плашмя", "нет", "ASM-100", make_control_lid(), "M3 retained lid"),
        PartRecord("RH3D-PRT-105", "emergency_stop_pedestal", 1, "PETG", "FDM", "основанием вниз", "локально", "ASM-100", make_estop_pedestal(), "M4 base, Ø22 emergency-stop envelope"),
        PartRecord("RH3D-PRT-106", "module_label_A_INPUT", 1, "PLA", "FDM", "плашмя", "нет", "ASM-000", make_engraved_label("A INPUT", 92.0), "идентификация входного модуля"),
        PartRecord("RH3D-PRT-107", "module_label_CV", 1, "PLA", "FDM", "плашмя", "нет", "ASM-000", make_engraved_label("CV DETECTION", 112.0), "идентификация зоны детекции"),
        PartRecord("RH3D-PRT-108", "module_label_ACC", 1, "PLA", "FDM", "плашмя", "нет", "ASM-000", make_engraved_label("ACC BUFFER", 104.0), "идентификация накопителя"),
        PartRecord("RH3D-PRT-109", "module_label_DIVERT_C", 1, "PLA", "FDM", "плашмя", "нет", "ASM-000", make_engraved_label("DIVERT C", 96.0), "идентификация отвода C"),
        PartRecord("RH3D-PRT-110", "module_label_DIVERT_D", 1, "PLA", "FDM", "плашмя", "нет", "ASM-000", make_engraved_label("DIVERT D", 96.0), "идентификация отвода D"),
        PartRecord("RH3D-PRT-111", "module_label_B_CENTER", 1, "PLA", "FDM", "плашмя", "нет", "ASM-000", make_engraved_label("B CENTER", 96.0), "идентификация интерфейса B"),
        PartRecord("RH3D-PRT-112", "external_400_directions_label", 1, "PLA", "FDM", "плашмя", "нет", "ASM-090", make_engraved_label("400 DIRECTIONS", 150.0), "граница ответственности Track 3/Track 2"),
        PartRecord("RH3D-PRT-113", "external_scope_boundary_label", 1, "PLA", "FDM", "плашмя", "нет", "ASM-090", make_engraved_label("EXTERNAL TRACK 2 BOUNDARY", 180.0), "не моделирует скрытую внутреннюю топологию сортцентра"),
        PartRecord("RH3D-PRT-114", "supported_cable_tray_200", 2, "PETG", "FDM", "плашмя", "нет", "ASM-100", make_cable_tray_segment(), "две секции кабельного лотка на четырёх опорах"),
        PartRecord("RH3D-PRT-115", "secondary_transfer_plate_C_82", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_transfer_plate(P.c_branch_clear_width), "0.3 мм к каждой соседней ленте"),
        PartRecord("RH3D-PRT-116", "secondary_transfer_plate_C_60", 2, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_transfer_plate(P.c_branch_centered_width), "после центрирования и после доупаковки"),
        PartRecord("RH3D-PRT-117", "secondary_transfer_plate_D_65", 1, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_transfer_plate(P.d_branch_clear_width), "0.3 мм к каждой соседней ленте"),
        PartRecord("RH3D-PRT-118", "secondary_transfer_plate_D_38", 2, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_transfer_plate(P.d_branch_centered_width), "после центрирования и после доупаковки"),
    ]
    m4_tiles = tile_anchor_schedule(m4_anchor_positions)
    m3_tiles = tile_anchor_schedule(m3_anchor_positions)
    foundation_records = [
        PartRecord(
            f"RH3D-PRT-008-X{ix + 1:02d}-Y{iy + 1:02d}",
            f"foundation_tile_200x200_X{ix + 1:02d}_Y{iy + 1:02d}",
            1,
            "PETG",
            "FDM",
            "плашмя",
            "нет",
            "ASM-005",
            make_foundation_panel(m4_tiles[(ix, iy)], m3_tiles[(ix, iy)]),
            (
                "индивидуальная плитка основания; "
                f"M4 heat-set anchors={len(m4_tiles[(ix, iy)])}, "
                f"M3 heat-set anchors={len(m3_tiles[(ix, iy)])}; "
                "стыковать снизу M4-планками"
            ),
        )
        for ix in range(P.foundation_tiles_x)
        for iy in range(P.foundation_tiles_y)
    ]
    insert_at = next(
        index
        for index, record in enumerate(records)
        if record.code == "RH3D-PRT-009"
    )
    records[insert_at:insert_at] = foundation_records
    return records


def purchased_records() -> list[PurchasedRecord]:
    return [
        PurchasedRecord("BUY-001", "Винт M3x12 ISO 4762", 220, "все модули", "в модели применён STEP step.parts; учтён запас на сборку"),
        PurchasedRecord("BUY-002", "Гайка M3 nyloc", 130, "ASM-000/010/020/030/040/050/060/070/080/090", "не затягивать кинематические шарниры; STEP step.parts"),
        PurchasedRecord("BUY-003", "Шайба M3 DIN 125", 130, "ASM-000/010/020/030/040/050/060/070/080/090", "STEP step.parts, осевой зазор 0.4 мм"),
        PurchasedRecord("BUY-004", "Винт M4x25 ISO 4762", 24, "ASM-040/050/060/070", "20 осей установлено, 4 шт. запас; STEP step.parts"),
        PurchasedRecord("BUY-005", "Гайка M4 nyloc", 24, "ASM-040/050/060/070", "фиксация осей без зажима; STEP step.parts"),
        PurchasedRecord("BUY-006", "Шайба M4 ISO 7089", 32, "ASM-040/050/060/070", "STEP step.parts, регулировка кинематических зазоров"),
        PurchasedRecord("BUY-007", "Стальной пруток Ø2 мм", 1, "ASM-040/050", "36 осей роликов по 60 мм; купить не менее 2.5 м"),
        PurchasedRecord("BUY-008", "Серво MG996R 6 В", 2, "ASM-040/050", "точного STEP в step.parts нет; перед печатью проверить уши и высоту вала по фактическому серво"),
        PurchasedRecord("BUY-009", "Фотодатчик щелевой/ИК", 3, "ASM-030/040/050", "вход буфера и активных зон"),
        PurchasedRecord("BUY-010", "Пружина растяжения 20-30 мм", 1, "ASM-040", "fail-safe return to C"),
        PurchasedRecord("BUY-011", "Термовставка M3 OD 4.6 мм", 180, "все модули", "pilot Ø4.2, подтвердить купоном PETG"),
        PurchasedRecord("BUY-012", "Кабель, JST, контроллер ESP32/Arduino", 1, "ASM-100", "демонстрационное управление"),
        PurchasedRecord("BUY-013", "Мотор-редуктор 6-12 В с валом Ø6", 14, "ASM-010/020/030/060/070/080/090", "6 приводов главной линии и по 4 независимых привода на C/D"),
        PurchasedRecord("BUY-014", "Плоский PU/резиновый ремень", 14, "ASM-010/020/030/060/070/080/090", "65/82/60/38 мм; длину резать после контрольной сборки натяжителей"),
        PurchasedRecord("BUY-015", "Зубчатый ремень/O-ring вертикальной передачи", 14, "все приводные конвейеры", "подобрать после выбора мотор-редукторов"),
        PurchasedRecord("BUY-016", "Вал Ø4 мм", 1, "все приводные конвейеры", "раскрой 12x102 + 8x120 + 8x102 = 3000 мм; купить не менее 3.5 м с припуском"),
        PurchasedRecord("BUY-017", "Подшипник 624ZZ 4x13x5", 56, "ASM-010/020/030/060/070/080/090", "четыре опоры барабанов на каждую из 14 приводных секций; посадка Ø13.4"),
        PurchasedRecord("BUY-018", "Кнопка аварийного останова Ø22 мм", 1, "ASM-100", "панельный монтаж на стойку"),
        PurchasedRecord("BUY-019", "Плёнка/рукав для доупаковки", 2, "ASM-060/070", "один комплект на ветвь; расходный материал"),
        PurchasedRecord("BUY-021", "Винт M4x12 ISO 4762", 330, "ASM-005/010/020/030/040/050/060/070/080/090/100", "310 установлено, 20 шт. запас: 224 стыка основания + 86 креплений модулей; STEP step.parts"),
        PurchasedRecord("BUY-022", "Термовставка M4 OD 5.4-5.6 мм", 330, "ASM-005", "310 установлено: 224 в нижние стыковые планки + 86 под крепление модулей; 20 шт. запас; подтвердить купоном PETG"),
    ]


def clean_output() -> None:
    if OUT.exists():
        shutil.rmtree(OUT)
    for directory in (STEP_ASM, STEP_PART, STL_PART, PREVIEW, VALIDATION, BOM_DIR):
        directory.mkdir(parents=True, exist_ok=True)


def save_step_assembly(assembly: cq.Assembly, path: Path) -> None:
    assembly.save(str(path))


def export_parts(parts: list[PartRecord]) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    for part in parts:
        stem = f"{part.code}_{part.name}_rev{REVISION}"
        step_path = STEP_PART / f"{stem}.step"
        stl_path = STL_PART / f"{stem}.stl"
        exporters.export(part.shape, str(step_path))
        exporters.export(part.shape, str(stl_path), tolerance=0.08, angularTolerance=0.12)
        bx, by, bz = bbox(part.shape)
        rows.append(
            {
                "code": part.code,
                "name": part.name,
                "quantity": part.quantity,
                "material": part.material,
                "process": part.process,
                "orientation": part.orientation,
                "supports": part.supports,
                "assembly": part.assembly,
                "notes": part.notes,
                "bbox_x_mm": round(bx, 3),
                "bbox_y_mm": round(by, 3),
                "bbox_z_mm": round(bz, 3),
                "volume_mm3": round(volume(part.shape), 3),
                "step": str(step_path.relative_to(ROOT)),
                "stl": str(stl_path.relative_to(ROOT)),
            }
        )
    return rows


def validate_exported_stl_meshes(parts: list[PartRecord]) -> list[str]:
    messages: list[str] = []
    for part in parts:
        path = STL_PART / f"{part.code}_{part.name}_rev{REVISION}.stl"
        data = path.read_bytes()
        if len(data) < 84:
            raise RuntimeError(f"{part.code}: STL is shorter than binary STL header")
        facet_count = struct.unpack_from("<I", data, 80)[0]
        expected_size = 84 + 50 * facet_count
        if len(data) != expected_size:
            raise RuntimeError(
                f"{part.code}: STL size mismatch {len(data)} != {expected_size}"
            )

        vertex_ids: dict[tuple[float, float, float], int] = {}
        parent: list[int] = []
        edges: dict[tuple[int, int], int] = {}
        mins = [math.inf, math.inf, math.inf]
        maxs = [-math.inf, -math.inf, -math.inf]
        degenerate = 0

        def vertex_id(vertex: tuple[float, float, float]) -> int:
            key = tuple(round(value, 5) for value in vertex)
            if key not in vertex_ids:
                vertex_ids[key] = len(parent)
                parent.append(len(parent))
            return vertex_ids[key]

        def find(index: int) -> int:
            while parent[index] != index:
                parent[index] = parent[parent[index]]
                index = parent[index]
            return index

        def union(left: int, right: int) -> None:
            left_root = find(left)
            right_root = find(right)
            if left_root != right_root:
                parent[right_root] = left_root

        offset = 84
        for _ in range(facet_count):
            values = struct.unpack_from("<12fH", data, offset)
            offset += 50
            vertices = (values[3:6], values[6:9], values[9:12])
            ids = [vertex_id(vertex) for vertex in vertices]
            if len(set(ids)) != 3:
                degenerate += 1
            for vertex in vertices:
                for axis, value in enumerate(vertex):
                    mins[axis] = min(mins[axis], value)
                    maxs[axis] = max(maxs[axis], value)
            for left, right in (
                (ids[0], ids[1]),
                (ids[1], ids[2]),
                (ids[2], ids[0]),
            ):
                edge = (left, right) if left < right else (right, left)
                edges[edge] = edges.get(edge, 0) + 1
                union(left, right)

        nonmanifold_edges = sum(count != 2 for count in edges.values())
        connected_components = len({find(index) for index in range(len(parent))})
        dimensions = tuple(maxs[index] - mins[index] for index in range(3))
        if (
            degenerate != 0
            or nonmanifold_edges != 0
            or connected_components != 1
            or max(dimensions) > max(P.printer_x, P.printer_y, P.printer_z) + 0.01
        ):
            raise RuntimeError(
                f"{part.code}: STL mesh preflight failed: "
                f"degenerate={degenerate}, nonmanifold_edges={nonmanifold_edges}, "
                f"components={connected_components}, dimensions={dimensions}"
            )
        messages.append(
            f"{part.code}: STL facets={facet_count}; watertight edge-use=2; "
            f"components=1; degenerate=0"
        )
    return messages


def validate_exported_step_parts(parts: list[PartRecord]) -> list[str]:
    messages: list[str] = []
    for part in parts:
        path = STEP_PART / f"{part.code}_{part.name}_rev{REVISION}.step"
        imported = importers.importStep(str(path))
        value = imported.val()
        solid_count = len(value.Solids())
        imported_bbox = bbox(imported)
        delta = max(
            abs(source - reloaded)
            for source, reloaded in zip(bbox(part.shape), imported_bbox)
        )
        tolerance = 0.10 if "label" in part.name.lower() else 0.05
        if solid_count != 1 or not value.isValid() or delta > tolerance:
            raise RuntimeError(
                f"{part.code}: exported STEP preflight failed: "
                f"solids={solid_count}, valid={value.isValid()}, "
                f"bbox_delta={delta}, tolerance={tolerance}"
            )
        messages.append(
            f"{part.code}: exported STEP solid=1; valid=True; "
            f"bbox delta={delta:.6f} mm (limit {tolerance:.2f} mm)"
        )
    return messages


def export_assemblies(
    assemblies: dict[str, cq.Assembly],
    full_states: dict[str, cq.Assembly],
    review_assembly: cq.Assembly,
) -> None:
    for name, assembly in assemblies.items():
        save_step_assembly(assembly, STEP_ASM / f"{name}_rev{REVISION}.step")
    for route, full in full_states.items():
        save_step_assembly(
            full,
            STEP_ASM / f"RH3D-ASM-000_full_route_{route}_rev{REVISION}.step",
        )
    save_step_assembly(
        full_states["B"],
        STEP_ASM / f"RH3D-ASM-000_full_presort_system_rev{REVISION}.step",
    )
    save_step_assembly(
        review_assembly,
        STEP_ASM / f"RH3D-ASM-000_full_pipeline_review_nobase_rev{REVISION}.step",
    )


def validate_part_envelopes(parts: list[PartRecord]) -> list[str]:
    messages: list[str] = []
    for part in parts:
        dims = bbox(part.shape)
        sorted_dims = sorted(dims)
        bed = sorted((P.printer_x, P.printer_y, P.printer_z))
        fits = all(dim <= limit + 0.01 for dim, limit in zip(sorted_dims, bed))
        value = part.shape.val()
        validity = value.isValid()
        solid_count = len(value.Solids())
        messages.append(
            f"{part.code}: bbox={dims[0]:.2f}x{dims[1]:.2f}x{dims[2]:.2f} mm; "
            f"valid={validity}; solids={solid_count}; fits_220={fits}"
        )
        if not fits:
            raise RuntimeError(f"{part.code} exceeds the 220 mm print volume: {dims}")
        if not validity:
            raise RuntimeError(f"{part.code} is not a valid BREP")
        if solid_count != 1:
            raise RuntimeError(
                f"{part.code} is not a single connected printable solid: {solid_count}"
            )
    return messages


def intersection_volume(a: cq.Workplane, b: cq.Workplane) -> float:
    return a.val().intersect(b.val()).Volume()


def validate_divert_kinematics(side: int, max_angle: float) -> list[str]:
    messages: list[str] = []
    passive_y = -side * (P.outer_frame_width / 2.0 - 3.0)
    active_y = side * (P.outer_frame_width / 2.0 - 3.0)
    passive_rail = centered_box(P.divert_length, 6.0, 16.0, (P.divert_length / 2.0, passive_y, 70.0))
    active_end_rails = compound(
        [
            centered_box(22.0, 6.0, 16.0, (11.0, active_y, 70.0)),
            centered_box(22.0, 6.0, 16.0, (P.divert_length - 11.0, active_y, 70.0)),
        ]
    )
    for angle in range(-int(max_angle), int(max_angle) + 1, 2):
        cassettes = [
            make_cassette_with_hardware(float(angle), side).translate((x, 0.0, 0.0))
            for x in P.cassette_centers
        ]
        for left, right in zip(cassettes, cassettes[1:]):
            ivol = intersection_volume(left, right)
            if ivol > 1e-4:
                raise RuntimeError(f"Cassette collision at {angle} deg: {ivol:.5f} mm3")
        for cassette in cassettes:
            passive_intersection = intersection_volume(cassette, passive_rail)
            active_intersection = intersection_volume(cassette, active_end_rails)
            if passive_intersection > 1e-4 or active_intersection > 1e-4:
                raise RuntimeError(
                    f"Cassette/frame collision at {angle} deg: "
                    f"passive={passive_intersection:.5f}, active={active_intersection:.5f}"
                )
        bb = compound(cassettes).val().BoundingBox()
        clearance_to_inner_frame = (
            P.outer_frame_width / 2.0 - 6.0 - max(abs(bb.ymin), abs(bb.ymax))
        )
        messages.append(
            f"side={side:+d}, angle={angle:+d} deg: cassette pair collisions=0; "
            f"minimum lateral bbox clearance={clearance_to_inner_frame:.3f} mm"
        )
    return messages


def validate_architecture(
    assemblies: dict[str, cq.Assembly],
    full_states: dict[str, cq.Assembly],
) -> list[str]:
    messages: list[str] = []
    neutral_gap = P.cassette_pitch - P.cassette_length
    end_gap = P.cassette_centers[0] - P.cassette_length / 2.0
    max_gap = max(neutral_gap, end_gap)
    if max_gap >= 10.0:
        raise RuntimeError(f"Divert top unsupported gap is too large: {max_gap:.3f} mm")
    messages.append(
        f"divert neutral unsupported gaps: internal={neutral_gap:.3f} mm, "
        f"end={end_gap:.3f} mm; both below 10 mm cargo rule"
    )

    wrap_inner_edge = 8.0 - 11.2 / 2.0
    transfer_side_gap = wrap_inner_edge - P.transfer_plate_length / 2.0
    if not 0.29 <= transfer_side_gap <= 0.51:
        raise RuntimeError(f"Main transfer side gap outside 0.3-0.5 mm: {transfer_side_gap:.3f}")
    messages.append(
        f"main module transfer: {transfer_side_gap:.3f} mm clearance per belt/bridge side"
    )
    secondary_wrap_inner_edge = 8.0 - 11.2 / 2.0
    secondary_transfer_side_gap = (
        secondary_wrap_inner_edge - P.transfer_plate_length / 2.0
    )
    if not 0.29 <= secondary_transfer_side_gap <= 0.51:
        raise RuntimeError(
            "Secondary transfer side gap outside 0.3-0.5 mm: "
            f"{secondary_transfer_side_gap:.3f}"
        )
    messages.append(
        "secondary C/D module transfer: "
        f"{secondary_transfer_side_gap:.3f} mm clearance per belt/bridge side"
    )

    for key, label in (
        ("RH3D-ASM-060_powered_center_repack_C", "C powered branch"),
        ("RH3D-ASM-070_powered_center_repack_D", "D powered branch"),
        ("RH3D-ASM-090_external_ROBOZON_sorter_interface", "external sorter interface"),
        ("RH3D-ASM-100_guarding_service", "guarding/service"),
    ):
        bb = assemblies[key].toCompound().BoundingBox()
        if bb.zmin < -P.foundation_thickness - 0.01 or bb.zmin > 0.01:
            raise RuntimeError(f"{label} has unsupported vertical extent: zmin={bb.zmin:.3f}")
        messages.append(
            f"{label}: feet reach z=0 and foundation anchors terminate at foundation bottom "
            f"z={-P.foundation_thickness:.1f} mm"
        )

    for kind, key in (
        ("C", "RH3D-ASM-060_powered_center_repack_C"),
        ("D", "RH3D-ASM-070_powered_center_repack_D"),
    ):
        object_names = " ".join(assemblies[key].objects.keys())
        for token in (
            "powered_takeaway",
            "powered_centering",
            "repack_cell",
            "powered_outfeed",
        ):
            if token not in object_names:
                raise RuntimeError(f"Branch {kind} misses required stage {token}")
        motor_count = object_names.count("gearmotor_6_12V")
        belt_count = object_names.count("powered_belt_loop")
        if motor_count != 4 or belt_count != 4:
            raise RuntimeError(
                f"Branch {kind}: expected four drives and belts, got motors={motor_count}, belts={belt_count}"
            )
        messages.append(
            f"branch {kind}: transfer + 4 powered belt stages + centering + repack + outfeed verified"
        )
        centered_width = (
            P.c_branch_centered_width if kind == "C" else P.d_branch_centered_width
        )
        maximum_routed_width = P.product_envelope if kind == "C" else 32.0
        wheel_axis_y = centered_width / 2.0 + 11.5
        wheel_free_gap = 2.0 * (wheel_axis_y - 11.0)
        outer_width = (
            P.c_branch_outer_width if kind == "C" else P.d_branch_outer_width
        )
        wheel_to_frame = outer_width / 2.0 - (wheel_axis_y + 11.0)
        if centered_width < maximum_routed_width + 2.0:
            raise RuntimeError(
                f"Branch {kind} centered deck blocks routed product: "
                f"{centered_width:.1f} < {maximum_routed_width + 2.0:.1f}"
            )
        if wheel_free_gap < maximum_routed_width + 0.5 or wheel_to_frame < 0.5:
            raise RuntimeError(
                f"Branch {kind} centering wheels block route: "
                f"gap={wheel_free_gap:.1f}, frame={wheel_to_frame:.1f}"
            )
        messages.append(
            f"branch {kind} centering envelope: deck={centered_width:.1f} mm, "
            f"wheel free gap={wheel_free_gap:.1f} mm, maximum routed width="
            f"{maximum_routed_width:.1f} mm, wheel/frame margin={wheel_to_frame:.1f} mm"
        )

    expected_bearings = {
        "RH3D-ASM-010_input_A": 4,
        "RH3D-ASM-020_cv_portal": 4,
        "RH3D-ASM-030_accumulator_buffer": 4,
        "RH3D-ASM-060_powered_center_repack_C": 16,
        "RH3D-ASM-070_powered_center_repack_D": 16,
        "RH3D-ASM-080_path_B_centering": 4,
        "RH3D-ASM-090_external_ROBOZON_sorter_interface": 8,
    }
    installed_bearings = 0
    installed_shafts = 0
    installed_drums = 0
    for key, expected in expected_bearings.items():
        object_names = " ".join(assemblies[key].objects.keys())
        actual = object_names.count("bearing_624_drum")
        if actual != expected:
            raise RuntimeError(
                f"{key}: expected {expected} drum bearings, got {actual}"
            )
        installed_bearings += actual
        expected_drums = expected // 2
        actual_shafts = object_names.count("steel_shaft_D4")
        actual_drums = object_names.count("printed_belt_drum")
        if actual_shafts != expected_drums or actual_drums != expected_drums:
            raise RuntimeError(
                f"{key}: expected {expected_drums} drums/shafts, "
                f"got drums={actual_drums}, shafts={actual_shafts}"
            )
        installed_shafts += actual_shafts
        installed_drums += actual_drums
    if installed_bearings != 56:
        raise RuntimeError(
            f"Powered conveyor bearing schedule mismatch: {installed_bearings} != 56"
        )
    if installed_drums != 28 or installed_shafts != 28:
        raise RuntimeError(
            "Powered conveyor drum schedule mismatch: "
            f"drums={installed_drums}, shafts={installed_shafts}"
        )
    bearing_radial_clearance = (13.4 - 13.0) / 2.0
    shaft_radial_clearance = (4.2 - 4.0) / 2.0
    messages.append(
        "14 powered conveyor sections: 28 one-solid printed drums, 28 separate steel shafts, "
        "56 modeled 624ZZ bearings; "
        f"bearing-seat radial clearance={bearing_radial_clearance:.2f} mm, "
        f"shaft/bore radial clearance={shaft_radial_clearance:.2f} mm"
    )

    all_object_names = " ".join(
        name
        for assembly in assemblies.values()
        for name in assembly.objects.keys()
    ).lower()
    forbidden = ("sector_bin", "50_directions", "main_sorter_8_sector")
    if any(token in all_object_names for token in forbidden):
        raise RuntimeError("Invented 8-sector sorter/bin architecture is still present")
    messages.append("invented 8-sector/8-bin sorter geometry absent")

    board_xmax = P.foundation_tiles_x * P.foundation_panel_length
    board_y_half = P.foundation_tiles_y * P.foundation_panel_width / 2.0
    board_y_min = P.foundation_y_offset - board_y_half
    board_y_max = P.foundation_y_offset + board_y_half
    foundation_names = " ".join(
        assemblies["RH3D-ASM-005_foundation"].objects.keys()
    )
    joiner_count = foundation_names.count("foundation_joiner_X_") + foundation_names.count(
        "foundation_joiner_Y_"
    )
    # Each joint name is repeated for its plate, two screws and two inserts.
    modeled_joint_count = joiner_count // 5
    joint_screw_count = foundation_names.count("_M4x12_")
    module_m4_anchors = collect_foundation_anchor_positions(
        full_states["B"],
        "M4x12",
    )
    module_m3_anchors = collect_foundation_anchor_positions(
        full_states["B"],
        "M3x12",
    )
    module_m4_insert_count = foundation_names.count("module_anchor_heatset_M4_")
    module_m3_insert_count = foundation_names.count("module_anchor_heatset_M3_")
    joint_insert_count = (
        foundation_names.count("_heatset_M4_") - module_m4_insert_count
    )
    m4_tile_schedule = tile_anchor_schedule(module_m4_anchors)
    m3_tile_schedule = tile_anchor_schedule(module_m3_anchors)
    minimum_edge_ligament = math.inf
    for key, positions, radius in (
        ("M4", m4_tile_schedule, P.heatset_m4_pilot / 2.0),
        ("M3", m3_tile_schedule, P.heatset_m3_pilot / 2.0),
    ):
        for local_anchors in positions.values():
            for x, y in local_anchors:
                ligament = min(
                    x,
                    P.foundation_panel_length - x,
                    P.foundation_panel_width / 2.0 - abs(y),
                ) - radius
                minimum_edge_ligament = min(minimum_edge_ligament, ligament)
                if ligament < 2.0:
                    raise RuntimeError(
                        f"{key} foundation anchor has insufficient tile-edge "
                        f"ligament: {ligament:.3f} mm at ({x:.3f}, {y:.3f})"
                    )
    mixed_anchor_ligament = min(
        math.dist(m4, m3)
        - (P.heatset_m4_pilot + P.heatset_m3_pilot) / 2.0
        for m4 in module_m4_anchors
        for m3 in module_m3_anchors
    )
    if mixed_anchor_ligament < 2.0:
        raise RuntimeError(
            "M3/M4 foundation pilot ligament is insufficient: "
            f"{mixed_anchor_ligament:.3f} mm"
        )
    if (
        modeled_joint_count != 112
        or joint_screw_count != 224
        or joint_insert_count != 224
        or module_m4_insert_count != len(module_m4_anchors)
        or module_m3_insert_count != len(module_m3_anchors)
    ):
        raise RuntimeError(
            "Foundation joint schedule mismatch: "
            f"joints={modeled_joint_count}, screws={joint_screw_count}, "
            f"joint inserts={joint_insert_count}, "
            f"module M4 inserts={module_m4_insert_count}/{len(module_m4_anchors)}, "
            f"module M3 inserts={module_m3_insert_count}/{len(module_m3_anchors)}"
        )
    messages.append(
        "8x8 modular foundation: 64 tiles, 112 underside joiner plates, "
        "224 M4x12 joint screws and 224 modeled M4 joint heat-set inserts; "
        f"individual tile bores and embedded inserts verified for "
        f"{len(module_m4_anchors)} M4 + {len(module_m3_anchors)} M3 module anchors; "
        f"minimum edge ligament={minimum_edge_ligament:.2f} mm, "
        f"minimum mixed-pilot ligament={mixed_anchor_ligament:.2f} mm"
    )
    foundation_depth = P.foundation_thickness + P.foundation_joiner_thickness
    for route, assembly in full_states.items():
        bb = assembly.toCompound().BoundingBox()
        contained = (
            bb.xmin >= -0.01
            and bb.xmax <= board_xmax + 0.01
            and bb.ymin >= board_y_min - 0.01
            and bb.ymax <= board_y_max + 0.01
            and abs(bb.zmin + foundation_depth) <= 0.01
        )
        if not contained:
            raise RuntimeError(
                f"Route {route} exceeds common foundation: "
                f"x={bb.xmin:.2f}..{bb.xmax:.2f}, y={bb.ymin:.2f}..{bb.ymax:.2f}"
            )
        messages.append(
            f"route {route}: all modeled objects contained over "
            f"{board_xmax:.0f}x{2.0 * board_y_half:.0f} mm modular foundation "
            f"(Y offset {P.foundation_y_offset:+.0f} mm); "
            f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} mm"
        )

    messages.append(
        "route endpoints: B=external Track-2 infeed; C=powered centered/repacked outfeed; "
        "D=powered centered/repacked outfeed"
    )
    messages.append(
        "main sorter boundary: customer Track 2 / 400 directions shown only as external interface; "
        "no unsupported internal topology is fabricated"
    )
    return messages


def validate_step_roundtrip(
    parts: list[PartRecord],
    assemblies: dict[str, cq.Assembly],
    full_states: dict[str, cq.Assembly],
) -> list[str]:
    messages: list[str] = []
    representative = [
        parts[0],
        next(p for p in parts if p.code == "RH3D-PRT-042"),
        next(p for p in parts if p.code == "RH3D-PRT-061"),
    ]
    with tempfile.TemporaryDirectory() as td:
        temp = Path(td)
        for part in representative:
            path = temp / f"{part.code}.step"
            exporters.export(part.shape, str(path))
            loaded = importers.importStep(str(path))
            delta = max(abs(a - b) for a, b in zip(bbox(part.shape), bbox(loaded)))
            messages.append(f"{part.code}: STEP bbox round-trip delta={delta:.6f} mm")
            if delta > 0.05:
                raise RuntimeError(f"STEP round-trip error for {part.code}: {delta}")
        for name in (
            "RH3D-ASM-040_divert_C_active",
            "RH3D-ASM-050_divert_D_active",
        ):
            path = temp / f"{name}.step"
            assemblies[name].save(str(path))
            loaded = importers.importStep(str(path))
            original = wp_from_solid(assemblies[name].toCompound())
            delta = max(abs(a - b) for a, b in zip(bbox(original), bbox(loaded)))
            messages.append(f"{name}: STEP bbox round-trip delta={delta:.6f} mm")
            if delta > 0.05:
                raise RuntimeError(f"STEP round-trip error for {name}: {delta}")
        full_path = temp / "full_route_C.step"
        full_states["C"].save(str(full_path))
        loaded_full = importers.importStep(str(full_path))
        original_full = wp_from_solid(full_states["C"].toCompound())
        delta = max(abs(a - b) for a, b in zip(bbox(original_full), bbox(loaded_full)))
        messages.append(f"RH3D-ASM-000 route C: STEP bbox round-trip delta={delta:.6f} mm")
        if delta > 0.10:
            raise RuntimeError(f"STEP round-trip error for full assembly: {delta}")
    return messages


def export_svg_previews(
    assemblies: dict[str, cq.Assembly],
    full_states: dict[str, cq.Assembly],
    review_assembly: cq.Assembly,
) -> None:
    targets: list[tuple[str, cq.Workplane, tuple[float, float, float]]] = [
        (
            "RH3D-ASM-000_full_route_B_iso",
            wp_from_solid(review_assembly.toCompound()),
            (1.0, -1.0, -0.75),
        ),
        (
            "RH3D-ASM-000_full_pipeline_top",
            wp_from_solid(review_assembly.toCompound()),
            (0.0, 0.0, -1.0),
        ),
        (
            "RH3D-ASM-000_full_route_C_top",
            wp_from_solid(full_states["C"].toCompound()),
            (0.0, 0.0, -1.0),
        ),
        (
            "RH3D-ASM-000_full_route_D_top",
            wp_from_solid(full_states["D"].toCompound()),
            (0.0, 0.0, -1.0),
        ),
        (
            "RH3D-ASM-040_divert_C_active_iso",
            wp_from_solid(assemblies["RH3D-ASM-040_divert_C_active"].toCompound()),
            (1.0, -1.0, -0.75),
        ),
        (
            "RH3D-ASM-050_divert_D_active_iso",
            wp_from_solid(assemblies["RH3D-ASM-050_divert_D_active"].toCompound()),
            (1.0, -1.0, -0.75),
        ),
    ]
    for name, shape, projection in targets:
        exporters.export(
            shape,
            str(PREVIEW / f"{name}.svg"),
            opt={
                "width": 1600,
                "height": 1000,
                "marginLeft": 40,
                "marginTop": 40,
                "projectionDir": projection,
                "showAxes": False,
                "strokeWidth": 0.7,
                "hiddenColor": (150, 150, 150),
                "showHidden": False,
            },
        )


def write_bom(part_rows: list[dict[str, object]], purchased: list[PurchasedRecord]) -> None:
    with (BOM_DIR / f"RH3D_print_bom_rev{REVISION}.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "Код",
                "Наименование",
                "Кол.",
                "Материал",
                "Процесс",
                "Сборка",
                "Ориентация",
                "Поддержки",
                "STEP",
                "STL",
                "Примечание",
            ]
        )
        for row in part_rows:
            writer.writerow(
                [
                    row["code"],
                    row["name"],
                    row["quantity"],
                    row["material"],
                    row["process"],
                    row["assembly"],
                    row["orientation"],
                    row["supports"],
                    row["step"],
                    row["stl"],
                    row["notes"],
                ]
            )
        for item in purchased:
            writer.writerow(
                [
                    item.code,
                    item.name,
                    item.quantity,
                    "покупное",
                    "покупное",
                    item.assembly,
                    "",
                    "",
                    "",
                    "",
                    item.notes,
                ]
            )
    manifest = {
        "revision": REVISION,
        "units": "mm",
        "parameters": asdict(P),
        "print_parts": part_rows,
        "purchased": [asdict(item) for item in purchased],
    }
    (BOM_DIR / f"RH3D_manifest_rev{REVISION}.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def write_validation_report(lines: list[str]) -> None:
    latency = P.cv_latency_s + P.controller_latency_s + P.actuator_latency_s
    travel = P.conveyor_speed_mps * latency * 1000.0
    buffer_margin = P.buffer_full_scale_mm - travel
    report = f"""# RH3D print-ready validation rev{REVISION}

## Fixed architecture

- Product/CV envelope: 500 mm full scale, {P.product_envelope:.1f} mm at 1:10.
- Transport belt: 650 mm full scale, {P.belt_clear_width:.1f} mm at 1:10.
- Outer frame: 940 mm full scale, {P.outer_frame_width:.1f} mm at 1:10.
- Customer minimum: {P.customer_min_x:.0f} x {P.customer_min_y:.0f} x {P.customer_min_z:.0f} mm.
  The unsupported revB override 10 x 10 x 10 mm is removed.
- Circle coefficient: configurable; revC default {P.circle_ratio_default:.1f}. Customer PDF page 7 is internally
  inconsistent: prose says 0.7 while the formula and examples say 0.8. Default 0.8 matches the diagram and
  current CV specification; customer confirmation remains mandatory.
- Kinematics: six short-roller yaw cassettes per divert module, synchronized by one tie bar.
- C active yaw: {P.c_angle_deg:.1f} deg; D active yaw: {P.d_angle_deg:.1f} deg.
- Nominal diametral moving clearance: {P.moving_clearance_diametral:.1f} mm.
- Branch C direction: +Y; branch D direction: -Y. Each branch has four independently modeled powered
  belt stages: takeaway, centering, repack transport and outfeed.
- Main sorter after point B is an external Track-2 interface. No fabricated 8-bin or 8-sector topology
  is included.

## Timing

- CV + controller + actuator latency: {latency:.2f} s.
- Travel at {P.conveyor_speed_mps:.1f} m/s: {travel:.0f} mm.
- Full-scale decision buffer: {P.buffer_full_scale_mm:.0f} mm.
- Remaining distance margin: {buffer_margin:.0f} mm.

## Automated checks

{chr(10).join(f"- {line}" for line in lines)}

## Limit of validation

BREP validity, print envelopes, STEP round-trip and sampled geometric collisions are checked.
Real torque, friction, product dynamics, servo backlash, FDM shrinkage and slicer profiles still require
a calibration coupon and physical or Gazebo/Shapr3D validation. Customer PDF classifies the real cargo
down to 10 x 10 x 2 mm; the 1:10 demonstrator cannot reproduce a 0.2 mm-thick scaled parcel as a robust
FDM test article, so physical demo cargo must be defined separately from the classification threshold.
The external sorter housing is an integration envelope, not a claim about the undisclosed internal
mechanism of the Robozon Track-2 sorter.
"""
    (VALIDATION / f"RH3D_validation_report_rev{REVISION}.md").write_text(report, encoding="utf-8")


def main() -> None:
    clean_output()
    assemblies = make_all_assemblies()
    anchor_reference = make_full_assembly(
        assemblies,
        "B",
        include_foundation=False,
    )
    m4_anchor_positions = collect_foundation_anchor_positions(
        anchor_reference,
        "M4x12",
    )
    m3_anchor_positions = collect_foundation_anchor_positions(
        anchor_reference,
        "M3x12",
    )
    assemblies["RH3D-ASM-005_foundation"] = make_foundation_assembly(
        m4_anchor_positions,
        m3_anchor_positions,
    )
    parts = make_part_records(m4_anchor_positions, m3_anchor_positions)
    full_states = {
        route: make_full_assembly(assemblies, route)
        for route in ("B", "C", "D")
    }
    review_assembly = make_full_assembly(
        assemblies,
        "B",
        include_foundation=False,
    )
    checks: list[str] = []
    checks.extend(validate_part_envelopes(parts))
    checks.extend(validate_divert_kinematics(1, P.c_angle_deg))
    checks.extend(validate_divert_kinematics(-1, P.d_angle_deg))
    checks.extend(validate_architecture(assemblies, full_states))
    checks.extend(validate_step_roundtrip(parts, assemblies, full_states))
    part_rows = export_parts(parts)
    checks.extend(validate_exported_step_parts(parts))
    checks.extend(validate_exported_stl_meshes(parts))
    export_assemblies(assemblies, full_states, review_assembly)
    export_svg_previews(assemblies, full_states, review_assembly)
    purchased = purchased_records()
    write_bom(part_rows, purchased)
    write_validation_report(checks)
    print(f"Generated print-ready CAD package: {OUT}")
    print(f"Printable parts: {len(parts)}")
    print(f"Assembly STEP files: {len(assemblies) + len(full_states) + 2}")
    print(f"Validation checks: {len(checks)}")


if __name__ == "__main__":
    main()
