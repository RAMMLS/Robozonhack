from __future__ import annotations

import csv
import hashlib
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
REVISION = "D"
OUT = ROOT / "generated_revD"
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
    heatset_m4_pilot: float = 5.2
    circle_ratio_default: float = 0.8
    customer_min_x: float = 10.0
    customer_min_y: float = 10.0
    customer_min_z: float = 2.0
    customer_max_x: float = 450.0
    customer_max_y: float = 320.0
    customer_max_z: float = 320.0

    # Main modules
    input_length: float = 180.0
    cv_length: float = 190.0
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
    foundation_y_offset: float = -15.0
    main_origin_x: float = 35.0
    transfer_plate_length: float = 4.2

    # Steering cassette
    cassette_count: int = 6
    cassette_pitch: float = 33.2
    cassette_length: float = 24.5
    cassette_width: float = 72.0
    cassette_centers: tuple[float, ...] = (22.0, 55.2, 88.4, 121.6, 154.8, 188.0)
    rollers_per_cassette: int = 3
    roller_diameter: float = 8.0
    roller_face: float = 64.0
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
    side_path_length: float = 72.0
    fence_height: float = 76.0
    c_branch_clear_width: float = 65.0
    c_branch_outer_width: float = 106.0
    c_branch_centered_width: float = 60.0
    d_branch_clear_width: float = 65.0
    d_branch_outer_width: float = 106.0
    d_branch_centered_width: float = 38.0
    branch_takeaway_length: float = 180.0
    branch_centering_length: float = 160.0
    branch_repack_length: float = 170.0
    branch_outfeed_length: float = 140.0
    repack_arch_height: float = 88.0
    external_sorter_width: float = 180.0
    external_sorter_height: float = 158.0

    # RevD full-route extensions
    scanner_camera_count: int = 6
    scanner_window_length: float = 24.0
    scanner_tunnel_height: float = 108.0
    centering_open_gap: float = 68.0
    centering_work_gap_c: float = 56.0
    centering_work_gap_d: float = 38.0
    centering_service_gap: float = 72.0
    d_return_east_length: float = 150.0
    d_return_north_length: float = 610.0
    d_return_north_zones: int = 4
    d_merge_length: float = 70.0
    c_exception_length: float = 300.0
    zpa_zone_length: float = 140.0
    branch_corner_size: float = 94.0
    compute_cabinet_length: float = 200.0
    compute_cabinet_width: float = 140.0
    compute_cabinet_height: float = 96.0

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
    return (
        vendor_revd_part("bearing_624zz.step")
        .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
        .translate((0.0, 2.5, 0.0))
    )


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


def make_scanner_camera_carrier() -> cq.Workplane:
    """Slotted M3 carrier for an actual Raspberry Pi Camera Module 3 Wide."""
    back = centered_box(34.0, 4.0, 38.0, (0.0, 0.0, 0.0))
    hood = centered_box(34.0, 18.0, 4.0, (0.0, -7.0, 17.0))
    carrier = fuse([back, hood])
    carrier = carrier.cut(cylinder_y(12.0, 12.0, (0.0, 0.0, 0.0)))
    for x in (-10.5, 10.5):
        for z in (-12.0, 12.0):
            carrier = carrier.cut(cylinder_y(P.m3_clearance, 10.0, (x, 0.0, z)))
    for x in (-13.0, 13.0):
        slot = stadium_bar(12.0, P.m3_clearance, 10.0, (0.0, 0.0, 0.0))
        slot = slot.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
        carrier = carrier.cut(slot.translate((x, 0.0, 0.0)))
    return carrier


def make_scanner_led_panel() -> cq.Workplane:
    frame = centered_box(50.0, 4.0, 32.0, (0.0, 0.0, 0.0))
    diffuser = centered_box(42.0, 1.2, 24.0, (0.0, -2.2, 0.0))
    panel = fuse([frame, diffuser])
    for x in (-20.0, 20.0):
        panel = panel.cut(cylinder_y(P.m3_clearance, 10.0, (x, 0.0, 0.0)))
    return panel


def make_scanner_bottom_window_frame() -> cq.Workplane:
    window = P.scanner_window_length
    outer = centered_box(window + 18.0, P.belt_clear_width + 20.0, 8.0, (0.0, 0.0, 74.0))
    opening = centered_box(window, P.belt_clear_width - 12.0, 12.0, (0.0, 0.0, 74.0))
    frame = outer.cut(opening)
    for x in (-window / 2.0 - 5.0, window / 2.0 + 5.0):
        for y in (-P.belt_clear_width / 2.0 - 5.0, P.belt_clear_width / 2.0 + 5.0):
            frame = frame.cut(cylinder_z(P.m3_clearance, 12.0, (x, y, 74.0)))
    return frame


def make_scanner_bottom_cradle() -> cq.Workplane:
    side_y = P.belt_clear_width / 2.0 + 7.0
    parts = [
        centered_box(8.0, 8.0, 31.0, (0.0, side_y, 59.5)),
        centered_box(8.0, 8.0, 31.0, (0.0, -side_y, 59.5)),
        centered_box(32.0, 2.0 * side_y + 8.0, 6.0, (0.0, 0.0, 47.0)),
        centered_box(10.0, 2.0 * side_y + 8.0, 6.0, (0.0, 0.0, 74.0)),
    ]
    cradle = fuse(parts)
    for y in (-side_y, side_y):
        cradle = cradle.cut(cylinder_z(P.m3_clearance, 10.0, (0.0, y, 74.0)))
    return cradle


def make_scanner_tunnel_frame() -> cq.Workplane:
    length = P.cv_length
    x0 = 18.0
    x1 = length - 30.0
    y = P.outer_frame_width / 2.0 + 12.0
    z0 = 82.0
    z1 = z0 + P.scanner_tunnel_height
    parts: list[cq.Workplane] = []
    for x in (x0, x1):
        parts.extend(
            [
                centered_box(10.0, 10.0, z1 - 4.0, (x, y, (z1 + 4.0) / 2.0)),
                centered_box(10.0, 10.0, z1 - 4.0, (x, -y, (z1 + 4.0) / 2.0)),
                centered_box(10.0, 2.0 * y + 10.0, 10.0, (x, 0.0, z1)),
                centered_box(24.0, 24.0, 4.0, (x, y, 2.0)),
                centered_box(24.0, 24.0, 4.0, (x, -y, 2.0)),
            ]
        )
    parts.extend(
        [
            centered_box(length - 36.0, 10.0, 10.0, (length / 2.0, y, z1)),
            centered_box(length - 36.0, 10.0, 10.0, (length / 2.0, -y, z1)),
            centered_box(length - 46.0, 8.0, 8.0, (length / 2.0, 0.0, z1)),
        ]
    )
    frame = fuse(parts)
    for x in (x0, x1):
        for yy in (-y, y):
            frame = frame.cut(cylinder_z(P.m4_clearance, 12.0, (x, yy, 2.0)))
    return frame


def make_support_strut(
    start: tuple[float, float, float],
    end: tuple[float, float, float],
    diameter: float = 8.0,
) -> cq.Workplane:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    dz = end[2] - start[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    center = (
        (start[0] + end[0]) / 2.0,
        (start[1] + end[1]) / 2.0,
        (start[2] + end[2]) / 2.0,
    )
    return cylinder_axis(
        diameter,
        length,
        center,
        (dx / length, dy / length, dz / length),
    )


def make_scanner_tunnel_assembly() -> cq.Assembly:
    """Two driven belts and a true lower optical gap with six camera carriers."""
    asm = cq.Assembly(name="RH3D-ASM-020")
    asm.add(make_standard_frame(P.cv_length), name="supported_frame", color=cq.Color(0.18, 0.22, 0.28))
    asm.add(make_scanner_tunnel_frame(), name="six_side_tunnel_frame", color=cq.Color(0.12, 0.24, 0.36))

    half = (P.cv_length - P.scanner_window_length) / 2.0
    for index, x0 in enumerate((0.0, half + P.scanner_window_length), start=1):
        asm.add(
            make_secondary_deck(half, P.belt_clear_width),
            name=f"scanner_deck_{index}",
            loc=cq.Location(cq.Vector(x0, 0.0, 0.0)),
            color=cq.Color(0.64, 0.66, 0.68),
        )
        asm.add(
            make_secondary_belt_loop(half, P.belt_clear_width),
            name=f"scanner_powered_belt_{index}",
            loc=cq.Location(cq.Vector(x0, 0.0, 0.0)),
            color=cq.Color(0.18, 0.58, 0.72),
        )
        for drum_index, x in enumerate((x0 + 8.0, x0 + half - 8.0), start=1):
            asm.add(
                make_secondary_drum(P.belt_clear_width, P.outer_frame_width).translate((x, 0.0, 76.4)),
                name=f"scanner_drum_{index}_{drum_index}",
                color=cq.Color(0.72, 0.74, 0.76),
            )
            asm.add(
                make_drum_shaft(P.outer_frame_width + 8.0).translate((x, 0.0, 76.4)),
                name=f"scanner_shaft_D4_{index}_{drum_index}",
                color=cq.Color(0.48, 0.50, 0.54),
            )
            for side in (-1.0, 1.0):
                asm.add(
                    make_bearing_624().translate((x, side * (P.outer_frame_width / 2.0 - 3.0), 76.4)),
                    name=f"bearing_624_scanner_{index}_{drum_index}_{'L' if side > 0 else 'R'}",
                    color=cq.Color(0.48, 0.50, 0.54),
                )
        motor_y = -(P.outer_frame_width / 2.0 + 8.0)
        asm.add(
            make_drive_bracket().translate((x0 + half - 34.0, motor_y, 0.0)),
            name=f"scanner_drive_bracket_{index}",
            color=cq.Color(0.16, 0.42, 0.62),
        )
        asm.add(
            make_gearmotor_envelope().translate((x0 + half - 34.0, motor_y, 20.0)),
            name=f"scanner_gearmotor_12V_{index}",
            color=cq.Color(0.12, 0.12, 0.14),
        )
        asm.add(
            make_secondary_drive_guard(half, motor_y).translate((x0, 0.0, 0.0)),
            name=f"scanner_drive_guard_{index}",
            color=cq.Color(0.92, 0.62, 0.12),
        )
        deck_hardware = cq.Assembly(name=f"scanner_deck_hardware_{index}")
        add_vertical_m3_fasteners(
            deck_hardware,
            length=half,
            clear_width=P.belt_clear_width,
            prefix=f"scanner_deck_{index}",
        )
        asm.add(
            deck_hardware,
            name=f"scanner_deck_fasteners_{index}",
            loc=cq.Location(cq.Vector(x0, 0.0, 0.0)),
        )
        add_foundation_m3_screws(
            asm,
            (
                (x0 + half - 46.0, motor_y - 5.0),
                (x0 + half - 22.0, motor_y - 5.0),
            ),
            prefix=f"scanner_drive_{index}",
        )
    encoder_x = half - 8.0
    encoder_y = -(P.outer_frame_width / 2.0 + 11.0)
    encoder_z = 76.4
    asm.add(
        cylinder_y(4.0, 18.0, (encoder_x, encoder_y + 5.0, encoder_z)),
        name="encoder_shaft_extension_D4",
        color=cq.Color(0.48, 0.50, 0.54),
    )
    asm.add(
        make_encoder_disc().translate((encoder_x, encoder_y, encoder_z)),
        name="printed_incremental_encoder_disc_20slot",
        color=cq.Color(0.94, 0.72, 0.12),
    )
    asm.add(
        make_encoder_bracket().translate(
            (encoder_x, -(P.outer_frame_width / 2.0 + 2.0), encoder_z)
        ),
        name="supported_scanner_encoder_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_optical_fork_encoder_envelope().translate(
            (encoder_x + 14.0, encoder_y - 2.0, encoder_z)
        ),
        name="incremental_optical_fork_encoder_envelope",
        color=cq.Color(0.10, 0.12, 0.14),
    )
    encoder_screw = vendor_part("ISO4762_M3x12.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    encoder_washer = vendor_part("din125_flat_washer_m3.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    encoder_nut = vendor_part("nyloc_nut_m3.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    fastener_index = 0
    bracket_y = -(P.outer_frame_width / 2.0 + 2.0)
    for dx in (-14.0, 14.0):
        for dz in (-12.0, 12.0):
            fastener_index += 1
            asm.add(
                encoder_screw.translate(
                    (encoder_x + dx, bracket_y - 5.0, encoder_z + dz)
                ),
                name=f"scanner_encoder_M3x12_{fastener_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            asm.add(
                encoder_washer.translate(
                    (encoder_x + dx, bracket_y + 4.0, encoder_z + dz)
                ),
                name=f"scanner_encoder_washer_M3_{fastener_index}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            asm.add(
                encoder_nut.translate(
                    (encoder_x + dx, bracket_y + 8.0, encoder_z + dz)
                ),
                name=f"scanner_encoder_nyloc_M3_{fastener_index}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
    window_x = P.cv_length / 2.0
    asm.add(
        make_scanner_bottom_window_frame().translate((window_x, 0.0, 0.0)),
        name="bottom_optical_window_frame",
        color=cq.Color(0.74, 0.76, 0.78),
    )
    asm.add(
        make_scanner_bottom_cradle().translate((window_x, 0.0, 0.0)),
        name="bottom_camera_cradle_supported_from_window",
        color=cq.Color(0.16, 0.32, 0.50),
    )

    camera = vendor_revd_part("raspberry_pi_camera_module_3_wide.step")
    carrier = make_scanner_camera_carrier()
    z_top = 178.0
    camera_mounts = (
        ("top", (window_x, 0.0, z_top), (1.0, 0.0, 0.0), 90.0),
        ("bottom", (window_x, 0.0, 50.0), (1.0, 0.0, 0.0), -90.0),
        ("left", (window_x - 28.0, 58.0, 126.0), (0.0, 0.0, 1.0), -90.0),
        ("right", (window_x + 28.0, -58.0, 126.0), (0.0, 0.0, 1.0), 90.0),
        ("front_oblique", (window_x - 45.0, -45.0, 152.0), (0.0, 0.0, 1.0), 35.0),
        ("rear_oblique", (window_x + 45.0, 45.0, 152.0), (0.0, 0.0, 1.0), -145.0),
    )
    for name, position, axis, angle in camera_mounts:
        local_carrier = carrier.rotate((0.0, 0.0, 0.0), axis, angle).translate(position)
        local_camera = camera.rotate((0.0, 0.0, 0.0), axis, angle).translate(
            (position[0] - 12.0, position[1] - 2.0, position[2])
        )
        asm.add(local_carrier, name=f"camera_carrier_{name}", color=cq.Color(0.16, 0.32, 0.50))
        asm.add(local_camera, name=f"camera_module_3_wide_{name}", color=cq.Color(0.08, 0.34, 0.16))
        for fastener_index, (sx, sz) in enumerate(
            ((-10.5, -12.0), (-10.5, 12.0), (10.5, -12.0), (10.5, 12.0)),
            start=1,
        ):
            screw = (
                vendor_part("ISO4762_M3x12.step")
                .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
                .translate((sx, 0.0, sz))
                .rotate((0.0, 0.0, 0.0), axis, angle)
                .translate(position)
            )
            asm.add(
                screw,
                name=f"camera_{name}_M3x12_{fastener_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
    for name, start, end in (
        ("left", (window_x - 28.0, 58.0, 126.0), (window_x - 28.0, 59.0, 190.0)),
        ("right", (window_x + 28.0, -58.0, 126.0), (window_x + 28.0, -59.0, 190.0)),
        ("front_oblique", (window_x - 45.0, -45.0, 152.0), (window_x - 45.0, -59.0, 190.0)),
        ("rear_oblique", (window_x + 45.0, 45.0, 152.0), (window_x + 45.0, 59.0, 190.0)),
    ):
        asm.add(
            make_support_strut(start, end),
            name=f"camera_supported_strut_{name}",
            color=cq.Color(0.16, 0.32, 0.50),
        )

    for index, (x, y, z, angle) in enumerate(
        (
            (window_x - 36.0, 49.0, 117.0, -90.0),
            (window_x + 36.0, -49.0, 117.0, 90.0),
            (window_x, 0.0, 166.0, 0.0),
        ),
        start=1,
    ):
        panel = make_scanner_led_panel().rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), angle)
        asm.add(panel.translate((x, y, z)), name=f"diffuse_LED_panel_{index}", color=cq.Color(0.94, 0.92, 0.72))
    for index, start, end in (
        (1, (window_x - 36.0, 49.0, 117.0), (window_x - 36.0, 59.0, 190.0)),
        (2, (window_x + 36.0, -49.0, 117.0), (window_x + 36.0, -59.0, 190.0)),
        (3, (window_x, 0.0, 166.0), (window_x, 0.0, 190.0)),
    ):
        asm.add(
            make_support_strut(start, end, 6.0),
            name=f"LED_panel_supported_strut_{index}",
            color=cq.Color(0.16, 0.32, 0.50),
        )
    add_photoeye_station(
        asm,
        (12.0, P.outer_frame_width / 2.0 + 9.0, 82.0),
        "scanner_entry",
    )
    add_photoeye_station(
        asm,
        (P.cv_length - 12.0, P.outer_frame_width / 2.0 + 9.0, 82.0),
        "scanner_exit",
    )
    add_foundation_m4_screws(
        asm,
        (
            (18.0, -P.outer_frame_width / 2.0 - 12.0),
            (18.0, P.outer_frame_width / 2.0 + 12.0),
            (P.cv_length - 30.0, -P.outer_frame_width / 2.0 - 12.0),
            (P.cv_length - 30.0, P.outer_frame_width / 2.0 + 12.0),
        ),
        prefix="scanner_tunnel",
    )
    add_foundation_m4_screws(
        asm,
        (
            (20.0, -P.outer_frame_width / 2.0 + 8.0),
            (20.0, P.outer_frame_width / 2.0 - 8.0),
            (P.cv_length - 20.0, -P.outer_frame_width / 2.0 + 8.0),
            (P.cv_length - 20.0, P.outer_frame_width / 2.0 - 8.0),
        ),
        prefix="scanner_conveyor_frame",
    )
    return asm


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


def make_photoeye_envelope(beam_direction_y: int = -1) -> cq.Workplane:
    """Compact diffuse photoeye envelope suitable for isolated Arduino/PLC input."""
    if beam_direction_y not in (-1, 1):
        raise ValueError("Photoeye beam direction must be -1 or +1 along Y")
    body = centered_box(16.0, 18.0, 8.0)
    body = body.cut(cylinder_z(P.m3_clearance, 12.0, (0.0, 0.0, 0.0)))
    lens = cylinder_y(
        6.0,
        4.0,
        (0.0, float(beam_direction_y) * 9.0, 0.0),
    )
    cable = cylinder_y(
        5.0,
        5.0,
        (5.0, float(-beam_direction_y) * 10.5, 0.0),
    )
    return fuse([body, lens, cable])


def add_photoeye_station(
    assembly: cq.Assembly,
    position: tuple[float, float, float],
    prefix: str,
    *,
    beam_direction_y: int = -1,
) -> None:
    """Add bracket, sensor envelope and complete M3 through-fastener stack."""
    x, y, z = position
    assembly.add(
        make_sensor_bracket().translate(position),
        name=f"{prefix}_photoeye_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    assembly.add(
        make_photoeye_envelope(beam_direction_y).translate((x + 8.0, y, z + 36.0)),
        name=f"{prefix}_diffuse_photoeye_envelope",
        color=cq.Color(0.10, 0.12, 0.14),
    )
    assembly.add(
        vendor_part("ISO4762_M3x12.step").translate((x + 8.0, y, z + 42.0)),
        name=f"{prefix}_sensor_M3x12",
        color=cq.Color(0.66, 0.68, 0.72),
    )
    assembly.add(
        vendor_part("din125_flat_washer_m3.step").translate((x + 8.0, y, z + 28.0)),
        name=f"{prefix}_sensor_washer_M3",
        color=cq.Color(0.74, 0.75, 0.78),
    )
    assembly.add(
        vendor_part("nyloc_nut_m3.step").translate((x + 8.0, y, z + 24.1)),
        name=f"{prefix}_sensor_nyloc_M3",
        color=cq.Color(0.58, 0.60, 0.63),
    )


def make_encoder_disc() -> cq.Workplane:
    disc = cylinder_y(30.0, 2.4, (0.0, 0.0, 0.0))
    disc = disc.cut(cylinder_y(4.2, 5.0, (0.0, 0.0, 0.0)))
    for index in range(20):
        angle = 2.0 * math.pi * index / 20.0
        disc = disc.cut(
            cylinder_y(
                2.6,
                5.0,
                (11.2 * math.cos(angle), 0.0, 11.2 * math.sin(angle)),
            )
        )
    return disc


def make_encoder_bracket() -> cq.Workplane:
    bracket = fuse(
        [
            centered_box(40.0, 4.0, 38.0, (0.0, 0.0, 0.0)),
            centered_box(40.0, 22.0, 4.0, (0.0, -9.0, -17.0)),
            centered_box(8.0, 18.0, 20.0, (14.0, -9.0, -9.0)),
        ]
    )
    for x in (-14.0, 14.0):
        for z in (-12.0, 12.0):
            bracket = bracket.cut(cylinder_y(P.m3_clearance, 8.0, (x, 0.0, z)))
    return bracket


def make_optical_fork_encoder_envelope() -> cq.Workplane:
    return fuse(
        [
            centered_box(16.0, 14.0, 8.0, (0.0, -7.0, 0.0)),
            centered_box(4.0, 14.0, 18.0, (-6.0, 0.0, 5.0)),
            centered_box(4.0, 14.0, 18.0, (6.0, 0.0, 5.0)),
        ]
    )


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
    sensor_y = side * (P.outer_frame_width / 2.0 + 9.0)
    add_photoeye_station(
        asm,
        (P.divert_length - 16.0, sensor_y, 82.0),
        f"{'C' if side > 0 else 'D'}_route_confirmation",
        beam_direction_y=-1 if side > 0 else 1,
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


def make_compute_cabinet() -> cq.Workplane:
    length = P.compute_cabinet_length
    width = P.compute_cabinet_width
    height = P.compute_cabinet_height
    outer = centered_box(length, width, height, (length / 2.0, 0.0, height / 2.0))
    inner = centered_box(
        length - 8.0,
        width - 8.0,
        height - 6.0,
        (length / 2.0, 0.0, height / 2.0 + 3.0),
    )
    cabinet = outer.cut(inner)
    cabinet = cabinet.cut(
        centered_box(length - 10.0, 10.0, height - 16.0, (length / 2.0, -width / 2.0 + 2.0, height / 2.0 + 2.0))
    )
    for x in range(24, int(length - 23.0), 22):
        cabinet = cabinet.cut(
            centered_box(
                12.0,
                12.0,
                2.8,
                (float(x), width / 2.0 - 1.1, height / 2.0),
            )
        )
    for x in (12.0, length - 12.0):
        for y in (-width / 2.0 + 10.0, width / 2.0 - 10.0):
            cabinet = cabinet.cut(cylinder_z(P.m4_clearance, 12.0, (x, y, 2.0)))
            cabinet = cabinet.cut(
                cylinder_z(P.heatset_m3_pilot, 12.0, (x, y, height - 2.0))
            )
    return cabinet


def make_compute_cabinet_lid() -> cq.Workplane:
    lid = centered_box(
        P.compute_cabinet_length - 4.0,
        P.compute_cabinet_width - 4.0,
        4.0,
        ((P.compute_cabinet_length - 4.0) / 2.0, 0.0, 2.0),
    )
    for x in (10.0, P.compute_cabinet_length - 14.0):
        for y in (
            -P.compute_cabinet_width / 2.0 + 10.0,
            P.compute_cabinet_width / 2.0 - 10.0,
        ):
            lid = lid.cut(cylinder_z(P.m3_clearance, 10.0, (x, y, 2.0)))
    return lid


def make_arduino_mega_envelope() -> cq.Workplane:
    board = centered_box(101.6, 53.3, 1.6, (50.8, 26.65, 0.8))
    for x, y in ((14.0, 2.5), (96.5, 2.5), (15.2, 50.8), (90.2, 50.8)):
        board = board.cut(cylinder_z(3.2, 5.0, (x, y, 0.8)))
    headers = [
        centered_box(72.0, 5.0, 9.0, (53.0, 3.0, 6.0)),
        centered_box(72.0, 5.0, 9.0, (53.0, 50.3, 6.0)),
        centered_box(16.0, 12.0, 10.0, (8.0, 10.0, 6.0)),
        centered_box(18.0, 14.0, 11.0, (92.0, 13.0, 6.5)),
    ]
    return compound([board] + headers)


def make_electronics_standoff() -> cq.Workplane:
    post = cylinder_z(7.0, 10.0, (0.0, 0.0, 5.0))
    return post.cut(cylinder_z(P.heatset_m3_pilot, 14.0, (0.0, 0.0, 5.0)))


def make_compute_tier_standoff(height: float) -> cq.Workplane:
    post = cylinder_z(7.0, height, (0.0, 0.0, height / 2.0))
    post = post.cut(cylinder_z(2.8, height + 4.0, (0.0, 0.0, height / 2.0)))
    post = post.cut(
        cylinder_z(P.heatset_m3_pilot, 5.5, (0.0, 0.0, height - 2.75))
    )
    if height >= 12.0:
        post = post.cut(
            cylinder_z(P.heatset_m3_pilot, 5.5, (0.0, 0.0, 2.75))
        )
    return post


def make_compute_tier_plate() -> cq.Workplane:
    plate = centered_box(112.0, 70.0, 3.0, (0.0, 0.0, 1.5))
    # Raspberry Pi 5 STEP mounting pattern: 58 x 49 mm, centered at X=-10.
    for x in (-29.0, 29.0):
        for y in (-24.5, 24.5):
            plate = plate.cut(cylinder_z(P.m3_clearance, 8.0, (x, y, 1.5)))
    # Outer holes support the tier plate itself.
    for x in (-51.0, 51.0):
        for y in (-30.0, 30.0):
            plate = plate.cut(cylinder_z(P.m3_clearance, 8.0, (x, y, 1.5)))
    for x in range(-30, 31, 15):
        plate = plate.cut(centered_box(8.0, 42.0, 5.0, (float(x), 0.0, 1.5)))
    return plate


def make_compute_cabinet_assembly() -> cq.Assembly:
    asm = cq.Assembly(name="RH3D-ASM-105_compute_cabinet")
    asm.add(make_compute_cabinet(), name="ventilated_compute_cabinet", color=cq.Color(0.18, 0.22, 0.28))
    asm.add(
        make_compute_cabinet_lid().translate((2.0, 0.0, P.compute_cabinet_height)),
        name="removable_compute_cabinet_lid",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    lid_fastener_index = 0
    for x in (12.0, P.compute_cabinet_length - 12.0):
        for y in (
            -P.compute_cabinet_width / 2.0 + 10.0,
            P.compute_cabinet_width / 2.0 - 10.0,
        ):
            lid_fastener_index += 1
            asm.add(
                make_heatset_insert_m3_envelope().translate(
                    (x, y, P.compute_cabinet_height - 2.75)
                ),
                name=f"compute_lid_heatset_M3_{lid_fastener_index}",
                color=cq.Color(0.72, 0.46, 0.18),
            )
            asm.add(
                vendor_part("ISO4762_M3x12.step").translate(
                    (x, y, P.compute_cabinet_height + 8.0)
                ),
                name=f"compute_lid_M3x12_{lid_fastener_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )

    arduino_origin = (12.0, -58.0, 14.0)
    asm.add(
        make_arduino_mega_envelope().translate(arduino_origin),
        name="Arduino_Mega_2560_motion_IO_envelope",
        color=cq.Color(0.06, 0.42, 0.52),
    )
    for index, (x, y) in enumerate(((14.0, 2.5), (96.5, 2.5), (15.2, 50.8), (90.2, 50.8)), start=1):
        sx = arduino_origin[0] + x
        sy = arduino_origin[1] + y
        asm.add(make_electronics_standoff().translate((sx, sy, 4.0)), name=f"Arduino_M3_standoff_{index}")
        asm.add(
            make_heatset_insert_m3_envelope().translate((sx, sy, 11.25)),
            name=f"Arduino_standoff_heatset_M3_{index}",
            color=cq.Color(0.72, 0.46, 0.18),
        )
        asm.add(
            vendor_part("ISO4762_M3x12.step").translate((sx, sy, 24.0)),
            name=f"Arduino_M3x12_{index}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
    pi = vendor_revd_part("raspberry_pi_5.step").rotate(
        (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0
    )
    pi_origin_x = 145.0
    pi_origin_y = 29.0
    plate_center_x = pi_origin_x - 10.0
    plate_center_y = pi_origin_y
    pi_holes = (
        (pi_origin_x - 39.0, pi_origin_y - 24.5),
        (pi_origin_x + 19.0, pi_origin_y - 24.5),
        (pi_origin_x - 39.0, pi_origin_y + 24.5),
        (pi_origin_x + 19.0, pi_origin_y + 24.5),
    )
    plate_supports = (
        (plate_center_x - 51.0, plate_center_y - 30.0),
        (plate_center_x + 51.0, plate_center_y - 30.0),
        (plate_center_x - 51.0, plate_center_y + 30.0),
        (plate_center_x + 51.0, plate_center_y + 30.0),
    )
    tier_schedule = (
        (7.0, 17.0),
        (31.0, 41.0),
        (55.0, 65.0),
    )
    for tier_index, (plate_base_z, pi_z) in enumerate(tier_schedule, start=1):
        asm.add(
            make_compute_tier_plate().translate(
                (plate_center_x, plate_center_y, plate_base_z)
            ),
            name=f"Pi5_ventilated_tier_plate_{tier_index}",
            color=cq.Color(0.16, 0.42, 0.62),
        )
        asm.add(
            pi.translate((pi_origin_x, pi_origin_y, pi_z)),
            name=f"Raspberry_Pi_5_CV_node_{tier_index}_cameras_{2*tier_index-1}_{2*tier_index}",
            color=cq.Color(0.08, 0.34, 0.16),
        )
        for support_index, (x, y) in enumerate(plate_supports, start=1):
            if tier_index == 1:
                standoff_height = 7.0
                standoff_start = 0.0
            else:
                standoff_height = 21.0
                standoff_start = plate_base_z - standoff_height
            asm.add(
                make_compute_tier_standoff(standoff_height).translate(
                    (x, y, standoff_start)
                ),
                name=f"Pi5_tier_{tier_index}_plate_support_{support_index}",
            )
            asm.add(
                make_heatset_insert_m3_envelope().translate(
                    (x, y, plate_base_z - 2.75)
                ),
                name=f"Pi5_tier_{tier_index}_support_heatset_M3_{support_index}",
                color=cq.Color(0.72, 0.46, 0.18),
            )
            asm.add(
                vendor_part("ISO4762_M3x12.step").translate(
                    (x, y, plate_base_z + 8.0)
                ),
                name=f"Pi5_tier_{tier_index}_support_M3x12_{support_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
        for hole_index, (x, y) in enumerate(pi_holes, start=1):
            pcb_standoff_start = plate_base_z + 3.0
            asm.add(
                make_compute_tier_standoff(7.0).translate(
                    (x, y, pcb_standoff_start)
                ),
                name=f"Pi5_node_{tier_index}_PCB_standoff_{hole_index}",
            )
            asm.add(
                make_heatset_insert_m3_envelope().translate(
                    (x, y, pi_z - 2.75)
                ),
                name=f"Pi5_node_{tier_index}_PCB_heatset_M3_{hole_index}",
                color=cq.Color(0.72, 0.46, 0.18),
            )
            asm.add(
                vendor_part("ISO4762_M3x12.step").translate((x, y, pi_z + 8.0)),
                name=f"Pi5_node_{tier_index}_PCB_M3x12_{hole_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
    # Each Pi 5 has its own fused 5.1 V converter. A single small buck is not a
    # credible source for three SBCs and would create a common brownout point.
    for converter_index, x in enumerate((22.0, 50.0, 78.0), start=1):
        asm.add(
            centered_box(20.0, 16.0, 10.0, (x, 25.0, 14.0)),
            name=f"Pi5_node_{converter_index}_24V_to_5V_DC_DC_converter_envelope",
            color=cq.Color(0.84, 0.52, 0.12),
        )
        for support_index, support_x in enumerate(
            (x - 5.0, x + 5.0), start=1
        ):
            asm.add(
                cylinder_z(6.0, 5.0, (support_x, 25.0, 6.5)),
                name=(
                    f"Pi5_DC_DC_{converter_index}_supported_standoff_"
                    f"{support_index}"
                ),
                color=cq.Color(0.18, 0.22, 0.28),
            )
    asm.add(
        centered_box(62.0, 12.0, 16.0, (50.0, 63.0, 50.0)),
        name="wall_mounted_fused_24V_distribution_sensor_LED_block",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    asm.add(
        centered_box(62.0, 12.0, 12.0, (50.0, 63.0, 28.0)),
        name="wall_mounted_fused_12V_motor_distribution_block",
        color=cq.Color(0.16, 0.16, 0.18),
    )
    asm.add(
        centered_box(40.0, 12.0, 12.0, (50.0, 63.0, 10.0)),
        name="wall_mounted_6V_high_current_servo_BEC_and_fuse_envelope",
        color=cq.Color(0.84, 0.32, 0.12),
    )
    for index, z in enumerate((36.0, 48.0), start=1):
        asm.add(
            centered_box(62.0, 25.0, 8.0, (50.0, -25.0, z)),
            name=f"PCA9685_servo_PWM_board_{index}_envelope",
            color=cq.Color(0.10, 0.42, 0.56),
        )
        support_start = 4.0 if index == 1 else 40.0
        support_height = 28.0 if index == 1 else 4.0
        for support_index, (x, y) in enumerate(
            ((25.0, -34.0), (75.0, -34.0), (25.0, -16.0), (75.0, -16.0)),
            start=1,
        ):
            asm.add(
                cylinder_z(
                    6.0,
                    support_height,
                    (x, y, support_start + support_height / 2.0),
                ),
                name=f"PCA9685_board_{index}_supported_standoff_{support_index}",
                color=cq.Color(0.18, 0.22, 0.28),
            )
    for index, y in enumerate((-45.0, -15.0), start=1):
        asm.add(
            centered_box(35.0, 25.0, 8.0, (150.0, y, 14.0)),
            name=f"TMC2209_stepper_driver_{index}_envelope",
            color=cq.Color(0.58, 0.24, 0.18),
        )
        for support_index, x in enumerate((140.0, 160.0), start=1):
            asm.add(
                cylinder_z(6.0, 6.0, (x, y, 7.0)),
                name=f"TMC2209_driver_{index}_supported_standoff_{support_index}",
                color=cq.Color(0.18, 0.22, 0.28),
            )
    asm.add(
        centered_box(52.0, 30.0, 12.0, (50.0, 55.0, 72.0)),
        name="five_port_Ethernet_PTP_switch_envelope",
        color=cq.Color(0.12, 0.18, 0.24),
    )
    for support_index, (x, z) in enumerate(
        ((30.0, 68.0), (70.0, 68.0), (30.0, 76.0), (70.0, 76.0)),
        start=1,
    ):
        asm.add(
            cylinder_y(6.0, 8.0, (x, 66.0, z)),
            name=f"PTP_switch_wall_supported_standoff_{support_index}",
            color=cq.Color(0.18, 0.22, 0.28),
        )
    add_foundation_m4_screws(
        asm,
        (
            (12.0, -P.compute_cabinet_width / 2.0 + 12.0),
            (12.0, P.compute_cabinet_width / 2.0 - 12.0),
            (
                P.compute_cabinet_length - 12.0,
                -P.compute_cabinet_width / 2.0 + 12.0,
            ),
            (
                P.compute_cabinet_length - 12.0,
                P.compute_cabinet_width / 2.0 - 12.0,
            ),
        ),
        prefix="compute_cabinet",
    )
    return asm


def make_zone_driver_pod_box() -> cq.Workplane:
    outer = centered_box(80.0, 55.0, 28.0, (40.0, 0.0, 14.0))
    inner = centered_box(74.0, 49.0, 26.0, (40.0, 0.0, 17.0))
    box = outer.cut(inner)
    for x in (8.0, 72.0):
        for y in (-23.0, 23.0):
            boss = cylinder_z(8.0, 25.0, (x, y, 15.5))
            boss = boss.cut(
                cylinder_z(P.heatset_m3_pilot, 8.0, (x, y, 25.0))
            )
            box = box.union(boss)
    for x in (8.0, 72.0):
        for side in (-1.0, 1.0):
            y = side * 32.0
            box = box.union(centered_box(20.0, 12.0, 4.0, (x, y, 2.0)))
            box = box.cut(cylinder_z(P.m4_clearance, 10.0, (x, y, 2.0)))
    return box


def make_zone_driver_pod_lid() -> cq.Workplane:
    lid = centered_box(78.0, 53.0, 3.0, (39.0, 0.0, 1.5))
    for x in (7.0, 71.0):
        for y in (-23.0, 23.0):
            lid = lid.cut(cylinder_z(P.m3_clearance, 8.0, (x, y, 1.5)))
    return lid


def make_zone_driver_pod_assembly(pod_index: int) -> cq.Assembly:
    asm = cq.Assembly(name=f"zone_driver_pod_{pod_index}")
    asm.add(
        make_zone_driver_pod_box(),
        name="supported_zone_driver_pod_box",
        color=cq.Color(0.18, 0.22, 0.28),
    )
    asm.add(
        make_zone_driver_pod_lid().translate((1.0, 0.0, 28.0)),
        name="removable_zone_driver_pod_lid",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        centered_box(45.0, 18.0, 7.0, (22.0, -15.0, 8.5)),
        name="Arduino_Nano_RS485_zone_node_envelope",
        color=cq.Color(0.06, 0.42, 0.52),
    )
    for driver_index, y in enumerate((-15.0, 12.0), start=1):
        asm.add(
            centered_box(30.0, 20.0, 6.0, (61.0, y, 8.0)),
            name=f"TB6612FNG_dual_H_bridge_{driver_index}_envelope",
            color=cq.Color(0.58, 0.24, 0.18),
        )
    asm.add(
        centered_box(30.0, 15.0, 5.0, (22.0, 12.0, 7.5)),
        name="isolated_RS485_transceiver_envelope",
        color=cq.Color(0.10, 0.32, 0.52),
    )
    asm.add(
        centered_box(18.0, 10.0, 8.0, (40.0, -1.0, 9.0)),
        name="local_fuse_and_12V_5V_buck_envelope",
        color=cq.Color(0.84, 0.52, 0.12),
    )
    lid_fastener_index = 0
    for x in (7.0, 73.0):
        for y in (-23.0, 23.0):
            lid_fastener_index += 1
            asm.add(
                make_heatset_insert_m3_envelope().translate((x, y, 25.25)),
                name=f"pod_{pod_index}_lid_heatset_M3_{lid_fastener_index}",
                color=cq.Color(0.72, 0.46, 0.18),
            )
            asm.add(
                vendor_part("ISO4762_M3x12.step").translate((x, y, 38.0)),
                name=f"pod_{pod_index}_lid_M3x12_{lid_fastener_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
    add_foundation_m4_screws(
        asm,
        (
            (8.0, -32.0),
            (8.0, 32.0),
            (72.0, -32.0),
            (72.0, 32.0),
        ),
        prefix=f"zone_driver_pod_{pod_index}",
    )
    return asm


def make_distributed_driver_pods_assembly() -> cq.Assembly:
    asm = cq.Assembly(name="RH3D-ASM-106_distributed_driver_pods")
    placements = (
        (120.0, -200.0, "A_CV"),
        (520.0, -200.0, "ACC_C_D"),
        (1050.0, -200.0, "B_TRACK2"),
        (500.0, 250.0, "C_BRANCH"),
        (1050.0, 650.0, "C_TERMINAL"),
        (600.0, -400.0, "D_BRANCH"),
        (950.0, -600.0, "D_RETURN"),
    )
    for pod_index, (x, y, scope) in enumerate(placements, start=1):
        asm.add(
            make_zone_driver_pod_assembly(pod_index),
            name=f"driver_pod_{pod_index}_{scope}",
            loc=cq.Location(cq.Vector(x, y, 0.0)),
        )
    return asm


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
    insert = cylinder_z(5.6, 5.5, (0.0, 0.0, 0.0))
    return insert.cut(cylinder_z(3.8, 7.0, (0.0, 0.0, 0.0)))


def make_heatset_insert_m3_envelope() -> cq.Workplane:
    insert = cylinder_z(4.6, 5.5, (0.0, 0.0, 0.0))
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
VENDOR_REVD_CACHE: dict[str, cq.Workplane] = {}


def vendor_part(filename: str) -> cq.Workplane:
    if filename not in VENDOR_CACHE:
        path = ROOT / "vendor" / filename
        if not path.exists():
            raise FileNotFoundError(path)
        VENDOR_CACHE[filename] = importers.importStep(str(path))
    return VENDOR_CACHE[filename]


def vendor_revd_part(filename: str) -> cq.Workplane:
    if filename not in VENDOR_REVD_CACHE:
        path = ROOT / "vendor_revD" / filename
        if not path.exists():
            raise FileNotFoundError(path)
        VENDOR_REVD_CACHE[filename] = importers.importStep(str(path))
    return VENDOR_REVD_CACHE[filename]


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


def make_branch_transfer_frame() -> cq.Workplane:
    """Cantilevered side frame; its inner bracket bolts to the divert frame."""
    length = P.side_path_length
    outer = P.outer_frame_width
    rail_y = outer / 2.0 - 3.0
    parts = [
        centered_box(length - 12.0, 6.0, 14.0, ((length + 12.0) / 2.0, rail_y, 70.0)),
        centered_box(length - 12.0, 6.0, 14.0, ((length + 12.0) / 2.0, -rail_y, 70.0)),
        centered_box(6.0, outer, 14.0, (length - 3.0, 0.0, 70.0)),
        centered_box(14.0, 18.0, 20.0, (7.0, rail_y, 70.0)),
        centered_box(14.0, 18.0, 20.0, (7.0, -rail_y, 70.0)),
        centered_box(8.0, outer - 10.0, 6.0, (length - 18.0, 0.0, 61.0)),
    ]
    for side in (-1.0, 1.0):
        y = side * (outer / 2.0 - 8.0)
        parts.extend(
            [
                centered_box(8.0, 8.0, 58.0, (length - 18.0, y, 31.0)),
                centered_box(16.0, 16.0, 4.0, (length - 18.0, y, 2.0)),
            ]
        )
    frame = fuse(parts)
    for y in (-32.0, 32.0):
        frame = frame.cut(cylinder_x(P.m3_clearance, 18.0, (7.0, y, 70.0)))
    for x in (6.0, length - 6.0):
        frame = frame.cut(cylinder_y(10.4, outer + 10.0, (x, 0.0, 76.4)))
    for side in (-1.0, 1.0):
        y = side * (outer / 2.0 - 8.0)
        frame = frame.cut(cylinder_z(P.m4_clearance, 10.0, (length - 18.0, y, 2.0)))
    return frame


def make_branch_transfer_belt_loop() -> cq.Workplane:
    length = P.side_path_length
    clear_width = P.belt_clear_width
    upper = centered_box(length - 12.0, clear_width, 1.2, (length / 2.0, 0.0, 81.4))
    lower = centered_box(length - 12.0, clear_width, 1.2, (length / 2.0, 0.0, 71.4))
    return compound(
        [
            upper,
            lower,
            cylinder_y(9.2, clear_width, (6.0, 0.0, 76.4)),
            cylinder_y(9.2, clear_width, (length - 6.0, 0.0, 76.4)),
        ]
    )


def make_powered_branch_transfer(kind: str) -> cq.Assembly:
    accent = cq.Color(0.92, 0.34, 0.18) if kind == "C" else cq.Color(0.58, 0.36, 0.88)
    asm = cq.Assembly(name=f"{kind}_powered_nosebar_transfer")
    asm.add(make_branch_transfer_frame(), name="cantilevered_supported_frame", color=cq.Color(0.18, 0.22, 0.28))
    asm.add(make_branch_transfer_belt_loop(), name="powered_transfer_belt_loop", color=accent)
    for index, x in enumerate((6.0, P.side_path_length - 6.0), start=1):
        asm.add(
            make_secondary_drum(P.belt_clear_width, P.outer_frame_width).translate((x, 0.0, 76.4)),
            name=f"transfer_drum_{index}",
            color=cq.Color(0.72, 0.74, 0.76),
        )
        asm.add(
            make_drum_shaft(P.outer_frame_width + 8.0).translate((x, 0.0, 76.4)),
            name=f"transfer_shaft_D4_{index}",
            color=cq.Color(0.48, 0.50, 0.54),
        )
        for side in (-1.0, 1.0):
            asm.add(
                make_bearing_624().translate((x, side * (P.outer_frame_width / 2.0 - 3.0), 76.4)),
                name=f"bearing_624_transfer_{index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.48, 0.50, 0.54),
            )
    motor_y = -(P.outer_frame_width / 2.0 + 8.0)
    asm.add(
        make_drive_bracket().translate((P.side_path_length - 34.0, motor_y, 0.0)),
        name="transfer_drive_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_gearmotor_envelope().translate((P.side_path_length - 34.0, motor_y, 20.0)),
        name="transfer_gearmotor_12V",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    asm.add(
        make_secondary_drive_guard(P.side_path_length, motor_y),
        name="transfer_drive_guard",
        color=cq.Color(0.92, 0.62, 0.12),
    )
    asm.add(
        make_flow_arrow(26.0, 18.0).translate((22.0, 0.0, 0.0)),
        name="transfer_motion_vector_positive_X",
        color=accent,
    )
    add_foundation_m4_screws(
        asm,
        (
            (P.side_path_length - 18.0, -P.outer_frame_width / 2.0 + 8.0),
            (P.side_path_length - 18.0, P.outer_frame_width / 2.0 - 8.0),
        ),
        prefix=f"{kind}_powered_transfer",
    )
    return asm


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


def make_t8_lead_screw(length: float) -> cq.Workplane:
    """Visible functional T8 screw with a swept helical crest."""
    core = cylinder_z(7.0, length, (0.0, 0.0, length / 2.0))
    helix = cq.Wire.makeHelix(2.0, length, 4.0)
    crest = (
        cq.Workplane("XZ")
        .center(3.8, 0.0)
        .circle(0.4)
        .sweep(helix, isFrenet=True)
    )
    threaded = core.union(crest)
    return threaded.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)


def make_centering_carriage(gap: float, side: int) -> cq.Workplane:
    wheel_axis_y = side * (gap / 2.0 + 11.0)
    bar = centered_box(
        P.branch_centering_length - 52.0,
        7.0,
        8.0,
        (P.branch_centering_length / 2.0, wheel_axis_y, 87.0),
    )
    parts = [bar]
    for x in (54.0, 106.0):
        parts.extend(
            [
                centered_box(12.0, 7.0, 30.0, (x, wheel_axis_y, 72.0)),
                centered_box(18.0, 16.0, 6.0, (x, wheel_axis_y, 60.0)),
            ]
        )
    nut_block = centered_box(26.0, 14.0, 14.0, (80.0, wheel_axis_y, 58.0))
    connector = centered_box(60.0, 8.0, 8.0, (80.0, wheel_axis_y, 63.0))
    parts.extend([nut_block, connector])
    carriage = fuse(parts)
    for x in (54.0, 106.0):
        carriage = carriage.cut(cylinder_z(P.m4_clearance, 24.0, (x, wheel_axis_y, 92.0)))
        carriage = carriage.cut(cylinder_y(5.4, 22.0, (x, wheel_axis_y, 60.0)))
    carriage = carriage.cut(cylinder_y(8.4, 22.0, (80.0, wheel_axis_y, 58.0)))
    for x in (70.0, 90.0):
        carriage = carriage.cut(cylinder_z(P.m3_clearance, 18.0, (x, wheel_axis_y, 58.0)))
    return carriage


def make_centering_bearing_block() -> cq.Workplane:
    block = centered_box(24.0, 12.0, 22.0, (0.0, 0.0, 0.0))
    block = block.cut(cylinder_y(16.4, 20.0, (0.0, 0.0, 0.0)))
    for x in (-8.0, 8.0):
        block = block.cut(cylinder_z(P.m3_clearance, 30.0, (x, 0.0, 0.0)))
    return block


def make_centering_nema_mount() -> cq.Workplane:
    base = centered_box(56.0, 44.0, 4.0, (80.0, -72.0, 2.0))
    plate = centered_box(56.0, 6.0, 84.0, (80.0, -49.0, 44.0))
    gussets = [
        centered_box(8.0, 28.0, 40.0, (56.0, -61.0, 22.0)),
        centered_box(8.0, 28.0, 40.0, (104.0, -61.0, 22.0)),
    ]
    mount = fuse([base, plate] + gussets)
    mount = mount.cut(cylinder_y(24.0, 12.0, (80.0, -49.0, 58.0)))
    for x in (64.5, 95.5):
        for z in (42.5, 73.5):
            mount = mount.cut(cylinder_y(P.m3_clearance, 12.0, (x, -49.0, z)))
    for x in (58.0, 95.0):
        mount = mount.cut(cylinder_z(P.m4_clearance, 10.0, (x, -78.0, 2.0)))
    return mount


def make_active_centering_mechanism(kind: str, gap: float) -> cq.Assembly:
    if kind not in {"C", "D"}:
        raise ValueError(kind)
    accent = cq.Color(0.92, 0.34, 0.18) if kind == "C" else cq.Color(0.58, 0.36, 0.88)
    outer_width = P.c_branch_outer_width if kind == "C" else P.d_branch_outer_width
    asm = cq.Assembly(name=f"{kind}_active_centering_gap_{gap:.0f}")
    for side in (-1, 1):
        wheel_axis_y = side * (gap / 2.0 + 11.0)
        asm.add(
            make_centering_carriage(gap, side),
            name=f"linear_carriage_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.16, 0.42, 0.62),
        )
        for wheel_index, x in enumerate((54.0, 106.0), start=1):
            asm.add(
                make_centering_wheel().translate((x, wheel_axis_y, 92.0)),
                name=f"TPU_wheel_{wheel_index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.14, 0.66, 0.42),
            )
            asm.add(
                vendor_part("iso4762_socket_head_cap_screw_m4x25.step").translate((x, wheel_axis_y, 98.0)),
                name=f"wheel_axle_M4x25_{wheel_index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            asm.add(
                vendor_part("flat_washer_normal_m4_simple.step").translate((x, wheel_axis_y, 72.5)),
                name=f"wheel_washer_M4_{wheel_index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            asm.add(
                vendor_part("nylon_locknut_m4_simple.step").translate((x, wheel_axis_y, 69.3)),
                name=f"wheel_nyloc_M4_{wheel_index}_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
    for x in (54.0, 106.0):
        asm.add(
            cylinder_y(5.0, outer_width - 8.0, (x, 0.0, 60.0)),
            name=f"ground_guide_rod_D5_x{x:.0f}",
            color=cq.Color(0.58, 0.60, 0.64),
        )
    lead_screw = make_t8_lead_screw(outer_width - 8.0).translate(
        (80.0, (outer_width - 8.0) / 2.0, 58.0)
    )
    asm.add(lead_screw, name="opposed_T8x2_lead_screw_real_helix", color=cq.Color(0.72, 0.74, 0.76))
    for side in (-1.0, 1.0):
        y = side * (outer_width / 2.0 - 6.0)
        asm.add(
            make_centering_bearing_block().translate((80.0, y, 58.0)),
            name=f"625ZZ_bearing_block_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.18, 0.22, 0.28),
        )
        bearing = vendor_revd_part("bearing_625zz.step").rotate(
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0
        )
        asm.add(
            bearing.translate((80.0, y + 2.5, 58.0)),
            name=f"bearing_625ZZ_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.48, 0.50, 0.54),
        )
    asm.add(
        make_centering_nema_mount(),
        name="supported_NEMA17_mount",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    add_foundation_m4_screws(
        asm,
        ((58.0, -78.0), (95.0, -78.0)),
        prefix=f"{kind}_centering_NEMA_mount",
    )
    motor = vendor_revd_part("nema17_l28.step").rotate(
        (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -90.0
    )
    asm.add(
        motor.translate((80.0, -outer_width / 2.0 - 34.0, 58.0)),
        name="NEMA17_centering_motor",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    pulley = vendor_revd_part("gt2_pulley_16t_bore5_w6.step").rotate(
        (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -90.0
    )
    asm.add(
        pulley.translate((80.0, -outer_width / 2.0 - 8.0, 58.0)),
        name="GT2_16T_drive_pulley",
        color=accent,
    )
    for index, (x, y) in enumerate(
        (
            (68.0, -outer_width / 2.0 + 5.0),
            (92.0, -outer_width / 2.0 + 5.0),
            (68.0, outer_width / 2.0 - 5.0),
            (92.0, outer_width / 2.0 - 5.0),
        ),
        start=1,
    ):
        asm.add(
            vendor_part("ISO4762_M3x12.step").translate((x, y, 70.0)),
            name=f"bearing_block_M3x12_{index}",
            color=cq.Color(0.66, 0.68, 0.72),
        )
    return asm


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


def make_fold_paddle(side: int, angle_deg: float) -> cq.Workplane:
    hinge_y = side * (P.d_branch_centered_width / 2.0 + 2.0)
    hinge_z = 84.0
    paddle_width = 26.0
    paddle = centered_box(68.0, paddle_width, 3.0, (P.branch_repack_length / 2.0, hinge_y + side * paddle_width / 2.0, hinge_z))
    stiffener = centered_box(58.0, 4.0, 8.0, (P.branch_repack_length / 2.0, hinge_y + side * (paddle_width - 4.0), hinge_z + 3.0))
    local = fuse([paddle, stiffener])
    return local.rotate(
        (P.branch_repack_length / 2.0, hinge_y, hinge_z),
        (P.branch_repack_length / 2.0 + 1.0, hinge_y, hinge_z),
        side * angle_deg,
    )


def make_carton_blank_magazine() -> cq.Workplane:
    length = 92.0
    parts = [
        centered_box(length, 4.0, 6.0, (length / 2.0, 0.0, 3.0)),
        centered_box(6.0, 4.0, 72.0, (3.0, 0.0, 36.0)),
        centered_box(6.0, 4.0, 72.0, (length - 3.0, 0.0, 36.0)),
        centered_box(length, 4.0, 6.0, (length / 2.0, 0.0, 69.0)),
        centered_box(16.0, 34.0, 4.0, (14.0, 0.0, 8.0)),
    ]
    magazine = fuse(parts)
    for x in (14.0, length - 14.0):
        magazine = magazine.cut(cylinder_y(P.m3_clearance, 12.0, (x, 0.0, 12.0)))
    return magazine


def make_magazine_support_stand() -> cq.Workplane:
    parts = [
        centered_box(12.0, 92.0, 8.0, (0.0, 46.0, 84.0)),
    ]
    for y in (12.0, 80.0):
        parts.extend(
            [
                centered_box(8.0, 8.0, 84.0, (0.0, y, 42.0)),
                centered_box(22.0, 22.0, 4.0, (0.0, y, 2.0)),
            ]
        )
    stand = fuse(parts)
    for y in (12.0, 80.0):
        stand = stand.cut(cylinder_z(P.m4_clearance, 10.0, (0.0, y, 2.0)))
    return stand


def make_tape_spool() -> cq.Workplane:
    roll = cylinder_y(42.0, 24.0, (0.0, 0.0, 0.0))
    core = cylinder_y(16.4, 28.0, (0.0, 0.0, 0.0))
    return roll.cut(core)


def make_tape_head_bracket() -> cq.Workplane:
    base = centered_box(38.0, 8.0, 10.0, (0.0, 0.0, 0.0))
    cheeks = [
        centered_box(8.0, 8.0, 40.0, (-15.0, 0.0, 18.0)),
        centered_box(8.0, 8.0, 40.0, (15.0, 0.0, 18.0)),
    ]
    bracket = fuse([base] + cheeks)
    for x in (-15.0, 15.0):
        bracket = bracket.cut(cylinder_y(P.m4_clearance, 14.0, (x, 0.0, 30.0)))
    return bracket


def make_hold_down_arm() -> cq.Workplane:
    arm = stadium_bar(62.0, 10.0, 6.0, (31.0, 0.0, 0.0))
    arm = arm.cut(cylinder_z(P.m4_clearance, 10.0, (4.0, 0.0, 0.0)))
    arm = arm.cut(cylinder_z(P.m4_clearance, 10.0, (58.0, 0.0, 0.0)))
    return arm


def make_fold_servo_support(
    side: int,
    *,
    plate_offset: float = 92.0,
    plate_z: float = 112.0,
) -> cq.Workplane:
    if side not in (-1, 1):
        raise ValueError("Fold-servo support side must be -1 or +1")
    servo_x = P.branch_repack_length / 2.0
    plate_y = side * plate_offset
    support = fuse(
        [
            centered_box(58.0, 4.0, 36.0, (servo_x, plate_y, plate_z)),
            centered_box(8.0, 8.0, plate_z, (servo_x - 25.0, plate_y, plate_z / 2.0)),
            centered_box(8.0, 8.0, plate_z, (servo_x + 25.0, plate_y, plate_z / 2.0)),
            centered_box(22.0, 22.0, 4.0, (servo_x - 25.0, plate_y, 2.0)),
            centered_box(22.0, 22.0, 4.0, (servo_x + 25.0, plate_y, 2.0)),
            centered_box(58.0, 8.0, 8.0, (servo_x, plate_y, plate_z - 20.0)),
        ]
    )
    for x in (servo_x - 25.0, servo_x + 25.0):
        support = support.cut(cylinder_z(P.m4_clearance, 10.0, (x, plate_y, 2.0)))
    for dx in (-25.5, 25.5):
        for dz in (-8.0, 8.0):
            support = support.cut(
                cylinder_y(
                    P.m3_clearance,
                    10.0,
                    (servo_x + dx, plate_y, plate_z + dz),
                )
            )
    return support


def make_c_banding_arm(side: int, angle_deg: float) -> cq.Workplane:
    if side not in (-1, 1):
        raise ValueError("Banding-arm side must be -1 or +1")
    pivot_x = P.branch_repack_length / 2.0
    pivot_y = side * (P.c_branch_centered_width / 2.0 + 4.0)
    pivot_z = 102.0
    arm = fuse(
        [
            centered_box(
                10.0,
                54.0,
                6.0,
                (pivot_x, pivot_y + side * 27.0, pivot_z),
            ),
            centered_box(
                18.0,
                10.0,
                12.0,
                (pivot_x, pivot_y + side * 49.0, pivot_z + 4.0),
            ),
        ]
    )
    arm = arm.cut(cylinder_x(P.m4_clearance, 14.0, (pivot_x, pivot_y, pivot_z)))
    return arm.rotate(
        (pivot_x, pivot_y, pivot_z),
        (pivot_x + 1.0, pivot_y, pivot_z),
        side * angle_deg,
    )


def make_c_strap_spool_support() -> cq.Workplane:
    support = fuse(
        [
            centered_box(22.0, 22.0, 4.0, (20.0, 78.0, 2.0)),
            centered_box(22.0, 22.0, 4.0, (40.0, 78.0, 2.0)),
            centered_box(8.0, 8.0, 132.0, (20.0, 78.0, 66.0)),
            centered_box(8.0, 8.0, 132.0, (40.0, 78.0, 66.0)),
            centered_box(28.0, 8.0, 8.0, (30.0, 78.0, 128.0)),
        ]
    )
    for x in (20.0, 40.0):
        support = support.cut(cylinder_z(P.m4_clearance, 10.0, (x, 78.0, 2.0)))
    support = support.cut(cylinder_y(5.4, 18.0, (30.0, 78.0, 136.0)))
    return support


def make_repack_mechanism(kind: str, fold_angle: float = 0.0) -> cq.Assembly:
    asm = cq.Assembly(name=f"{kind}_repack_mechanism")
    if kind == "C":
        asm.add(
            make_engraved_label("C OVERSIZE / STRAP", 142.0).translate((14.0, P.c_branch_outer_width / 2.0 - 1.0, 78.0)),
            name="oversize_strap_stabilizer_label",
            color=cq.Color(0.92, 0.34, 0.18),
        )
        accent = cq.Color(0.92, 0.34, 0.18)
        servo_screw = vendor_part("ISO4762_M3x12.step")
        servo_washer = vendor_part("din125_flat_washer_m3.step")
        servo_nut = vendor_part("nyloc_nut_m3.step")
        m4_screw = vendor_part("iso4762_socket_head_cap_screw_m4x25.step").rotate(
            (0.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            90.0,
        )
        m4_washer = vendor_part("flat_washer_normal_m4_simple.step").rotate(
            (0.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            90.0,
        )
        m4_nut = vendor_part("nylon_locknut_m4_simple.step").rotate(
            (0.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            90.0,
        )
        for side in (-1, 1):
            arm_label = "L" if side > 0 else "R"
            pivot_x = P.branch_repack_length / 2.0
            pivot_y = side * (P.c_branch_centered_width / 2.0 + 4.0)
            asm.add(
                make_c_banding_arm(side, fold_angle),
                name=f"C_moving_band_guide_arm_{arm_label}_{fold_angle:.0f}deg",
                color=accent,
            )
            asm.add(
                make_fold_servo_support(side, plate_offset=82.0),
                name=f"C_banding_servo_supported_stand_{arm_label}",
                color=cq.Color(0.18, 0.22, 0.28),
            )
            asm.add(
                make_servo_mock()
                .rotate(
                    (0.0, 0.0, 0.0),
                    (1.0, 0.0, 0.0),
                    -side * 90.0,
                )
                .translate((pivot_x, side * 48.0, 112.0)),
                name=f"MG996R_C_banding_servo_{arm_label}",
                color=cq.Color(0.12, 0.12, 0.14),
            )
            asm.add(
                m4_screw.translate((pivot_x, pivot_y, 102.0)),
                name=f"C_banding_arm_M4x25_{arm_label}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            asm.add(
                m4_washer.translate((pivot_x + 13.0, pivot_y, 102.0)),
                name=f"C_banding_arm_washer_M4_{arm_label}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            asm.add(
                m4_nut.translate((pivot_x + 17.0, pivot_y, 102.0)),
                name=f"C_banding_arm_nyloc_M4_{arm_label}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
            plate_y = side * 82.0
            fastener_index = 0
            for dx in (-25.5, 25.5):
                for dz in (-8.0, 8.0):
                    fastener_index += 1
                    angle = -side * 90.0
                    asm.add(
                        servo_screw
                        .rotate(
                            (0.0, 0.0, 0.0),
                            (1.0, 0.0, 0.0),
                            angle,
                        )
                        .translate(
                            (
                                pivot_x + dx,
                                plate_y + side * 7.0,
                                112.0 + dz,
                            )
                        ),
                        name=f"C_banding_servo_M3x12_{arm_label}_{fastener_index}",
                        color=cq.Color(0.66, 0.68, 0.72),
                    )
                    asm.add(
                        servo_washer
                        .rotate(
                            (0.0, 0.0, 0.0),
                            (1.0, 0.0, 0.0),
                            angle,
                        )
                        .translate(
                            (
                                pivot_x + dx,
                                plate_y - side * 4.0,
                                112.0 + dz,
                            )
                        ),
                        name=f"C_banding_servo_washer_M3_{arm_label}_{fastener_index}",
                        color=cq.Color(0.74, 0.75, 0.78),
                    )
                    asm.add(
                        servo_nut
                        .rotate(
                            (0.0, 0.0, 0.0),
                            (1.0, 0.0, 0.0),
                            angle,
                        )
                        .translate(
                            (
                                pivot_x + dx,
                                plate_y - side * 8.0,
                                112.0 + dz,
                            )
                        ),
                        name=f"C_banding_servo_nyloc_M3_{arm_label}_{fastener_index}",
                        color=cq.Color(0.58, 0.60, 0.63),
                    )
            add_foundation_m4_screws(
                asm,
                (
                    (pivot_x - 25.0, plate_y),
                    (pivot_x + 25.0, plate_y),
                ),
                prefix=f"C_banding_servo_support_{arm_label}",
            )
        asm.add(
            make_c_strap_spool_support(),
            name="C_strap_spool_supported_stand",
            color=cq.Color(0.18, 0.22, 0.28),
        )
        asm.add(
            make_tape_spool().translate((30.0, 70.0, 136.0)),
            name="C_strap_supply_spool",
            color=cq.Color(0.94, 0.78, 0.18),
        )
        c_spool_bearing = vendor_revd_part("bearing_625zz.step").rotate(
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            90.0,
        )
        asm.add(
            c_spool_bearing.translate((30.0, 72.5, 136.0)),
            name="C_strap_spool_bearing_625ZZ",
            color=cq.Color(0.48, 0.50, 0.54),
        )
        asm.add(
            cylinder_y(5.0, 32.0, (30.0, 70.0, 136.0)),
            name="C_strap_spool_shaft_D5",
            color=cq.Color(0.58, 0.60, 0.64),
        )
        asm.add(
            centered_box(34.0, 18.0, 18.0, (P.branch_repack_length / 2.0, 0.0, 148.0)),
            name="C_supported_tension_seal_cut_head_envelope",
            color=cq.Color(0.16, 0.42, 0.62),
        )
        asm.add(
            compound(
                [
                    centered_box(4.0, 58.0, 1.2, (P.branch_repack_length / 2.0, 0.0, 142.0)),
                    centered_box(4.0, 1.2, 50.0, (P.branch_repack_length / 2.0, -29.0, 117.0)),
                    centered_box(4.0, 1.2, 50.0, (P.branch_repack_length / 2.0, 29.0, 117.0)),
                ]
            ),
            name=f"C_strap_path_visual_{fold_angle:.0f}deg",
            color=cq.Color(0.94, 0.78, 0.18),
        )
        add_foundation_m4_screws(
            asm,
            ((20.0, 78.0), (40.0, 78.0)),
            prefix="C_strap_spool_stand",
        )
        add_photoeye_station(
            asm,
            (
                P.branch_repack_length / 2.0,
                P.c_branch_clear_width / 2.0 + 9.0,
                82.0,
            ),
            "oversize_presence",
        )
        return asm

    accent = cq.Color(0.58, 0.36, 0.88)
    m4_washer = vendor_part("flat_washer_normal_m4_simple.step").rotate(
        (0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        90.0,
    )
    m4_nut = vendor_part("nylon_locknut_m4_simple.step").rotate(
        (0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        90.0,
    )
    servo_screw = vendor_part("ISO4762_M3x12.step")
    servo_washer = vendor_part("din125_flat_washer_m3.step")
    servo_nut = vendor_part("nyloc_nut_m3.step")
    for side in (-1, 1):
        hinge_y = side * (P.d_branch_centered_width / 2.0 + 2.0)
        asm.add(
            make_fold_paddle(side, fold_angle),
            name=f"servo_fold_paddle_{'L' if side > 0 else 'R'}_{fold_angle:.0f}deg",
            color=accent,
        )
        asm.add(
            cylinder_x(4.0, 82.0, (P.branch_repack_length / 2.0, hinge_y, 84.0)),
            name=f"fold_pivot_shaft_D4_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.58, 0.60, 0.64),
        )
        pivot_x_positions = (
            P.branch_repack_length / 2.0 - 34.0,
            P.branch_repack_length / 2.0 + 34.0,
        )
        for x in pivot_x_positions:
            asm.add(
                vendor_part("iso4762_socket_head_cap_screw_m4x25.step")
                .rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 90.0)
                .translate((x, hinge_y, 84.0)),
                name=f"fold_pivot_M4x25_{'L' if side > 0 else 'R'}_{x:.0f}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            end_sign = -1.0 if x < P.branch_repack_length / 2.0 else 1.0
            asm.add(
                m4_washer.translate((x + end_sign * 13.0, hinge_y, 84.0)),
                name=f"fold_pivot_washer_M4_{'L' if side > 0 else 'R'}_{x:.0f}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            asm.add(
                m4_nut.translate((x + end_sign * 17.0, hinge_y, 84.0)),
                name=f"fold_pivot_nyloc_M4_{'L' if side > 0 else 'R'}_{x:.0f}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
        asm.add(
            make_fold_servo_support(side),
            name=f"fold_servo_supported_stand_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.18, 0.22, 0.28),
        )
        asm.add(
            make_servo_mock()
            .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -side * 90.0)
            .translate((P.branch_repack_length / 2.0, side * 58.0, 112.0)),
            name=f"MG996R_fold_servo_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.12, 0.12, 0.14),
        )
        plate_y = side * 92.0
        fastener_index = 0
        for dx in (-25.5, 25.5):
            for dz in (-8.0, 8.0):
                fastener_index += 1
                angle = -side * 90.0
                asm.add(
                    servo_screw
                    .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), angle)
                    .translate(
                        (
                            P.branch_repack_length / 2.0 + dx,
                            plate_y + side * 7.0,
                            112.0 + dz,
                        )
                    ),
                    name=f"fold_servo_M3x12_{'L' if side > 0 else 'R'}_{fastener_index}",
                    color=cq.Color(0.66, 0.68, 0.72),
                )
                asm.add(
                    servo_washer
                    .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), angle)
                    .translate(
                        (
                            P.branch_repack_length / 2.0 + dx,
                            plate_y - side * 4.0,
                            112.0 + dz,
                        )
                    ),
                    name=f"fold_servo_washer_M3_{'L' if side > 0 else 'R'}_{fastener_index}",
                    color=cq.Color(0.74, 0.75, 0.78),
                )
                asm.add(
                    servo_nut
                    .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), angle)
                    .translate(
                        (
                            P.branch_repack_length / 2.0 + dx,
                            plate_y - side * 8.0,
                            112.0 + dz,
                        )
                    ),
                    name=f"fold_servo_nyloc_M3_{'L' if side > 0 else 'R'}_{fastener_index}",
                    color=cq.Color(0.58, 0.60, 0.63),
                )
        add_foundation_m4_screws(
            asm,
            (
                (P.branch_repack_length / 2.0 - 25.0, plate_y),
                (P.branch_repack_length / 2.0 + 25.0, plate_y),
            ),
            prefix=f"fold_servo_support_{'L' if side > 0 else 'R'}",
        )
    asm.add(
        make_carton_blank_magazine()
        .rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 90.0)
        .translate((24.0, 68.0, 86.0)),
        name="spring_loaded_carton_blank_magazine",
        color=cq.Color(0.66, 0.42, 0.20),
    )
    asm.add(
        make_magazine_support_stand().translate((24.0, 68.0, 0.0)),
        name="carton_magazine_supported_stand",
        color=cq.Color(0.18, 0.22, 0.28),
    )
    add_foundation_m4_screws(
        asm,
        ((24.0, 80.0), (24.0, 148.0)),
        prefix="carton_magazine_stand",
    )
    for index in range(4):
        asm.add(
            centered_box(64.0, 0.8, 48.0, (24.0 + index * 1.4, 66.0, 118.0)),
            name=f"corrugated_blank_{index + 1}",
            color=cq.Color(0.78, 0.62, 0.38),
        )
    for side in (-1.0, 1.0):
        y = side * 57.0
        asm.add(
            make_tape_spool().translate((P.branch_repack_length - 38.0, y, 142.0)),
            name=f"tape_spool_{'top' if side > 0 else 'bottom'}",
            color=cq.Color(0.94, 0.78, 0.18),
        )
        bearing = vendor_revd_part("bearing_625zz.step").rotate(
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0
        )
        asm.add(
            bearing.translate((P.branch_repack_length - 38.0, y + 2.5, 142.0)),
            name=f"tape_spool_bearing_625ZZ_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.48, 0.50, 0.54),
        )
        asm.add(
            make_support_strut(
                (P.branch_repack_length - 38.0, y, 142.0),
                (P.branch_repack_length - 42.0, math.copysign(P.d_branch_clear_width / 2.0 + 13.0, y), 175.0),
                8.0,
            ),
            name=f"tape_spool_supported_arm_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.18, 0.22, 0.28),
        )
    asm.add(
        make_tape_head_bracket().translate((P.branch_repack_length - 44.0, 0.0, 112.0)),
        name="dual_tape_head_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        cylinder_y(18.0, P.d_branch_centered_width + 14.0, (P.branch_repack_length - 29.0, 0.0, 142.0)),
        name="spring_loaded_top_pressure_roller",
        color=cq.Color(0.14, 0.66, 0.42),
    )
    for side in (-1.0, 1.0):
        arm = make_hold_down_arm().rotate(
            (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 90.0
        )
        asm.add(
            arm.translate((P.branch_repack_length - 29.0, side * 34.0, 112.0)),
            name=f"spring_hold_down_arm_{'L' if side > 0 else 'R'}",
            color=cq.Color(0.18, 0.22, 0.28),
        )
    add_photoeye_station(
        asm,
        (
            P.branch_repack_length - 12.0,
            P.d_branch_outer_width / 2.0 + 4.0,
            82.0,
        ),
        "rectangular_envelope_exit",
    )
    return asm


def secondary_conveyor_assembly(
    length: float,
    clear_width: float,
    outer_width: float,
    name: str,
    *,
    exit_width: float | None = None,
    flow_color: cq.Color | None = None,
    motor_side: float = -1.0,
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
    motor_y = motor_side * (outer_width / 2.0 + 8.0)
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


def make_corner_transfer_frame() -> cq.Workplane:
    size = P.branch_corner_size
    half = size / 2.0
    parts = [
        centered_box(size, 6.0, 16.0, (0.0, half - 3.0, 70.0)),
        centered_box(size, 6.0, 16.0, (0.0, -half + 3.0, 70.0)),
        centered_box(6.0, size - 12.0, 16.0, (half - 3.0, 0.0, 70.0)),
        centered_box(6.0, size - 12.0, 16.0, (-half + 3.0, 0.0, 70.0)),
        centered_box(size - 4.0, 8.0, 6.0, (0.0, -half + 18.0, 61.0)),
        centered_box(size - 4.0, 8.0, 6.0, (0.0, half - 18.0, 61.0)),
        centered_box(8.0, size - 4.0, 6.0, (-half + 18.0, 0.0, 61.0)),
        centered_box(8.0, size - 4.0, 6.0, (half - 18.0, 0.0, 61.0)),
    ]
    for x in (-half + 18.0, half - 18.0):
        for y in (-half + 18.0, half - 18.0):
            parts.extend(
                [
                    centered_box(8.0, 8.0, 58.0, (x, y, 31.0)),
                    centered_box(16.0, 16.0, 4.0, (x, y, 2.0)),
                ]
            )
    frame = fuse(parts)
    for x in (-half + 18.0, half - 18.0):
        for y in (-half + 18.0, half - 18.0):
            frame = frame.cut(cylinder_z(P.m4_clearance, 10.0, (x, y, 2.0)))
    return frame


def make_corner_pop_up_belt() -> cq.Workplane:
    strips: list[cq.Workplane] = []
    for y in (-24.0, -8.0, 8.0, 24.0):
        strips.extend(
            [
                centered_box(68.0, 9.0, 1.2, (0.0, y, 82.0)),
                cylinder_y(8.0, 9.0, (-34.0, y, 78.0)),
                cylinder_y(8.0, 9.0, (34.0, y, 78.0)),
            ]
        )
    return compound(strips)


def make_powered_right_angle_transfer(turn: str) -> cq.Assembly:
    if turn not in {"left", "right"}:
        raise ValueError(turn)
    accent = cq.Color(0.96, 0.58, 0.12) if turn == "left" else cq.Color(0.58, 0.36, 0.88)
    asm = cq.Assembly(name=f"powered_corner_{turn}")
    asm.add(make_corner_transfer_frame(), name="supported_corner_frame", color=cq.Color(0.18, 0.22, 0.28))
    asm.add(make_corner_pop_up_belt(), name="four_powered_pop_up_belts", color=accent)
    for y in (-24.0, -8.0, 8.0, 24.0):
        for x in (-34.0, 34.0):
            asm.add(
                cylinder_y(8.0, 11.0, (x, y, 78.0)),
                name=f"pop_up_drum_{x:+.0f}_{y:+.0f}",
                color=cq.Color(0.72, 0.74, 0.76),
            )
    asm.add(
        make_servo_bracket().translate((-25.0, -70.0, 0.0)),
        name="supported_corner_lift_servo_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_servo_mock().translate((-25.0, -70.0, 0.0)),
        name="MG996R_eccentric_lift_servo",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    asm.add(
        make_drive_bracket().translate((25.0, -70.0, 0.0)),
        name="supported_corner_drive_bracket",
        color=cq.Color(0.16, 0.42, 0.62),
    )
    asm.add(
        make_gearmotor_envelope().translate((25.0, -70.0, 20.0)),
        name="corner_belt_gearmotor_12V",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    asm.add(
        make_flow_arrow(28.0, 18.0).translate((-36.0, 0.0, 0.0)),
        name="corner_infeed_vector_positive_X",
        color=accent,
    )
    out_arrow = make_flow_arrow(28.0, 18.0).rotate(
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        90.0 if turn == "left" else -90.0,
    )
    asm.add(
        out_arrow.translate((0.0, 0.0, 0.0)),
        name=f"corner_outfeed_vector_{'positive' if turn == 'left' else 'negative'}_Y",
        color=accent,
    )
    add_foundation_m4_screws(
        asm,
        (
            (-P.branch_corner_size / 2.0 + 18.0, -P.branch_corner_size / 2.0 + 18.0),
            (-P.branch_corner_size / 2.0 + 18.0, P.branch_corner_size / 2.0 - 18.0),
            (P.branch_corner_size / 2.0 - 18.0, -P.branch_corner_size / 2.0 + 18.0),
            (P.branch_corner_size / 2.0 - 18.0, P.branch_corner_size / 2.0 - 18.0),
        ),
        prefix=f"corner_{turn}",
    )
    add_foundation_m3_screws(
        asm,
        (
            (-37.0, -75.0),
            (-13.0, -75.0),
            (13.0, -75.0),
            (37.0, -75.0),
        ),
        prefix=f"corner_{turn}_actuators",
    )
    return asm


def make_zpa_stop_servo_stand(length: float, clear_width: float) -> cq.Workplane:
    servo_x = length - 24.0
    servo_y = -clear_width / 2.0 - 18.0
    plate_y = servo_y - 34.0
    stand = fuse(
        [
            centered_box(50.0, 22.0, 4.0, (servo_x, servo_y, 2.0)),
            centered_box(8.0, 8.0, 92.0, (servo_x - 13.0, servo_y, 46.0)),
            centered_box(8.0, 8.0, 92.0, (servo_x + 13.0, servo_y, 46.0)),
            centered_box(52.0, 8.0, 8.0, (servo_x, servo_y, 92.0)),
            centered_box(8.0, 38.0, 8.0, (servo_x - 21.0, servo_y - 17.0, 92.0)),
            centered_box(8.0, 38.0, 8.0, (servo_x + 21.0, servo_y - 17.0, 92.0)),
            centered_box(58.0, 4.0, 36.0, (servo_x, plate_y, 100.0)),
        ]
    )
    for dx in (-18.0, 18.0):
        stand = stand.cut(
            cylinder_z(P.m4_clearance, 10.0, (servo_x + dx, servo_y, 2.0))
        )
    for dx in (-25.5, 25.5):
        for dz in (-8.0, 8.0):
            stand = stand.cut(
                cylinder_y(
                    P.m3_clearance,
                    10.0,
                    (servo_x + dx, plate_y, 100.0 + dz),
                )
            )
    return stand


def make_supported_stop_gate_servo(
    length: float,
    clear_width: float,
    prefix: str,
) -> cq.Assembly:
    asm = cq.Assembly(name=f"{prefix}_supported_stop_gate_servo")
    servo_x = length - 24.0
    servo_y = -clear_width / 2.0 - 18.0
    plate_y = servo_y - 34.0
    asm.add(
        make_zpa_stop_servo_stand(length, clear_width),
        name="supported_stop_gate_servo_stand",
        color=cq.Color(0.18, 0.22, 0.28),
    )
    asm.add(
        make_servo_mock()
        .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
        .translate((servo_x, servo_y, 100.0)),
        name="MG996R_stop_gate_servo",
        color=cq.Color(0.12, 0.12, 0.14),
    )
    screw = vendor_part("ISO4762_M3x12.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    washer = vendor_part("din125_flat_washer_m3.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    nut = vendor_part("nyloc_nut_m3.step").rotate(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        90.0,
    )
    fastener_index = 0
    for dx in (-25.5, 25.5):
        for dz in (-8.0, 8.0):
            fastener_index += 1
            asm.add(
                screw.translate((servo_x + dx, plate_y - 7.0, 100.0 + dz)),
                name=f"{prefix}_servo_M3x12_{fastener_index}",
                color=cq.Color(0.66, 0.68, 0.72),
            )
            asm.add(
                washer.translate((servo_x + dx, plate_y + 4.0, 100.0 + dz)),
                name=f"{prefix}_servo_washer_M3_{fastener_index}",
                color=cq.Color(0.74, 0.75, 0.78),
            )
            asm.add(
                nut.translate((servo_x + dx, plate_y + 8.0, 100.0 + dz)),
                name=f"{prefix}_servo_nyloc_M3_{fastener_index}",
                color=cq.Color(0.58, 0.60, 0.63),
            )
    add_foundation_m4_screws(
        asm,
        (
            (servo_x - 18.0, servo_y),
            (servo_x + 18.0, servo_y),
        ),
        prefix=f"{prefix}_stop_gate_servo",
    )
    return asm


def make_zpa_sensor_stop(length: float, clear_width: float) -> cq.Assembly:
    asm = cq.Assembly(name="ZPA_sensor_stop")
    asm.add(
        make_supported_stop_gate_servo(length, clear_width, "ZPA"),
        name="complete_supported_stop_gate_actuator",
    )
    add_photoeye_station(
        asm,
        (length - 24.0, clear_width / 2.0 + 10.0, 82.0),
        "zone_occupancy",
    )
    asm.add(
        make_buffer_gate()
        .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
        .translate((length - 10.0, 0.0, 116.0)),
        name="servo_stop_gate",
        color=cq.Color(0.88, 0.28, 0.18),
    )
    return asm


def make_C_oversize_exception_route() -> cq.Assembly:
    asm = cq.Assembly(name="RH3D-ASM-110_C_oversize_exception")
    asm.add(
        make_powered_right_angle_transfer("right"),
        name="powered_turn_to_manual_lane",
        loc=cq.Location(
            cq.Vector(0.0, 0.0, 0.0),
            cq.Vector(0.0, 0.0, 1.0),
            90.0,
        ),
    )
    start_x = P.branch_corner_size / 2.0
    zone_1 = secondary_conveyor_assembly(
        P.zpa_zone_length,
        P.belt_clear_width,
        P.outer_frame_width,
        "C_oversize_ZPA_zone_1",
        flow_color=cq.Color(0.92, 0.34, 0.18),
    )
    zone_1.add(make_zpa_sensor_stop(P.zpa_zone_length, P.belt_clear_width), name="zone_1_sensor_stop")
    asm.add(zone_1, name="C_ZPA_zone_1", loc=cq.Location(cq.Vector(start_x, 0.0, 0.0)))
    zone_2 = secondary_conveyor_assembly(
        P.zpa_zone_length,
        P.belt_clear_width,
        P.outer_frame_width,
        "C_oversize_ZPA_zone_2",
        flow_color=cq.Color(0.92, 0.34, 0.18),
    )
    zone_2.add(make_zpa_sensor_stop(P.zpa_zone_length, P.belt_clear_width), name="zone_2_terminal_stop")
    asm.add(
        zone_2,
        name="C_ZPA_zone_2_manual_pick",
        loc=cq.Location(cq.Vector(start_x + P.zpa_zone_length, 0.0, 0.0)),
    )
    add_secondary_transfer_with_hardware(
        asm,
        start_x + P.zpa_zone_length,
        P.belt_clear_width,
        prefix="C_exception_zone_junction",
    )
    asm.add(
        make_engraved_label("C OVERSIZE / MANUAL PICK", 196.0).translate((start_x + 28.0, P.outer_frame_width / 2.0, 78.0)),
        name="terminal_destination_label",
        color=cq.Color(0.92, 0.34, 0.18),
    )
    return asm


def make_D_return_merge_route() -> cq.Assembly:
    asm = cq.Assembly(name="RH3D-ASM-120_D_return_merge")
    asm.add(
        make_powered_right_angle_transfer("left"),
        name="D_turn_east",
        loc=cq.Location(
            cq.Vector(0.0, 0.0, 0.0),
            cq.Vector(0.0, 0.0, 1.0),
            -90.0,
        ),
    )
    first_x = P.branch_corner_size / 2.0
    east = secondary_conveyor_assembly(
        P.d_return_east_length,
        P.belt_clear_width,
        P.outer_frame_width,
        "D_return_east_ZPA",
        flow_color=cq.Color(0.58, 0.36, 0.88),
    )
    east.add(make_zpa_sensor_stop(P.d_return_east_length, P.belt_clear_width), name="east_ZPA_sensor_stop")
    asm.add(east, name="D_return_east_ZPA", loc=cq.Location(cq.Vector(first_x, 0.0, 0.0)))
    second_corner_x = first_x + P.d_return_east_length + P.branch_corner_size / 2.0
    asm.add(
        make_powered_right_angle_transfer("left"),
        name="D_turn_north",
        loc=cq.Location(cq.Vector(second_corner_x, 0.0, 0.0)),
    )
    north_zone_length = P.d_return_north_length / P.d_return_north_zones
    for zone_index in range(P.d_return_north_zones):
        north = secondary_conveyor_assembly(
            north_zone_length,
            P.belt_clear_width,
            P.outer_frame_width,
            f"D_return_north_ZPA_{zone_index + 1}",
            flow_color=cq.Color(0.58, 0.36, 0.88),
        )
        north.add(
            make_zpa_sensor_stop(north_zone_length, P.belt_clear_width),
            name=f"north_ZPA_sensor_stop_{zone_index + 1}",
        )
        asm.add(
            north,
            name=f"D_return_north_ZPA_zone_{zone_index + 1}",
            loc=cq.Location(
                cq.Vector(
                    second_corner_x,
                    P.branch_corner_size / 2.0 + zone_index * north_zone_length,
                    0.0,
                ),
                cq.Vector(0.0, 0.0, 1.0),
                90.0,
            ),
        )
    for junction_index in range(1, P.d_return_north_zones):
        junction = cq.Assembly(name=f"D_north_junction_{junction_index}")
        add_secondary_transfer_with_hardware(
            junction,
            0.0,
            P.belt_clear_width,
            prefix=f"D_north_junction_{junction_index}",
        )
        asm.add(
            junction,
            name=f"D_north_powered_zone_junction_{junction_index}",
            loc=cq.Location(
                cq.Vector(
                    second_corner_x,
                    P.branch_corner_size / 2.0 + junction_index * north_zone_length,
                    0.0,
                ),
                cq.Vector(0.0, 0.0, 1.0),
                90.0,
            ),
        )
    merge_start = (
        second_corner_x,
        P.branch_corner_size / 2.0 + P.d_return_north_length,
    )
    merge = secondary_conveyor_assembly(
        P.d_merge_length,
        P.belt_clear_width,
        P.d_branch_outer_width,
        "D_45deg_powered_merge",
        flow_color=cq.Color(0.58, 0.36, 0.88),
        motor_side=1.0,
    )
    merge.add(make_zpa_sensor_stop(P.d_merge_length, P.belt_clear_width), name="merge_permission_gate")
    asm.add(
        merge,
        name="D_gap_controlled_45deg_merge",
        loc=cq.Location(
            cq.Vector(merge_start[0], merge_start[1], 0.0),
            cq.Vector(0.0, 0.0, 1.0),
            45.0,
        ),
    )
    asm.add(
        make_engraved_label("D ZPA RETURN / MERGE BEFORE TRACK 2", 210.0).translate((first_x + 10.0, -P.outer_frame_width / 2.0, 78.0)),
        name="D_return_function_label",
        color=cq.Color(0.58, 0.36, 0.88),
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
            "C POWERED / ZPA / OVERSIZE" if kind == "C" else "D POWERED / CENTER / REPACK",
            150.0,
        ).translate((P.side_path_length + 18.0, outer_width / 2.0, 78.0)),
        name=f"{kind}_functional_label",
        color=accent,
    )
    asm.add(
        make_powered_branch_transfer(kind),
        name=f"{kind}_powered_nosebar_transfer_from_divert",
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
    work_gap = P.centering_work_gap_c if kind == "C" else P.centering_work_gap_d
    centering.add(
        make_active_centering_mechanism(kind, work_gap),
        name=f"{kind}_active_symmetric_centering_mechanism",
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
    repack.add(
        make_repack_mechanism(kind, 78.0 if kind == "D" else 70.0),
        name=f"{kind}_{'carton_stabilizer_folded' if kind == 'D' else 'oversize_strap_stabilizer_tensioned'}",
    )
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

    input_asm = assembly_standard(P.input_length, "RH3D-ASM-010", True)
    add_photoeye_station(
        input_asm,
        (18.0, P.outer_frame_width / 2.0 + 9.0, 82.0),
        "system_entry",
    )
    assemblies["RH3D-ASM-010_input_A"] = input_asm

    assemblies["RH3D-ASM-020_cv_portal"] = make_scanner_tunnel_assembly()

    buffer_asm = assembly_standard(P.buffer_length, "RH3D-ASM-030")
    buffer_asm.add(
        make_buffer_gate()
        .rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
        .translate((P.buffer_length - 14.0, 0.0, 116.0)),
        name="metering_gate",
        color=cq.Color(0.88, 0.28, 0.18),
    )
    buffer_asm.add(
        make_supported_stop_gate_servo(
            P.buffer_length,
            P.belt_clear_width,
            "buffer_metering",
        ),
        name="complete_supported_buffer_metering_actuator",
    )
    add_photoeye_station(
        buffer_asm,
        (P.buffer_length - 42.0, 42.0, 82.0),
        "buffer_exit",
    )
    assemblies["RH3D-ASM-030_accumulator_buffer"] = buffer_asm

    assemblies["RH3D-ASM-040_divert_C_neutral"] = make_divert_assembly(1, 0.0)
    assemblies["RH3D-ASM-040_divert_C_active"] = make_divert_assembly(1, P.c_angle_deg)
    assemblies["RH3D-ASM-050_divert_D_neutral"] = make_divert_assembly(-1, 0.0)
    assemblies["RH3D-ASM-050_divert_D_active"] = make_divert_assembly(-1, -P.d_angle_deg)

    assemblies["RH3D-ASM-060_powered_center_repack_C"] = make_secondary_branch("C")
    assemblies["RH3D-ASM-070_powered_center_repack_D"] = make_secondary_branch("D")
    assemblies["RH3D-ASM-065_centering_C_open"] = make_active_centering_mechanism("C", P.centering_open_gap)
    assemblies["RH3D-ASM-065_centering_C_working"] = make_active_centering_mechanism("C", P.centering_work_gap_c)
    assemblies["RH3D-ASM-065_centering_C_service"] = make_active_centering_mechanism("C", P.centering_service_gap)
    assemblies["RH3D-ASM-066_repack_C_open"] = make_repack_mechanism("C", 0.0)
    assemblies["RH3D-ASM-066_repack_C_tensioned"] = make_repack_mechanism("C", 70.0)
    assemblies["RH3D-ASM-066_repack_C_service"] = make_repack_mechanism("C", 105.0)
    assemblies["RH3D-ASM-075_centering_D_open"] = make_active_centering_mechanism("D", P.centering_open_gap)
    assemblies["RH3D-ASM-075_centering_D_working"] = make_active_centering_mechanism("D", P.centering_work_gap_d)
    assemblies["RH3D-ASM-075_centering_D_service"] = make_active_centering_mechanism("D", P.centering_service_gap)
    assemblies["RH3D-ASM-076_repack_D_open"] = make_repack_mechanism("D", 0.0)
    assemblies["RH3D-ASM-076_repack_D_folded"] = make_repack_mechanism("D", 78.0)
    assemblies["RH3D-ASM-076_repack_D_service"] = make_repack_mechanism("D", 105.0)
    assemblies["RH3D-ASM-110_C_oversize_exception"] = make_C_oversize_exception_route()
    assemblies["RH3D-ASM-120_D_return_merge"] = make_D_return_merge_route()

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
    assemblies["RH3D-ASM-105_compute_cabinet"] = make_compute_cabinet_assembly()
    assemblies["RH3D-ASM-106_distributed_driver_pods"] = (
        make_distributed_driver_pods_assembly()
    )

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
    branch_total = (
        P.side_path_length
        + P.branch_takeaway_length
        + P.branch_centering_length
        + P.branch_repack_length
        + P.branch_outfeed_length
    )
    corner_overlap_center = branch_total - P.branch_corner_size / 2.0
    c_corner_y = P.belt_clear_width / 2.0 + corner_overlap_center
    d_corner_y = -P.belt_clear_width / 2.0 - corner_overlap_center
    full.add(
        assemblies["RH3D-ASM-110_C_oversize_exception"],
        name="C_complete_powered_route_to_oversize_manual_pick",
        loc=cq.Location(cq.Vector(c_center, c_corner_y, 0.0)),
    )
    full.add(
        assemblies["RH3D-ASM-120_D_return_merge"],
        name="D_complete_ZPA_return_and_merge_before_Track2",
        loc=cq.Location(cq.Vector(d_center, d_corner_y, 0.0)),
    )
    full.add(
        assemblies["RH3D-ASM-100_guarding_service"],
        name="guarding_and_controls",
        loc=cq.Location(cq.Vector(P.main_origin_x, -105.0, 0.0)),
    )
    full.add(
        assemblies["RH3D-ASM-105_compute_cabinet"],
        name="Arduino_motion_and_RaspberryPi_CV_compute_cabinet",
        loc=cq.Location(cq.Vector(P.main_origin_x + 190.0, -300.0, 0.0)),
    )
    full.add(
        assemblies["RH3D-ASM-106_distributed_driver_pods"],
        name="seven_distributed_RS485_four_motor_driver_pods",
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
            (
                P.branch_corner_size / 2.0 + 1.5 * P.zpa_zone_length,
                0.0,
                99.0,
            ),
        )
        full.add(
            product,
            name="route_C_oversize_product_supported_in_terminal_ZPA_zone",
            loc=cq.Location(cq.Vector(c_center, c_corner_y, 0.0)),
            color=cq.Color(0.92, 0.46, 0.12),
        )
    elif route == "D":
        merge_x = P.branch_corner_size / 2.0 + P.d_return_east_length + P.branch_corner_size / 2.0
        merge_y = P.branch_corner_size / 2.0 + P.d_return_north_length
        product = centered_box(42.0, 34.0, 34.0, (28.0, 0.0, 99.0))
        full.add(
            product,
            name="route_D_stabilized_rectangular_product_supported_on_merge",
            loc=cq.Location(
                cq.Vector(d_center + merge_x, d_corner_y + merge_y, 0.0),
                cq.Vector(0.0, 0.0, 1.0),
                45.0,
            ),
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


def make_master_full_detail_assembly(
    canonical_full: cq.Assembly,
) -> cq.Assembly:
    """Wrap the canonical exact system in an unambiguous master root.

    The master deliberately contains one physically possible pose of every
    installed component. Alternative open/active/service states remain in
    their own STEP files; stacking them at the same coordinates would create
    false duplicate hardware and geometric collisions.
    """

    master = cq.Assembly(name="RH3D-ASM-000-MASTER-FULL-DETAIL")
    master.add(
        canonical_full,
        name="RH3D_COMPLETE_EXACT_SYSTEM_CANONICAL_WORKING_STATE",
    )
    return master


def file_sha256(path: Path, chunk_size: int = 8 * 1024 * 1024) -> str:
    """Hash large CAD artifacts without loading the full file into RAM."""

    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(chunk_size), b""):
            digest.update(chunk)
    return digest.hexdigest()


def make_review_lod_assembly() -> cq.Assembly:
    """Coordinate-faithful lightweight assembly for visual review and Shapr3D."""

    asm = cq.Assembly(name="RH3D-ASM-000-full-pipeline-LOD")
    belt_z = P.table_surface_z - 1.5
    rail_z = P.table_surface_z + 6.0
    foot_z = 39.0

    def add_straight(
        name: str,
        origin: tuple[float, float],
        length: float,
        angle_deg: float,
        color: cq.Color,
        *,
        clear_width: float = P.belt_clear_width,
        outer_width: float = P.outer_frame_width,
        with_legs: bool = True,
    ) -> None:
        segment = cq.Assembly(name=name)
        segment.add(
            centered_box(length, clear_width, 3.0, (length / 2.0, 0.0, belt_z)),
            name=f"{name}_powered_belt",
            color=color,
        )
        for side in (-1.0, 1.0):
            segment.add(
                centered_box(
                    length,
                    5.0,
                    18.0,
                    (length / 2.0, side * (outer_width / 2.0 - 2.5), rail_z),
                ),
                name=f"{name}_side_rail_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.28, 0.31, 0.35),
            )
        if with_legs:
            leg_positions = (18.0, length - 18.0) if length >= 70.0 else (length / 2.0,)
            for leg_index, local_x in enumerate(leg_positions, start=1):
                for side in (-1.0, 1.0):
                    segment.add(
                        centered_box(
                            8.0,
                            8.0,
                            78.0,
                            (
                                local_x,
                                side * (outer_width / 2.0 - 9.0),
                                foot_z,
                            ),
                        ),
                        name=f"{name}_supported_leg_{leg_index}_{'L' if side > 0 else 'R'}",
                        color=cq.Color(0.18, 0.21, 0.24),
                    )
        asm.add(
            segment,
            name=name,
            loc=cq.Location(
                cq.Vector(origin[0], origin[1], 0.0),
                cq.Vector(0.0, 0.0, 1.0),
                angle_deg,
            ),
        )

    def add_corner(
        name: str,
        center: tuple[float, float],
        color: cq.Color,
    ) -> None:
        corner = cq.Assembly(name=name)
        corner.add(
            centered_box(
                P.branch_corner_size,
                P.branch_corner_size,
                3.0,
                (0.0, 0.0, belt_z),
            ),
            name=f"{name}_four_belt_pop_up_transport_surface",
            color=color,
        )
        for axis in (-1.0, 1.0):
            corner.add(
                centered_box(
                    P.branch_corner_size,
                    5.0,
                    18.0,
                    (0.0, axis * (P.branch_corner_size / 2.0 - 2.5), rail_z),
                ),
                name=f"{name}_rail_Y_{'P' if axis > 0 else 'N'}",
                color=cq.Color(0.28, 0.31, 0.35),
            )
            corner.add(
                centered_box(
                    5.0,
                    P.branch_corner_size,
                    18.0,
                    (axis * (P.branch_corner_size / 2.0 - 2.5), 0.0, rail_z),
                ),
                name=f"{name}_rail_X_{'P' if axis > 0 else 'N'}",
                color=cq.Color(0.28, 0.31, 0.35),
            )
        for dx in (-32.0, 32.0):
            for dy in (-32.0, 32.0):
                corner.add(
                    centered_box(8.0, 8.0, 78.0, (dx, dy, foot_z)),
                    name=f"{name}_supported_leg_{int(dx)}_{int(dy)}",
                    color=cq.Color(0.18, 0.21, 0.24),
                )
        asm.add(
            corner,
            name=name,
            loc=cq.Location(cq.Vector(center[0], center[1], 0.0)),
        )

    # One visually quiet foundation slab represents the exact 8x8 tiled foundation.
    asm.add(
        centered_box(
            P.foundation_tiles_x * P.foundation_panel_length,
            P.foundation_tiles_y * P.foundation_panel_width,
            P.foundation_thickness,
            (
                P.foundation_tiles_x * P.foundation_panel_length / 2.0,
                P.foundation_y_offset,
                -P.foundation_thickness / 2.0,
            ),
        ),
        name="LOD_only_common_8x8_foundation_envelope",
        color=cq.Color(0.38, 0.28, 0.20, 0.28),
    )

    main_colors = (
        cq.Color(0.20, 0.62, 0.78),
        cq.Color(0.12, 0.54, 0.72),
        cq.Color(0.18, 0.66, 0.62),
        cq.Color(0.92, 0.34, 0.18),
        cq.Color(0.58, 0.36, 0.88),
        cq.Color(0.20, 0.68, 0.40),
        cq.Color(0.14, 0.42, 0.72),
    )
    module_sequence = (
        ("A_input", P.input_length),
        ("CV_six_side_scanner", P.cv_length),
        ("ACC_ZPA_buffer", P.buffer_length),
        ("C_divert", P.divert_length),
        ("D_divert", P.divert_length),
        ("B_centering", P.b_centering_length),
        ("ROBOZON_Track2_interface", P.external_sorter_interface_length),
    )
    module_starts: dict[str, float] = {}
    x = P.main_origin_x
    for (name, length), color in zip(module_sequence, main_colors):
        module_starts[name] = x
        add_straight(name, (x, 0.0), length, 0.0, color)
        x += length

    # Scanner tunnel: six camera bodies and an explicit lower optical window.
    scanner_x0 = module_starts["CV_six_side_scanner"]
    scanner_center_x = scanner_x0 + P.cv_length / 2.0
    scanner_frame_color = cq.Color(0.88, 0.28, 0.18)
    for portal_index, local_x in enumerate((-76.0, 76.0), start=1):
        for side in (-1.0, 1.0):
            asm.add(
                centered_box(
                    8.0,
                    8.0,
                    195.0,
                    (scanner_center_x + local_x, side * 67.0, 97.5),
                ),
                name=f"scanner_portal_{portal_index}_column_{'L' if side > 0 else 'R'}",
                color=scanner_frame_color,
            )
        asm.add(
            centered_box(
                8.0,
                142.0,
                8.0,
                (scanner_center_x + local_x, 0.0, 191.0),
            ),
            name=f"scanner_portal_{portal_index}_top_beam",
            color=scanner_frame_color,
        )
    asm.add(
        centered_box(160.0, 8.0, 8.0, (scanner_center_x, 67.0, 190.0)),
        name="scanner_upper_longitudinal_member_L",
        color=scanner_frame_color,
    )
    asm.add(
        centered_box(160.0, 8.0, 8.0, (scanner_center_x, -67.0, 190.0)),
        name="scanner_upper_longitudinal_member_R",
        color=scanner_frame_color,
    )
    camera_positions = (
        (scanner_center_x, 0.0, 174.0),
        (scanner_center_x, 0.0, 24.0),
        (scanner_center_x - 42.0, 62.0, 118.0),
        (scanner_center_x + 42.0, -62.0, 118.0),
        (scanner_center_x - 42.0, -62.0, 118.0),
        (scanner_center_x + 42.0, 62.0, 118.0),
    )
    for index, position in enumerate(camera_positions, start=1):
        asm.add(
            centered_box(28.0, 10.0, 22.0, position),
            name=f"scanner_camera_{index}_coverage_side",
            color=cq.Color(0.10, 0.12, 0.14),
        )
    asm.add(
        centered_box(
            P.scanner_window_length,
            P.belt_clear_width,
            1.0,
            (scanner_center_x, 0.0, P.table_surface_z - 1.0),
        ),
        name="scanner_bottom_optical_window_between_powered_belts",
        color=cq.Color(0.84, 0.88, 0.92),
    )

    c_center = module_starts["C_divert"] + P.divert_length / 2.0
    d_center = module_starts["D_divert"] + P.divert_length / 2.0
    branch_lengths = (
        ("powered_nosebar", P.side_path_length),
        ("takeaway", P.branch_takeaway_length),
        ("active_centering", P.branch_centering_length),
        ("inspection_or_repack", P.branch_repack_length),
        ("outfeed", P.branch_outfeed_length),
    )
    for kind, center_x, direction, color in (
        ("C", c_center, 1.0, cq.Color(0.92, 0.34, 0.18)),
        ("D", d_center, -1.0, cq.Color(0.58, 0.36, 0.88)),
    ):
        branch_offset = 0.0
        for stage_name, stage_length in branch_lengths:
            add_straight(
                f"{kind}_{stage_name}",
                (
                    center_x,
                    direction * (P.belt_clear_width / 2.0 + branch_offset),
                ),
                stage_length,
                90.0 * direction,
                color,
                outer_width=(
                    P.c_branch_outer_width if kind == "C" else P.d_branch_outer_width
                ),
            )
            branch_offset += stage_length
        # Active centering carriages and the D folding/tape cell remain readable in LOD.
        centering_y = direction * (
            P.belt_clear_width / 2.0
            + P.side_path_length
            + P.branch_takeaway_length
            + P.branch_centering_length / 2.0
        )
        for side in (-1.0, 1.0):
            asm.add(
                centered_box(
                    42.0,
                    8.0,
                    38.0,
                    (
                        center_x + side * 23.0,
                        centering_y,
                        P.table_surface_z + 18.0,
                    ),
                ),
                name=f"{kind}_symmetric_centering_carriage_{'L' if side > 0 else 'R'}",
                color=cq.Color(0.18, 0.72, 0.38),
            )
        repack_y = direction * (
            P.belt_clear_width / 2.0
            + P.side_path_length
            + P.branch_takeaway_length
            + P.branch_centering_length
            + P.branch_repack_length / 2.0
        )
        asm.add(
            centered_box(
                118.0,
                8.0,
                116.0,
                (center_x - 49.0, repack_y, 58.0),
            ),
            name=f"{kind}_{'carton_fold_and_tape_cell' if kind == 'D' else 'oversize_inspection_cell'}_L",
            color=color,
        )
        asm.add(
            centered_box(
                118.0,
                8.0,
                116.0,
                (center_x + 49.0, repack_y, 58.0),
            ),
            name=f"{kind}_{'carton_fold_and_tape_cell' if kind == 'D' else 'oversize_inspection_cell'}_R",
            color=color,
        )

    branch_total = (
        P.side_path_length
        + P.branch_takeaway_length
        + P.branch_centering_length
        + P.branch_repack_length
        + P.branch_outfeed_length
    )
    c_corner_y = (
        P.belt_clear_width / 2.0
        + branch_total
        - P.branch_corner_size / 2.0
    )
    d_corner_y = -c_corner_y

    # C ends in two controlled powered zones for oversize/manual pick.
    add_corner(
        "C_powered_right_angle_pop_up_transfer",
        (c_center, c_corner_y),
        cq.Color(0.92, 0.34, 0.18),
    )
    add_straight(
        "C_ZPA_manual_pick_zone_1",
        (c_center + P.branch_corner_size / 2.0, c_corner_y),
        P.zpa_zone_length,
        0.0,
        cq.Color(0.92, 0.34, 0.18),
    )
    add_straight(
        "C_ZPA_manual_pick_zone_2",
        (
            c_center + P.branch_corner_size / 2.0 + P.zpa_zone_length,
            c_corner_y,
        ),
        P.zpa_zone_length,
        0.0,
        cq.Color(0.92, 0.34, 0.18),
    )

    # D forms a U-return with independent ZPA zones and a controlled 45 degree merge.
    add_corner(
        "D_powered_corner_to_east",
        (d_center, d_corner_y),
        cq.Color(0.58, 0.36, 0.88),
    )
    d_east_x = d_center + P.branch_corner_size / 2.0
    add_straight(
        "D_return_east_ZPA",
        (d_east_x, d_corner_y),
        P.d_return_east_length,
        0.0,
        cq.Color(0.58, 0.36, 0.88),
    )
    d_north_x = d_east_x + P.d_return_east_length + P.branch_corner_size / 2.0
    add_corner(
        "D_powered_corner_to_north",
        (d_north_x, d_corner_y),
        cq.Color(0.58, 0.36, 0.88),
    )
    north_zone_length = P.d_return_north_length / P.d_return_north_zones
    for zone_index in range(P.d_return_north_zones):
        add_straight(
            f"D_return_north_ZPA_zone_{zone_index + 1}",
            (
                d_north_x,
                d_corner_y + P.branch_corner_size / 2.0 + zone_index * north_zone_length,
            ),
            north_zone_length,
            90.0,
            cq.Color(0.58, 0.36, 0.88),
        )
    merge_start = (
        d_north_x,
        d_corner_y + P.branch_corner_size / 2.0 + P.d_return_north_length,
    )
    add_straight(
        "D_gap_controlled_45deg_merge_before_Track2",
        merge_start,
        P.d_merge_length,
        45.0,
        cq.Color(0.58, 0.36, 0.88),
        outer_width=P.d_branch_outer_width,
    )

    # Simple sorter guard envelope makes the Track-3/Track-2 system boundary explicit.
    sorter_x0 = module_starts["ROBOZON_Track2_interface"]
    sorter_center_x = sorter_x0 + P.external_sorter_interface_length / 2.0
    for portal_x in (
        sorter_x0 + 10.0,
        sorter_center_x,
        sorter_x0 + P.external_sorter_interface_length - 10.0,
    ):
        asm.add(
            centered_box(
                10.0,
                P.external_sorter_width,
                12.0,
                (portal_x, 0.0, P.external_sorter_height - 6.0),
            ),
            name=f"ROBOZON_Track2_guard_portal_{int(portal_x)}",
            color=cq.Color(0.10, 0.30, 0.58),
        )
    asm.add(
        centered_box(
                P.compute_cabinet_length,
                P.compute_cabinet_width,
                P.compute_cabinet_height,
                (
                P.main_origin_x + 190.0 + P.compute_cabinet_length / 2.0,
                -300.0,
                P.compute_cabinet_height / 2.0,
            ),
        ),
        name="LOD_compute_cabinet_3xPi5_Arduino_PTP",
        color=cq.Color(0.18, 0.22, 0.28),
    )
    for pod_index, (pod_x, pod_y) in enumerate(
        (
            (120.0, -200.0),
            (520.0, -200.0),
            (1050.0, -200.0),
            (500.0, 250.0),
            (1050.0, 650.0),
            (600.0, -400.0),
            (950.0, -600.0),
        ),
        start=1,
    ):
        asm.add(
            centered_box(80.0, 76.0, 31.0, (pod_x + 40.0, pod_y, 15.5)),
            name=f"LOD_distributed_four_motor_driver_pod_{pod_index}",
            color=cq.Color(0.16, 0.42, 0.62),
        )
    return asm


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


def collect_foundation_anchor_records(
    assembly: cq.Assembly,
    fastener: str,
) -> list[dict[str, object]]:
    token = f"foundation_{fastener}"
    records: list[dict[str, object]] = []

    def walk(
        node: cq.Assembly,
        parent_location: cq.Location,
        path: tuple[str, ...],
    ) -> None:
        location = parent_location * node.loc
        current_path = path + (node.name,)
        if node.obj is not None and not node.children and token in node.name:
            shape = node.obj.val().moved(location)
            bb = shape.BoundingBox()
            records.append(
                {
                    "object_path": "/".join(current_path),
                    "x_mm": round((bb.xmin + bb.xmax) / 2.0, 4),
                    "y_mm": round((bb.ymin + bb.ymax) / 2.0, 4),
                }
            )
        for child in node.children:
            walk(child, location, current_path)

    walk(assembly, cq.Location(), ())
    return sorted(
        records,
        key=lambda row: (
            float(row["x_mm"]),
            float(row["y_mm"]),
            str(row["object_path"]),
        ),
    )


def hardware_category(name: str) -> str | None:
    token = name.lower()
    rules = (
        ("HEATSET_M3", "heatset_m3"),
        ("HEATSET_M4", "heatset_m4"),
        ("SCREW_M3X12", "m3x12"),
        ("SCREW_M4X12", "m4x12"),
        ("SCREW_M4X25", "m4x25"),
        ("WASHER_M3", "washer_m3"),
        ("WASHER_M4", "washer_m4"),
        ("NYLOC_M3", "nyloc_m3"),
        ("NYLOC_M4", "nyloc_m4"),
        ("BEARING_624ZZ", "bearing_624"),
        ("BEARING_625ZZ", "bearing_625"),
        ("OPTICAL_ENCODER", "incremental_optical_fork_encoder_envelope"),
        ("PHOTOEYE", "diffuse_photoeye_envelope"),
        ("MG996R_SERVO", "mg996r"),
        ("DC_GEARMOTOR", "gearmotor"),
        ("NEMA17", "nema17_centering_motor"),
        ("GT2_16T", "gt2_16t"),
        ("RASPBERRY_PI_5", "raspberry_pi_5"),
        ("CAMERA_MODULE_3_WIDE", "camera_module_3_wide"),
        ("ARDUINO_MEGA", "arduino_mega"),
        ("EMERGENCY_STOP", "emergency_stop_button"),
        ("STEEL_SHAFT_D4", "shaft_d4"),
        ("LED_PANEL", "diffuse_led_panel"),
        ("DC_DC_24V_5V", "24v_to_5v"),
        ("FUSED_24V_DISTRIBUTION", "fused_24v_distribution"),
        ("FUSED_12V_DISTRIBUTION", "fused_12v_motor_distribution"),
        ("SERVO_6V_BEC", "6v_high_current_servo_bec"),
        ("PCA9685_SERVO_PWM", "pca9685_servo_pwm"),
        ("TMC2209_STEPPER_DRIVER", "tmc2209_stepper_driver"),
        ("ETHERNET_PTP_SWITCH", "ethernet_ptp_switch"),
        ("ARDUINO_NANO_ZONE_NODE", "arduino_nano_rs485_zone_node"),
        ("TB6612FNG_DUAL_H_BRIDGE", "tb6612fng_dual_h_bridge"),
        ("ISOLATED_RS485", "isolated_rs485_transceiver"),
        ("LOCAL_FUSE_BUCK", "local_fuse_and_12v_5v_buck"),
    )
    for category, substring in rules:
        if substring in token:
            return category
    return None


def collect_hardware_ledger(
    assembly: cq.Assembly,
) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []

    def walk(
        node: cq.Assembly,
        parent_location: cq.Location,
        path: tuple[str, ...],
    ) -> None:
        location = parent_location * node.loc
        current_path = path + (node.name,)
        if node.obj is not None and not node.children:
            category = hardware_category(node.name)
            if category is not None:
                shape = node.obj.val().moved(location)
                bb = shape.BoundingBox()
                rows.append(
                    {
                        "category": category,
                        "object_path": "/".join(current_path),
                        "x_mm": round((bb.xmin + bb.xmax) / 2.0, 4),
                        "y_mm": round((bb.ymin + bb.ymax) / 2.0, 4),
                        "z_mm": round((bb.zmin + bb.zmax) / 2.0, 4),
                    }
                )
        for child in node.children:
            walk(child, location, current_path)

    walk(assembly, cq.Location(), ())
    return sorted(
        rows,
        key=lambda row: (
            str(row["category"]),
            str(row["object_path"]),
        ),
    )


def write_hardware_ledger(canonical_assembly: cq.Assembly) -> dict[str, int]:
    rows = collect_hardware_ledger(canonical_assembly)
    summary: dict[str, int] = {}
    for row in rows:
        category = str(row["category"])
        summary[category] = summary.get(category, 0) + 1
    path = BOM_DIR / f"RH3D_hardware_ledger_rev{REVISION}.csv"
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(
            handle,
            fieldnames=("category", "object_path", "x_mm", "y_mm", "z_mm"),
        )
        writer.writeheader()
        writer.writerows(rows)
    (BOM_DIR / f"RH3D_hardware_summary_rev{REVISION}.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return summary


def make_part_records(
    m4_anchor_positions: Iterable[tuple[float, float]] = (),
    m3_anchor_positions: Iterable[tuple[float, float]] = (),
) -> list[PartRecord]:
    records = [
        PartRecord("RH3D-PRT-001", "main_transfer_bridge", 6, "PETG", "FDM", "плашмя", "нет", "ASM-000", make_transfer_plate(), "по 0.3 мм с каждой стороны перехода"),
        PartRecord("RH3D-PRT-002", "gearmotor_drive_bracket", 28, "PETG", "FDM", "основанием вниз", "локально", "ASM-010/020/030/060/070/080/090/110/120", make_drive_bracket(), "25 зонных приводов + 3 угловых стола; M3 к основанию"),
        PartRecord("RH3D-PRT-003", "main_conveyor_drum_10x69_bore4p2", 14, "PETG", "FDM", "ось вертикально", "обод", "ASM-010/020/030/080/090", make_conveyor_drum(), "односолидный барабан; отверстие Ø4.2 под покупной стальной вал Ø4"),
        PartRecord("RH3D-PRT-004", "main_drive_guard_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-010", make_drive_belt_guard(P.input_length), "кожух вертикальной передачи"),
        PartRecord("RH3D-PRT-005", "main_drive_guard_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-030", make_drive_belt_guard(P.buffer_length), "кожух вертикальной передачи накопителя"),
        PartRecord("RH3D-PRT-005B", "scanner_drive_guard_83", 2, "PETG", "FDM", "на боку", "локально", "ASM-020", make_secondary_drive_guard((P.cv_length - P.scanner_window_length) / 2.0, -(P.outer_frame_width / 2.0 + 8.0)), "два независимых привода вокруг нижнего оптического окна"),
        PartRecord("RH3D-PRT-006", "main_drive_guard_200", 1, "PETG", "FDM", "на боку", "локально", "ASM-080", make_drive_belt_guard(P.b_centering_length), "кожух вертикальной передачи"),
        PartRecord("RH3D-PRT-007", "external_drive_guard_200", 2, "PETG", "FDM", "на боку", "локально", "ASM-090", make_drive_belt_guard(200.0), "два интерфейсных конвейера Track 2"),
        PartRecord("RH3D-PRT-009", "foundation_joiner_plate_32x12", 112, "PETG", "FDM", "плашмя", "нет", "ASM-005", make_foundation_joiner_plate(), "по одной планке на каждый внутренний стык 8x8; два M4 heat-set"),
        PartRecord("RH3D-PRT-011", "frame_input_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-010", make_standard_frame(P.input_length), "4 периметра, 30% gyroid"),
        PartRecord("RH3D-PRT-012", "deck_input_180", 1, "PETG", "FDM", "плашмя", "нет", "ASM-010", make_deck(P.input_length), "канал 65 мм"),
        PartRecord("RH3D-PRT-013", "input_nose", 1, "PETG", "FDM", "плашмя", "нет", "ASM-010", make_input_nose(), "переход без ступени"),
        PartRecord("RH3D-PRT-021", "frame_cv_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-020", make_standard_frame(P.cv_length), "модульные M3 стыки"),
        PartRecord("RH3D-PRT-022", "scanner_deck_half_83", 2, "PETG", "FDM", "плашмя", "нет", "ASM-020", make_secondary_deck((P.cv_length - P.scanner_window_length) / 2.0, P.belt_clear_width), "две независимые ленты с нижним оптическим окном 24 мм"),
        PartRecord("RH3D-PRT-023", "six_side_scanner_tunnel_frame", 1, "PETG", "FDM", "на боку", "локально", "ASM-020", make_scanner_tunnel_frame(), "шестисторонняя рама; четыре M4 основания"),
        PartRecord("RH3D-PRT-024", "scanner_camera_carrier_slotted", 6, "PETG", "FDM", "задней стенкой вниз", "локально", "ASM-020", make_scanner_camera_carrier(), "регулируемая M3 посадка Camera Module 3 Wide"),
        PartRecord("RH3D-PRT-025", "scanner_LED_diffuser_panel", 3, "PLA", "FDM", "плашмя", "нет", "ASM-020", make_scanner_led_panel(), "матовая вставка и M3 крепления"),
        PartRecord("RH3D-PRT-026", "scanner_bottom_optical_window_frame", 1, "PETG", "FDM", "плашмя", "нет", "ASM-020", make_scanner_bottom_window_frame(), "окно нижней камеры между двумя nosebar-лентами"),
        PartRecord("RH3D-PRT-027", "scanner_bottom_camera_cradle", 1, "PETG", "FDM", "на боку", "локально", "ASM-020", make_scanner_bottom_cradle(), "жёсткая опора нижней камеры от рамы окна"),
        PartRecord("RH3D-PRT-031", "frame_buffer_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-030", make_standard_frame(P.buffer_length), "буфер 140 мм"),
        PartRecord("RH3D-PRT-032", "deck_buffer_140", 1, "PETG", "FDM", "плашмя", "нет", "ASM-030", make_deck(P.buffer_length), "непрерывная опора"),
        PartRecord("RH3D-PRT-033", "metering_gate", 1, "PETG", "FDM", "плашмя", "нет", "ASM-030", make_buffer_gate(), "M4 pivot, M3 link"),
        PartRecord("RH3D-PRT-034", "photo_sensor_bracket", 16, "PETG", "FDM", "на боку", "нет", "ASM-010/020/030/040/050/060/070/110/120", make_sensor_bracket(), "16 одинаковых станций; M3 through-fastener"),
        PartRecord("RH3D-PRT-041", "divert_frame_C", 1, "PETG", "FDM", "на боку", "локально", "ASM-040", make_divert_frame(1), "активный выход +Y"),
        PartRecord("RH3D-PRT-042", "steering_cassette_frame", 12, "PETG", "FDM", "роликовой стороной вверх", "локально", "ASM-040/050", make_cassette_frame(), "шесть кассет на модуль; pivot Ø8/8.4, M4 retention"),
        PartRecord("RH3D-PRT-043", "roller_body_8x64", 36, "PETG", "FDM", "ось вертикально", "обод", "ASM-040/050", make_roller_body(), "face 64 мм соразмерен ленте 65 мм; bore 2.4 for Ø2 axle"),
        PartRecord("RH3D-PRT-044", "crank_C", 6, "PETG", "FDM", "плашмя", "нет", "ASM-040", make_crank(1), "keyed Ø8.4, M3 link"),
        PartRecord("RH3D-PRT-045", "synchronizing_tie_bar", 2, "PETG", "FDM", "плашмя", "нет", "ASM-040/050", make_tie_bar(), "M3 pivot holes"),
        PartRecord("RH3D-PRT-046", "servo_bracket_MG996R", 5, "PETG", "FDM", "основанием вниз", "локально", "ASM-040/050/110/120", make_servo_bracket(), "divert C/D и три угловых pop-up стола"),
        PartRecord("RH3D-PRT-047", "servo_drive_link", 2, "PETG", "FDM", "плашмя", "нет", "ASM-040/050", make_servo_drive_link(1, 0.0), "M3 shoulder joints, 0.4 мм axial play"),
        PartRecord("RH3D-PRT-051", "divert_frame_D", 1, "PETG", "FDM", "на боку", "локально", "ASM-050", make_divert_frame(-1), "активный выход -Y"),
        PartRecord("RH3D-PRT-054", "crank_D", 6, "PETG", "FDM", "плашмя", "нет", "ASM-050", make_crank(-1), "mirrored keyed crank"),
        PartRecord("RH3D-PRT-061", "powered_nosebar_transfer_frame", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_branch_transfer_frame(), "C/D: консольная рама отдельной приводной ленты 65 мм"),
        PartRecord("RH3D-PRT-062", "secondary_frame_C_180", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_takeaway_length, P.c_branch_outer_width), "takeaway, четыре опоры"),
        PartRecord("RH3D-PRT-063", "secondary_frame_C_160", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_centering_length, P.c_branch_outer_width), "центрирование, четыре опоры"),
        PartRecord("RH3D-PRT-064", "secondary_frame_C_170", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_repack_length, P.c_branch_outer_width), "доупаковка, четыре опоры"),
        PartRecord("RH3D-PRT-065", "secondary_frame_C_140", 1, "PETG", "FDM", "на боку", "локально", "ASM-060", make_secondary_frame(P.branch_outfeed_length, P.c_branch_outer_width), "выход, четыре опоры"),
        PartRecord("RH3D-PRT-066", "secondary_deck_C_takeaway", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_takeaway_length, P.c_branch_clear_width), "прямые борта 82 мм"),
        PartRecord("RH3D-PRT-067", "secondary_deck_C_centering", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_centering_length, P.c_branch_clear_width, exit_width=P.c_branch_centered_width), "воронка 82→60 мм; проходит максимальный входной envelope 50 мм"),
        PartRecord("RH3D-PRT-068", "secondary_deck_C_repack", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_repack_length, P.c_branch_centered_width), "транспорт через доупаковщик; проход 60 мм"),
        PartRecord("RH3D-PRT-069", "secondary_deck_C_outfeed", 1, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_deck(P.branch_outfeed_length, P.c_branch_centered_width), "выход после доупаковки; проход 60 мм"),
        PartRecord("RH3D-PRT-070", "repack_arch_C", 1, "PETG", "FDM", "стойками вниз", "локально", "ASM-060", make_repack_arch("C", P.c_branch_clear_width), "узел прижима/обвязки и четыре M3 основания"),
        PartRecord("RH3D-PRT-071", "powered_nosebar_transfer_drive_guard", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.side_path_length, -(P.outer_frame_width / 2.0 + 8.0)), "кожух отдельного привода переходной ленты C/D"),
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
        PartRecord("RH3D-PRT-085", "secondary_drum_C_69_bore4p2", 14, "PETG", "FDM", "ось вертикально", "обод", "ASM-060/110", make_secondary_drum(P.c_branch_clear_width, P.c_branch_outer_width), "C: transfer + 4 branch stages + 2 exception ZPA zones"),
        PartRecord("RH3D-PRT-086", "secondary_drum_D_69_bore4p2", 22, "PETG", "FDM", "ось вертикально", "обод", "ASM-070/120", make_secondary_drum(P.d_branch_clear_width, P.d_branch_outer_width), "D: transfer + 4 branch stages + 6 return/merge ZPA zones"),
        PartRecord("RH3D-PRT-087", "secondary_drive_guard_180", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_takeaway_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "takeaway C/D"),
        PartRecord("RH3D-PRT-088", "secondary_drive_guard_160", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_centering_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "центрирование C/D"),
        PartRecord("RH3D-PRT-089", "secondary_drive_guard_170", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_secondary_drive_guard(P.branch_repack_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "доупаковка C/D"),
        PartRecord("RH3D-PRT-090", "secondary_drive_guard_140", 4, "PETG", "FDM", "на боку", "локально", "ASM-060/070/110", make_secondary_drive_guard(P.branch_outfeed_length, -(P.c_branch_outer_width / 2.0 + 8.0)), "outfeed C/D и две exception ZPA C"),
        PartRecord("RH3D-PRT-091", "external_sorter_interface_frame_200", 2, "PETG", "FDM", "на боку", "локально", "ASM-090", make_standard_frame(P.external_sorter_interface_length / 2.0), "двухсекционное продолжение ленты до границы Track 2"),
        PartRecord("RH3D-PRT-092", "external_sorter_column_with_foot", 6, "PETG", "FDM", "вертикально", "обод", "ASM-090", make_external_sorter_column(), "три портала по две стойки, два отверстия M4"),
        PartRecord("RH3D-PRT-093", "external_sorter_portal_beam", 3, "PETG", "FDM", "плашмя", "нет", "ASM-090", make_external_portal_beam(), "поперечина с двумя отверстиями M3"),
        PartRecord("RH3D-PRT-094", "external_sorter_open_roof_grid_200", 2, "PETG", "FDM", "плашмя", "нет", "ASM-090", make_external_roof_segment(), "открытая решётка сохраняет видимость ленты"),
        PartRecord("RH3D-PRT-095", "external_sorter_interface_panel_182", 2, "PLA", "FDM", "плашмя", "нет", "ASM-090", centered_box(P.external_sorter_interface_length / 2.0 - 18.0, 6.0, 54.0, (0.0, 0.0, 27.0)), "боковые панели внешнего Track 2"),
        PartRecord("RH3D-PRT-096", "flow_arrow", 28, "PLA", "FDM", "плашмя", "нет", "ASM-000/060/070/110/120", make_flow_arrow(), "визуальный вектор каждой приводной зоны; клеится на ленту"),
        PartRecord("RH3D-PRT-097", "functional_label_C", 1, "PLA", "FDM", "плашмя", "нет", "ASM-060", make_engraved_label("C POWERED / ZPA / OVERSIZE", 150.0), "крепится к боковой раме C"),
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
        PartRecord("RH3D-PRT-115", "secondary_transfer_plate_C_65", 2, "PETG", "FDM", "плашмя", "нет", "ASM-060/110", make_secondary_transfer_plate(P.c_branch_clear_width), "стык branch и стык двух exception ZPA-зон"),
        PartRecord("RH3D-PRT-116", "secondary_transfer_plate_C_60", 2, "PETG", "FDM", "плашмя", "нет", "ASM-060", make_secondary_transfer_plate(P.c_branch_centered_width), "после центрирования и после доупаковки"),
        PartRecord("RH3D-PRT-117", "secondary_transfer_plate_D_65", 4, "PETG", "FDM", "плашмя", "нет", "ASM-070/120", make_secondary_transfer_plate(P.d_branch_clear_width), "branch junction и три стыка северных ZPA-зон"),
        PartRecord("RH3D-PRT-118", "secondary_transfer_plate_D_38", 2, "PETG", "FDM", "плашмя", "нет", "ASM-070", make_secondary_transfer_plate(P.d_branch_centered_width), "после центрирования и после доупаковки"),
        PartRecord("RH3D-PRT-119", "active_centering_carriage_C", 2, "PETG", "FDM", "боком", "локально", "ASM-060/065", make_centering_carriage(P.centering_work_gap_c, 1), "линейная каретка с двумя роликами; рабочий свободный проход 56 мм"),
        PartRecord("RH3D-PRT-120", "active_centering_carriage_D", 2, "PETG", "FDM", "боком", "локально", "ASM-070/075", make_centering_carriage(P.centering_work_gap_d, 1), "линейная каретка с двумя роликами; рабочий свободный проход 38 мм"),
        PartRecord("RH3D-PRT-121", "centering_625ZZ_bearing_block", 4, "PETG", "FDM", "основанием вниз", "локально", "ASM-060/070", make_centering_bearing_block(), "посадка Ø16.4 под покупной 625ZZ"),
        PartRecord("RH3D-PRT-122", "D_carton_fold_paddle", 2, "PETG", "FDM", "плашмя", "нет", "ASM-070/076", make_fold_paddle(1, 0.0), "M4 шарнир; зеркальная вторая лопатка"),
        PartRecord("RH3D-PRT-123", "D_carton_blank_magazine", 1, "PETG", "FDM", "на боку", "локально", "ASM-070/076", make_carton_blank_magazine(), "магазин плоских гофрокартонных заготовок"),
        PartRecord("RH3D-PRT-124", "D_dual_tape_head_bracket", 1, "PETG", "FDM", "на боку", "локально", "ASM-070/076", make_tape_head_bracket(), "M4 оси прижимных роликов"),
        PartRecord("RH3D-PRT-125", "D_spring_hold_down_arm", 2, "PETG", "FDM", "плашмя", "нет", "ASM-070/076", make_hold_down_arm(), "два M4 шарнира и растяжная пружина"),
        PartRecord("RH3D-PRT-126", "powered_right_angle_transfer_frame", 3, "PETG", "FDM", "на боку", "локально", "ASM-110/120", make_corner_transfer_frame(), "три приводных pop-up угловых стола"),
        PartRecord("RH3D-PRT-127", "C_exception_frame_140", 2, "PETG", "FDM", "на боку", "локально", "ASM-110", make_secondary_frame(P.zpa_zone_length, P.outer_frame_width), "две независимые ZPA-зоны негабарита"),
        PartRecord("RH3D-PRT-128", "C_exception_deck_140", 2, "PETG", "FDM", "плашмя", "нет", "ASM-110", make_secondary_deck(P.zpa_zone_length, P.belt_clear_width), "концевые фотоэлектрические стопы"),
        PartRecord("RH3D-PRT-129", "D_return_frame_150", 1, "PETG", "FDM", "на боку", "локально", "ASM-120", make_secondary_frame(P.d_return_east_length, P.outer_frame_width), "восточная ZPA-зона возврата D"),
        PartRecord("RH3D-PRT-130", "D_return_frame_152p5", P.d_return_north_zones, "PETG", "FDM", "на боку", "локально", "ASM-120", make_secondary_frame(P.d_return_north_length / P.d_return_north_zones, P.outer_frame_width), "четыре независимые северные ZPA-зоны"),
        PartRecord("RH3D-PRT-131", "D_merge_frame_70", 1, "PETG", "FDM", "на боку", "локально", "ASM-120", make_secondary_frame(P.d_merge_length, P.d_branch_outer_width), "45-градусное разрешаемое слияние; расширенная база разносит анкеры"),
        PartRecord("RH3D-PRT-132", "D_return_deck_150", 1, "PETG", "FDM", "плашмя", "нет", "ASM-120", make_secondary_deck(P.d_return_east_length, P.belt_clear_width), "восточная ZPA-зона"),
        PartRecord("RH3D-PRT-133", "D_return_deck_152p5", P.d_return_north_zones, "PETG", "FDM", "плашмя", "нет", "ASM-120", make_secondary_deck(P.d_return_north_length / P.d_return_north_zones, P.belt_clear_width), "четыре северные ZPA-зоны"),
        PartRecord("RH3D-PRT-134", "D_merge_deck_70", 1, "PETG", "FDM", "плашмя", "нет", "ASM-120", make_secondary_deck(P.d_merge_length, P.belt_clear_width), "merge-permission gate и photoeye"),
        PartRecord("RH3D-PRT-135", "compute_cabinet_200x140x96", 1, "PETG", "FDM", "дном вниз", "локально", "ASM-105", make_compute_cabinet(), "3x Raspberry Pi 5 + Arduino Mega + PTP switch + PCA9685 + 2x TMC2209 + раздельные 24/12/6/5.1 V ветви"),
        PartRecord("RH3D-PRT-136", "compute_cabinet_lid_196x136", 1, "PETG", "FDM", "плашмя", "нет", "ASM-105", make_compute_cabinet_lid(), "четыре M3 в смоделированные heat-set inserts"),
        PartRecord("RH3D-PRT-137", "electronics_M3_standoff", 4, "PETG", "FDM", "ось вертикально", "обод", "ASM-105", make_electronics_standoff(), "Arduino Mega"),
        PartRecord("RH3D-PRT-138", "secondary_drive_guard_150", 1, "PETG", "FDM", "на боку", "локально", "ASM-120", make_secondary_drive_guard(P.d_return_east_length, -(P.outer_frame_width / 2.0 + 8.0)), "D east ZPA"),
        PartRecord("RH3D-PRT-139", "secondary_drive_guard_152p5", P.d_return_north_zones, "PETG", "FDM", "на боку", "локально", "ASM-120", make_secondary_drive_guard(P.d_return_north_length / P.d_return_north_zones, -(P.outer_frame_width / 2.0 + 8.0)), "D north ZPA"),
        PartRecord("RH3D-PRT-140", "secondary_drive_guard_70", 1, "PETG", "FDM", "на боку", "локально", "ASM-120", make_secondary_drive_guard(P.d_merge_length, P.d_branch_outer_width / 2.0 + 8.0), "D merge; привод на внешней стороне от колонны Track 2"),
        PartRecord("RH3D-PRT-141", "D_carton_magazine_support_stand", 1, "PETG", "FDM", "на боку", "локально", "ASM-070/076", make_magazine_support_stand(), "две M4 опоры до основания; исключает парящий магазин"),
        PartRecord("RH3D-PRT-142", "centering_NEMA17_mount", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/070", make_centering_nema_mount(), "две M4 опоры и четыре M3 отверстия NEMA17"),
        PartRecord("RH3D-PRT-143", "ZPA_stop_servo_stand_140", 3, "PETG", "FDM", "на боку", "локально", "ASM-030/110", make_zpa_stop_servo_stand(P.zpa_zone_length, P.belt_clear_width), "buffer meter gate + две C ZPA; полный M3 крепёж MG996R"),
        PartRecord("RH3D-PRT-144", "ZPA_stop_servo_stand_150", 1, "PETG", "FDM", "на боку", "локально", "ASM-120", make_zpa_stop_servo_stand(P.d_return_east_length, P.belt_clear_width), "D east ZPA"),
        PartRecord("RH3D-PRT-145", "ZPA_stop_servo_stand_152p5", P.d_return_north_zones, "PETG", "FDM", "на боку", "локально", "ASM-120", make_zpa_stop_servo_stand(P.d_return_north_length / P.d_return_north_zones, P.belt_clear_width), "D north ZPA"),
        PartRecord("RH3D-PRT-146", "ZPA_stop_servo_stand_70", 1, "PETG", "FDM", "на боку", "локально", "ASM-120", make_zpa_stop_servo_stand(P.d_merge_length, P.belt_clear_width), "D merge-permission gate"),
        PartRecord("RH3D-PRT-147", "scanner_camera_support_strut_64", 2, "PETG", "FDM", "вдоль оси", "локально", "ASM-020", make_support_strut((0.0, 0.0, 0.0), (0.0, 1.0, 64.0)), "две боковые стойки; шаровые/слотовые M3 концы"),
        PartRecord("RH3D-PRT-148", "scanner_camera_support_strut_oblique", 2, "PETG", "FDM", "вдоль оси", "локально", "ASM-020", make_support_strut((0.0, 0.0, 0.0), (0.0, 14.0, 38.0)), "две наклонные стойки"),
        PartRecord("RH3D-PRT-149", "tape_spool_support_strut", 2, "PETG", "FDM", "вдоль оси", "локально", "ASM-070/076", make_support_strut((0.0, 0.0, 0.0), (4.0, 11.5, 33.0)), "крепление скотчевых катушек к порталу"),
        PartRecord("RH3D-PRT-150", "scanner_LED_support_strut", 3, "PETG", "FDM", "вдоль оси", "локально", "ASM-020", make_support_strut((0.0, 0.0, 0.0), (0.0, 10.0, 73.0), 6.0), "три опоры панелей к верхней раме"),
        PartRecord("RH3D-PRT-151", "Pi5_ventilated_tier_plate", 3, "PETG", "FDM", "плашмя", "нет", "ASM-105", make_compute_tier_plate(), "по одному уровню на каждый двухкамерный Pi 5"),
        PartRecord("RH3D-PRT-152", "Pi5_tier_standoff_7", 16, "PETG", "FDM", "ось вертикально", "обод", "ASM-105", make_compute_tier_standoff(7.0), "4 опоры нижней плиты + 12 PCB standoffs по фактическому 58x49 hole pattern"),
        PartRecord("RH3D-PRT-153", "Pi5_tier_standoff_21", 8, "PETG", "FDM", "ось вертикально", "обод", "ASM-105", make_compute_tier_standoff(21.0), "два верхних уровня"),
        PartRecord("RH3D-PRT-154", "scanner_encoder_disc_20slot_bore4p2", 1, "black PETG", "FDM", "ось Y вертикально при печати", "обод", "ASM-020", make_encoder_disc(), "непрозрачный 20-щелевой диск на расширении вала Ø4; проверить биение"),
        PartRecord("RH3D-PRT-155", "scanner_encoder_supported_bracket", 1, "PETG", "FDM", "на боку", "локально", "ASM-020", make_encoder_bracket(), "четыре M3 through-fastener к наружной балке; fork sensor поддержан снизу"),
        PartRecord("RH3D-PRT-156", "D_fold_servo_supported_stand", 2, "PETG", "FDM", "на боку", "локально", "ASM-070/076", make_fold_servo_support(1), "зеркальная пара от основания до плоскости ушей MG996R; 2x M4 foundation + 4x M3 through-fastener на стойку"),
        PartRecord("RH3D-PRT-157", "distributed_zone_driver_pod_box", 7, "PETG", "FDM", "дном вниз", "нет", "ASM-106", make_zone_driver_pod_box(), "7 RS485-узлов по 4 DC-мотора; четыре M4 уха и четыре M3 heat-set стойки крышки"),
        PartRecord("RH3D-PRT-158", "distributed_zone_driver_pod_lid", 7, "PETG", "FDM", "плашмя", "нет", "ASM-106", make_zone_driver_pod_lid(), "четыре M3x12 на pod; снять для обслуживания"),
        PartRecord("RH3D-PRT-159", "C_oversize_banding_guide_arm", 2, "PETG", "FDM", "плашмя", "нет", "ASM-060/066", make_c_banding_arm(1, 0.0), "зеркальная пара MG996R; M4x25 + washer + nyloc"),
        PartRecord("RH3D-PRT-160", "C_banding_servo_supported_stand", 2, "PETG", "FDM", "на боку", "локально", "ASM-060/066", make_fold_servo_support(1, plate_offset=82.0), "от основания до ушей MG996R; 2x M4 foundation + 4x M3 through-fastener"),
        PartRecord("RH3D-PRT-161", "C_strap_spool_supported_stand", 1, "PETG", "FDM", "на боку", "локально", "ASM-060/066", make_c_strap_spool_support(), "две M4 опоры, D5 ось и 625ZZ supply spool"),
        PartRecord("RH3D-PRT-162", "C_OVERSIZE_STRAP_label", 1, "PLA", "FDM", "плашмя", "нет", "ASM-060/066", make_engraved_label("C OVERSIZE / STRAP", 142.0), "маркировка функциональной ячейки C"),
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
        PurchasedRecord("BUY-001", "Винт M3x12 ISO 4762", 426, "все модули", "точно 426 смоделированных экземпляров в canonical assembly; закупить 450 со сборочным запасом"),
        PurchasedRecord("BUY-002", "Гайка M3 nyloc", 236, "ASM-000/010/020/030/040/050/060/070/080/090/105/106/110/120", "точно 236 смоделированных through-stack; не затягивать кинематические шарниры"),
        PurchasedRecord("BUY-003", "Шайба M3 DIN 125", 236, "ASM-000/010/020/030/040/050/060/070/080/090/105/106/110/120", "точно 236 смоделированных through-stack; осевой зазор 0.4 мм"),
        PurchasedRecord("BUY-004", "Винт M4x25 ISO 4762", 26, "ASM-040/050/060/066/070/076", "точно 26 осей кассет, TPU-роликов, C band guides и D складывающих лопаток"),
        PurchasedRecord("BUY-005", "Гайка M4 nyloc", 26, "ASM-040/050/060/066/070/076", "по одной на каждый M4x25 pivot; не зажимать шарнир"),
        PurchasedRecord("BUY-006", "Шайба M4 ISO 7089", 26, "ASM-040/050/060/066/070/076", "по одной на каждый M4x25 pivot; осевой зазор 0.4 мм"),
        PurchasedRecord("BUY-007", "Стальной пруток Ø2 мм", 1, "ASM-040/050", "36 осей роликов по 60 мм; купить не менее 2.5 м"),
        PurchasedRecord("BUY-008", "Серво MG996R 6 В", 18, "ASM-030/040/050/060/066/070/076/110/120", "ровно 18 в canonical full assembly: 2 divert + 2 C banding + 2 D fold + 3 corner + 8 ZPA + 1 buffer; закупить 20"),
        PurchasedRecord("BUY-009", "Diffuse photoeye 10-30 V, компактный envelope", 16, "ASM-010/020/030/040/050/060/070/110/120", "16 смоделированных корпусов: system entry, scanner x2, buffer, C/D confirmation, C/D process и 8 ZPA; вход Arduino только через опторазвязку/делитель"),
        PurchasedRecord("BUY-010", "Пружина растяжения 20-30 мм", 1, "ASM-040", "fail-safe return to C"),
        PurchasedRecord("BUY-011", "Термовставка M3 OD 4.6 мм", 130, "ASM-005/105/106", "точно 130 смоделированных вставок; pilot Ø4.2, подтвердить купоном PETG"),
        PurchasedRecord("BUY-012", "Arduino Mega 2560 real-time I/O", 1, "ASM-105", "датчики, ZPA, stop-gates и safety-interlock; CV на отдельных Raspberry Pi"),
        PurchasedRecord("BUY-013", "Мотор-редуктор 6-12 В с валом Ø6", 28, "ASM-010/020/030/060/070/080/090/110/120", "25 зонных приводов и 3 угловых pop-up стола"),
        PurchasedRecord("BUY-014", "Плоский PU/резиновый ремень", 25, "ASM-010/020/030/060/070/080/090/110/120", "65/60/38 мм; длину резать после контрольной сборки натяжителей"),
        PurchasedRecord("BUY-015", "Зубчатый ремень/O-ring вертикальной передачи", 28, "все приводные конвейеры", "подобрать после выбора мотор-редукторов"),
        PurchasedRecord("BUY-016", "Вал Ø4 мм", 1, "все приводные конвейеры", "50 барабанных валов; купить не менее 5.5 м с припуском"),
        PurchasedRecord("BUY-017", "Подшипник 624ZZ 4x13x5", 100, "ASM-010/020/030/060/070/080/090/110/120", "четыре опоры барабанов на каждую из 25 приводных зон; посадка Ø13.4"),
        PurchasedRecord("BUY-018", "Кнопка аварийного останова Ø22 мм", 1, "ASM-100", "панельный монтаж на стойку"),
        PurchasedRecord("BUY-019", "Картонные заготовки и упаковочный скотч", 2, "ASM-070/076", "расходные комплекты стабилизатора D; тип картона подтвердить натурным DOE"),
        PurchasedRecord("BUY-020", "Одноканальный оптический fork-энкодер / щелевой датчик", 1, "ASM-020", "20-щелевой непрозрачный диск на валу scanner belt; направление известно из команды привода, датчик измеряет скорость/путь"),
        PurchasedRecord("BUY-021", "Винт M4x12 ISO 4762", 428, "ASM-005/010/020/030/040/050/060/070/080/090/100/105/106/110/120", "точно 428 смоделированных foundation/joiner screws; закупить 450 со сборочным запасом"),
        PurchasedRecord("BUY-022", "Термовставка M4 OD 5.6 мм", 428, "ASM-005", "одна на каждый M4x12; pilot Ø5.2, подтвердить купоном PETG"),
        PurchasedRecord("BUY-023", "Raspberry Pi 5", 3, "ASM-105", "по одному синхронизированному узлу на две CSI-камеры; канонический STEP step.parts"),
        PurchasedRecord("BUY-024", "Raspberry Pi Camera Module 3 Wide", 6, "ASM-020", "верх/низ/лево/право и две наклонные камеры; канонический STEP step.parts"),
        PurchasedRecord("BUY-025", "NEMA 17 L28", 2, "ASM-060/070", "симметричные центраторы C/D; канонический STEP step.parts"),
        PurchasedRecord("BUY-026", "Ходовой винт T8x2 с парой разнонаправленных гаек", 2, "ASM-060/070", "диапазон раскрытия задаётся концевиками"),
        PurchasedRecord("BUY-027", "Подшипник 625ZZ 5x16x5", 7, "ASM-060/066/070/076", "четыре опоры центраторов, две D tape spools и одна C strap spool"),
        PurchasedRecord("BUY-028", "Шкив GT2 16T bore 5 mm", 2, "ASM-060/070", "привод T8 центраторов; канонический STEP step.parts"),
        PurchasedRecord("BUY-029", "Шлифованный направляющий вал Ø5 мм", 4, "ASM-060/070", "две направляющие на каждый центрирующий модуль"),
        PurchasedRecord("BUY-030", "Рассеиватель LED + 24 V лента CRI90", 3, "ASM-020", "равномерная подсветка без бликов"),
        PurchasedRecord("BUY-031", "Комплект питания 24/12/6/5.1 V, предохранители и клеммы", 1, "ASM-105", "24 V sensors/LED; 12 V motors/TB6612; 6 V servo; 3 независимых 5.1 V каналов Pi 5"),
        PurchasedRecord("BUY-032", "Узкий PU-ремень pop-up transfer", 12, "ASM-110/120", "четыре ремня на каждый из трёх угловых столов"),
        PurchasedRecord("BUY-033", "PCA9685 16-channel servo PWM board", 2, "ASM-105", "18 MG996R распределены на две платы; отдельное 6 V servo power"),
        PurchasedRecord("BUY-034", "TMC2209 stepper driver", 2, "ASM-105", "по одному на NEMA17 центрирования C/D"),
        PurchasedRecord("BUY-035", "Управляемый Ethernet switch с PTP", 1, "ASM-105", "проводная синхронизация трёх Pi 5; проверить реальную поддержку IEEE 1588"),
        PurchasedRecord("BUY-036", "Arduino Nano / ATmega328P zone node", 7, "ASM-106", "по одному RS485-узлу на четыре DC-мотора"),
        PurchasedRecord("BUY-037", "TB6612FNG dual H-bridge", 14, "ASM-106", "два dual-driver на pod, всего 28 независимых каналов; подтвердить stall current выбранных моторов"),
        PurchasedRecord("BUY-038", "Изолированный RS485 transceiver + local fuse/buck", 7, "ASM-106", "общая шина supervisor↔zone pods; локальная защита каждого pod"),
        PurchasedRecord("BUY-039", "Полипропиленовая лента/strap + seal consumables", 1, "ASM-060/066", "стабилизация C перед ручным терминалом; усилие натяжения подтвердить на реальном негабарите"),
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
    master_full_detail: cq.Assembly,
    review_assembly: cq.Assembly,
    review_lod: cq.Assembly,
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
        master_full_detail,
        STEP_ASM
        / f"RH3D-ASM-000_MASTER_FULL_DETAIL_rev{REVISION}.step",
    )
    save_step_assembly(
        review_assembly,
        STEP_ASM / f"RH3D-ASM-000_full_pipeline_review_nobase_rev{REVISION}.step",
    )
    save_step_assembly(
        review_lod,
        STEP_ASM / f"RH3D-ASM-000_full_pipeline_LOD_rev{REVISION}.step",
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


def validate_repack_kinematics() -> list[str]:
    messages: list[str] = []
    sample_angles = sorted(set(range(0, 106, 5)) | {70, 78, 105})
    schedules = (
        (
            "C banding guides",
            make_c_banding_arm,
            98.8,
            35.0,
        ),
        (
            "D carton fold paddles",
            make_fold_paddle,
            82.4,
            18.0,
        ),
    )
    for label, factory, minimum_z, minimum_inward_travel in schedules:
        open_half_width: float | None = None
        final_half_width: float | None = None
        for angle in sample_angles:
            left = factory(-1, float(angle))
            right = factory(1, float(angle))
            overlap = intersection_volume(left, right)
            moving = compound([left, right])
            bb = moving.val().BoundingBox()
            half_width = max(abs(bb.ymin), abs(bb.ymax))
            if open_half_width is None:
                open_half_width = half_width
            if angle == 105:
                final_half_width = half_width
            if overlap > 1e-4:
                raise RuntimeError(
                    f"{label} collide at {angle} deg: {overlap:.5f} mm3"
                )
            if bb.zmin < minimum_z:
                raise RuntimeError(
                    f"{label} sweep crosses the conveyor at {angle} deg: "
                    f"zmin={bb.zmin:.3f} < {minimum_z:.3f}"
                )
            messages.append(
                f"{label}, angle={angle:03d} deg: pair collision=0; "
                f"zmin={bb.zmin:.3f} mm; half-width={half_width:.3f} mm"
            )
        if open_half_width is None or final_half_width is None:
            raise RuntimeError(f"{label}: sweep did not evaluate its end states")
        inward_travel = open_half_width - final_half_width
        if inward_travel < minimum_inward_travel:
            raise RuntimeError(
                f"{label} do not close far enough: "
                f"{inward_travel:.3f} < {minimum_inward_travel:.3f} mm"
            )
        messages.append(
            f"{label}: verified 0..105 deg mirrored upward sweep; "
            f"inward half-travel={inward_travel:.3f} mm"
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
        ("RH3D-ASM-105_compute_cabinet", "compute cabinet"),
        ("RH3D-ASM-106_distributed_driver_pods", "distributed driver pods"),
        ("RH3D-ASM-110_C_oversize_exception", "C oversize terminal"),
        ("RH3D-ASM-120_D_return_merge", "D ZPA return/merge"),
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
        motor_count = (
            object_names.count("gearmotor_6_12V")
            + object_names.count("transfer_gearmotor_12V")
        )
        belt_count = (
            object_names.count("powered_belt_loop")
            + object_names.count("powered_transfer_belt_loop")
        )
        if motor_count != 5 or belt_count != 5:
            raise RuntimeError(
                f"Branch {kind}: expected five drives and belts, got motors={motor_count}, belts={belt_count}"
            )
        messages.append(
            f"branch {kind}: powered nosebar transfer + 4 powered belt stages + active centering + destination verified"
        )
        centered_width = (
            P.c_branch_centered_width if kind == "C" else P.d_branch_centered_width
        )
        maximum_routed_width = P.product_envelope if kind == "C" else 32.0
        working_gap = (
            P.centering_work_gap_c if kind == "C" else P.centering_work_gap_d
        )
        wheel_axis_y = working_gap / 2.0 + 11.0
        wheel_free_gap = working_gap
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

    scanner_names = " ".join(
        assemblies["RH3D-ASM-020_cv_portal"].objects.keys()
    )
    scanner_camera_count = scanner_names.count("camera_module_3_wide_")
    scanner_belt_count = scanner_names.count("scanner_powered_belt_")
    for token in (
        "bottom_optical_window_frame",
        "bottom_camera_cradle_supported_from_window",
        "camera_module_3_wide_top",
        "camera_module_3_wide_bottom",
        "camera_module_3_wide_left",
        "camera_module_3_wide_right",
        "camera_module_3_wide_front_oblique",
        "camera_module_3_wide_rear_oblique",
    ):
        if token not in scanner_names:
            raise RuntimeError(f"Six-side scanner misses {token}")
    if scanner_camera_count != P.scanner_camera_count or scanner_belt_count != 2:
        raise RuntimeError(
            "Six-side scanner schedule mismatch: "
            f"cameras={scanner_camera_count}, belts={scanner_belt_count}"
        )
    messages.append(
        f"six-side scanner: {scanner_camera_count} Camera Module 3 Wide models, "
        f"{scanner_belt_count} independently powered belts and "
        f"{P.scanner_window_length:.1f} mm bottom optical window"
    )

    pod_names = " ".join(
        assemblies["RH3D-ASM-106_distributed_driver_pods"].objects.keys()
    )
    pod_nano_count = pod_names.count("Arduino_Nano_RS485_zone_node_envelope")
    pod_driver_count = pod_names.count("TB6612FNG_dual_H_bridge_")
    pod_rs485_count = pod_names.count("isolated_RS485_transceiver_envelope")
    if (pod_nano_count, pod_driver_count, pod_rs485_count) != (7, 14, 7):
        raise RuntimeError(
            "Distributed driver schedule mismatch: "
            f"Nano={pod_nano_count}, TB6612={pod_driver_count}, RS485={pod_rs485_count}"
        )
    messages.append(
        "distributed motor control: 7 supported RS485 pods x "
        "2 dual TB6612FNG = 28 independent DC-motor channels"
    )

    hardware_rows = collect_hardware_ledger(full_states["B"])
    hardware_summary: dict[str, int] = {}
    for row in hardware_rows:
        category = str(row["category"])
        hardware_summary[category] = hardware_summary.get(category, 0) + 1
    required_hardware = {
        "PHOTOEYE": 16,
        "MG996R_SERVO": 18,
        "DC_GEARMOTOR": 28,
        "BEARING_624ZZ": 100,
        "BEARING_625ZZ": 7,
        "RASPBERRY_PI_5": 3,
        "CAMERA_MODULE_3_WIDE": 6,
        "ARDUINO_NANO_ZONE_NODE": 7,
        "TB6612FNG_DUAL_H_BRIDGE": 14,
        "ISOLATED_RS485": 7,
        "PCA9685_SERVO_PWM": 2,
        "DC_DC_24V_5V": 3,
        "FUSED_24V_DISTRIBUTION": 1,
        "FUSED_12V_DISTRIBUTION": 1,
        "SERVO_6V_BEC": 1,
    }
    for category, expected in required_hardware.items():
        actual = hardware_summary.get(category, 0)
        if actual != expected:
            raise RuntimeError(
                f"Hardware ledger mismatch for {category}: {actual} != {expected}"
            )
    for screw, washer, nut in (
        ("SCREW_M3X12", "WASHER_M3", "NYLOC_M3"),
        ("SCREW_M4X25", "WASHER_M4", "NYLOC_M4"),
    ):
        if hardware_summary.get(washer, 0) != hardware_summary.get(nut, 0):
            raise RuntimeError(
                f"Through-fastener stack mismatch: {washer} != {nut}"
            )
        if hardware_summary.get(screw, 0) < hardware_summary.get(washer, 0):
            raise RuntimeError(
                f"Through-fastener stack has more washers than screws: {screw}"
            )
    if hardware_summary.get("SCREW_M4X12") != hardware_summary.get("HEATSET_M4"):
        raise RuntimeError(
            "Every modeled M4x12 foundation screw must have one M4 heat-set insert"
        )
    if not (
        hardware_summary.get("SCREW_M4X25")
        == hardware_summary.get("WASHER_M4")
        == hardware_summary.get("NYLOC_M4")
    ):
        raise RuntimeError("M4 pivot screw/washer/nyloc stacks are incomplete")
    messages.append(
        "canonical hardware ledger: 16 photoeyes, 18 MG996R, 28 DC gearmotors, "
        "100x 624ZZ, 7x 625ZZ; every M4x12 foundation screw has a heat-set insert "
        "and every M4x25 pivot has washer + nyloc"
    )

    cabinet_leaves: list[tuple[str, cq.Shape]] = []

    def collect_cabinet_leaves(
        node: cq.Assembly,
        parent_location: cq.Location,
    ) -> None:
        location = parent_location * node.loc
        if node.obj is not None and not node.children:
            cabinet_leaves.append((node.name, node.obj.val().moved(location)))
        for child in node.children:
            collect_cabinet_leaves(child, location)

    collect_cabinet_leaves(
        assemblies["RH3D-ASM-105_compute_cabinet"],
        cq.Location(),
    )
    power_tokens = (
        "24v_to_5v",
        "fused_24v",
        "fused_12v",
        "6v_high_current",
    )
    electronics_tokens = (
        "raspberry_pi_5",
        "arduino_mega",
        "pca9685",
        "tmc2209",
        "ethernet_ptp",
    )
    power_shapes = [
        (name, shape)
        for name, shape in cabinet_leaves
        if any(token in name.lower() for token in power_tokens)
    ]
    electronics_shapes = [
        (name, shape)
        for name, shape in cabinet_leaves
        if any(token in name.lower() for token in electronics_tokens)
    ]
    cabinet_collisions = []
    for power_name, power_shape in power_shapes:
        for electronics_name, electronics_shape in electronics_shapes:
            intersection_volume = power_shape.intersect(electronics_shape).Volume()
            if intersection_volume > 1e-5:
                cabinet_collisions.append(
                    (power_name, electronics_name, intersection_volume)
                )
    if cabinet_collisions:
        raise RuntimeError(
            "Compute cabinet power/electronics collision: "
            + "; ".join(
                f"{power_name} x {electronics_name}={collision_volume:.3f} mm3"
                for power_name, electronics_name, collision_volume in cabinet_collisions
            )
        )
    messages.append(
        "compute cabinet electrical clearance: "
        f"{len(power_shapes)} power bodies x {len(electronics_shapes)} "
        "electronics bodies; boolean collisions=0"
    )

    for key in (
        "RH3D-ASM-065_centering_C_open",
        "RH3D-ASM-065_centering_C_working",
        "RH3D-ASM-065_centering_C_service",
        "RH3D-ASM-066_repack_C_open",
        "RH3D-ASM-066_repack_C_tensioned",
        "RH3D-ASM-066_repack_C_service",
        "RH3D-ASM-075_centering_D_open",
        "RH3D-ASM-075_centering_D_working",
        "RH3D-ASM-075_centering_D_service",
        "RH3D-ASM-076_repack_D_open",
        "RH3D-ASM-076_repack_D_folded",
        "RH3D-ASM-076_repack_D_service",
    ):
        if key not in assemblies:
            raise RuntimeError(f"Missing kinematic state assembly {key}")
    messages.append(
        "animatable state exports: C/D centering open/working/service, "
        "C banding open/tensioned/service and D carton stabilizer open/folded/service"
    )

    c_route_names = " ".join(
        assemblies["RH3D-ASM-110_C_oversize_exception"].objects.keys()
    )
    d_route_names = " ".join(
        assemblies["RH3D-ASM-120_D_return_merge"].objects.keys()
    )
    if c_route_names.count("C_ZPA_zone_") < 2:
        raise RuntimeError("C oversize route is missing its two ZPA zones")
    if d_route_names.count("D_return_north_ZPA_zone_") < P.d_return_north_zones:
        raise RuntimeError("D return is missing segmented north ZPA zones")
    d_local_merge_end_x = (
        P.branch_corner_size
        + P.d_return_east_length
        + math.cos(math.radians(45.0)) * P.d_merge_length
    )
    d_local_merge_end_y = (
        P.branch_corner_size / 2.0
        + P.d_return_north_length
        + math.sin(math.radians(45.0)) * P.d_merge_length
    )
    d_corner_y = -P.belt_clear_width / 2.0 - (
        P.side_path_length
        + P.branch_takeaway_length
        + P.branch_centering_length
        + P.branch_repack_length
        + P.branch_outfeed_length
        - P.branch_corner_size / 2.0
    )
    merge_lateral_error = abs(d_corner_y + d_local_merge_end_y)
    if merge_lateral_error > 2.0:
        raise RuntimeError(
            f"D merge does not meet main centerline: error={merge_lateral_error:.3f} mm"
        )
    messages.append(
        f"completed secondary routes: C has two ZPA terminal zones; D has "
        f"{P.d_return_north_zones + 2} return/merge ZPA zones and meets the "
        f"main centerline with {merge_lateral_error:.2f} mm lateral error"
    )

    expected_bearings = {
        "RH3D-ASM-010_input_A": 4,
        "RH3D-ASM-020_cv_portal": 8,
        "RH3D-ASM-030_accumulator_buffer": 4,
        "RH3D-ASM-060_powered_center_repack_C": 20,
        "RH3D-ASM-070_powered_center_repack_D": 20,
        "RH3D-ASM-080_path_B_centering": 4,
        "RH3D-ASM-090_external_ROBOZON_sorter_interface": 8,
        "RH3D-ASM-110_C_oversize_exception": 8,
        "RH3D-ASM-120_D_return_merge": 24,
    }
    installed_bearings = 0
    installed_shafts = 0
    installed_drums = 0
    for key, expected in expected_bearings.items():
        object_names = " ".join(assemblies[key].objects.keys())
        actual = object_names.count("bearing_624_")
        if actual != expected:
            raise RuntimeError(
                f"{key}: expected {expected} drum bearings, got {actual}"
            )
        installed_bearings += actual
        expected_drums = expected // 2
        actual_shafts = (
            object_names.count("steel_shaft_D4")
            + object_names.count("scanner_shaft_D4")
            + object_names.count("transfer_shaft_D4")
        )
        actual_drums = (
            object_names.count("printed_belt_drum")
            + object_names.count("scanner_drum")
            + object_names.count("transfer_drum")
        )
        if actual_shafts != expected_drums or actual_drums != expected_drums:
            raise RuntimeError(
                f"{key}: expected {expected_drums} drums/shafts, "
                f"got drums={actual_drums}, shafts={actual_shafts}"
            )
        installed_shafts += actual_shafts
        installed_drums += actual_drums
    if installed_bearings != 100:
        raise RuntimeError(
            f"Powered conveyor bearing schedule mismatch: {installed_bearings} != 100"
        )
    if installed_drums != 50 or installed_shafts != 50:
        raise RuntimeError(
            "Powered conveyor drum schedule mismatch: "
            f"drums={installed_drums}, shafts={installed_shafts}"
        )
    bearing_radial_clearance = (13.4 - 13.0) / 2.0
    shaft_radial_clearance = (4.2 - 4.0) / 2.0
    messages.append(
        "25 powered conveyor sections: 50 one-solid printed drums, 50 separate steel shafts, "
        "100 modeled 624ZZ bearings; "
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
        "route endpoints: B=external Track-2 infeed; "
        "C=two-zone powered oversize/manual-pick terminal; "
        "D=stabilized ZPA return merged before Track-2 infeed"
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


def validate_master_full_detail(
    master_full_detail: cq.Assembly,
    canonical_full: cq.Assembly,
) -> list[str]:
    master_shape = master_full_detail.toCompound()
    canonical_shape = canonical_full.toCompound()
    master_solids = len(master_shape.Solids())
    canonical_solids = len(canonical_shape.Solids())
    master_bbox = master_shape.BoundingBox()
    canonical_bbox = canonical_shape.BoundingBox()
    bbox_delta = max(
        abs(master_value - canonical_value)
        for master_value, canonical_value in zip(
            (
                master_bbox.xmin,
                master_bbox.xmax,
                master_bbox.ymin,
                master_bbox.ymax,
                master_bbox.zmin,
                master_bbox.zmax,
            ),
            (
                canonical_bbox.xmin,
                canonical_bbox.xmax,
                canonical_bbox.ymin,
                canonical_bbox.ymax,
                canonical_bbox.zmin,
                canonical_bbox.zmax,
            ),
        )
    )
    volume_delta = abs(master_shape.Volume() - canonical_shape.Volume())
    master_hardware = len(collect_hardware_ledger(master_full_detail))
    canonical_hardware = len(collect_hardware_ledger(canonical_full))
    if master_solids != canonical_solids:
        raise RuntimeError(
            "MASTER_FULL_DETAIL solid-count mismatch: "
            f"{master_solids} != {canonical_solids}"
        )
    if bbox_delta > 1e-6 or volume_delta > 1e-3:
        raise RuntimeError(
            "MASTER_FULL_DETAIL geometry differs from canonical exact assembly: "
            f"bbox delta={bbox_delta:.9f} mm, volume delta={volume_delta:.6f} mm3"
        )
    if master_hardware != canonical_hardware:
        raise RuntimeError(
            "MASTER_FULL_DETAIL hardware ledger mismatch: "
            f"{master_hardware} != {canonical_hardware}"
        )
    return [
        "MASTER_FULL_DETAIL exact-equivalence: "
        f"solids={master_solids}, hardware bodies={master_hardware}, "
        f"bbox={master_bbox.xlen:.1f}x{master_bbox.ylen:.1f}x"
        f"{master_bbox.zlen:.1f} mm, bbox delta={bbox_delta:.6f} mm, "
        f"volume delta={volume_delta:.6f} mm3; no LOD geometry"
    ]


def export_svg_previews(
    assemblies: dict[str, cq.Assembly],
    review_lod: cq.Assembly,
) -> None:
    lod_shape = wp_from_solid(review_lod.toCompound())
    targets: list[tuple[str, cq.Workplane, tuple[float, float, float]]] = [
        (
            "RH3D-ASM-000_full_pipeline_LOD_iso",
            lod_shape,
            (1.0, -1.0, 0.75),
        ),
        (
            "RH3D-ASM-000_full_pipeline_LOD_top",
            lod_shape,
            (0.0, 0.0, 1.0),
        ),
        (
            "RH3D-ASM-040_divert_C_active_iso",
            wp_from_solid(assemblies["RH3D-ASM-040_divert_C_active"].toCompound()),
            (1.0, -1.0, 0.75),
        ),
        (
            "RH3D-ASM-050_divert_D_active_iso",
            wp_from_solid(assemblies["RH3D-ASM-050_divert_D_active"].toCompound()),
            (1.0, -1.0, 0.75),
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
    vendor_ids = {
        "raspberry_pi_5.step": "raspberry_pi_5",
        "raspberry_pi_camera_module_3_wide.step": "raspberry_pi_camera_module_3_wide",
        "nema17_l28.step": "stepper_motor_nema17_l0028_single_shaft",
        "bearing_624zz.step": "bearing_624zz",
        "bearing_625zz.step": "bearing_625_zz_shielded_simple",
        "heat_set_insert_m3_short.step": "heat_set_insert_m3_short_generic_simple",
        "gt2_pulley_16t_bore5_w6.step": "gt2_pulley_16t_bore5_w6",
    }
    vendor_assets = []
    for path in sorted((ROOT / "vendor_revD").glob("*.step")):
        vendor_assets.append(
            {
                "filename": path.name,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "source": f"https://www.step.parts/parts/{vendor_ids.get(path.name, path.stem)}",
            }
        )
    manifest = {
        "revision": REVISION,
        "units": "mm",
        "parameters": asdict(P),
        "print_parts": part_rows,
        "purchased": [asdict(item) for item in purchased],
        "vendor_step_assets": vendor_assets,
    }
    master_path = (
        STEP_ASM / f"RH3D-ASM-000_MASTER_FULL_DETAIL_rev{REVISION}.step"
    )
    if not master_path.exists():
        raise RuntimeError(f"MASTER_FULL_DETAIL export is missing: {master_path}")
    manifest["master_full_detail"] = {
        "path": str(master_path.relative_to(ROOT)),
        "size_bytes": master_path.stat().st_size,
        "sha256": file_sha256(master_path),
        "configuration": "canonical working state; C/D alternative states exported separately",
        "geometry": "exact; no LOD substitutes",
    }
    (BOM_DIR / f"RH3D_manifest_rev{REVISION}.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def write_kinematics_manifest() -> None:
    branch_total = (
        P.side_path_length
        + P.branch_takeaway_length
        + P.branch_centering_length
        + P.branch_repack_length
        + P.branch_outfeed_length
    )
    data = {
        "revision": REVISION,
        "units": {"linear": "mm", "angular": "deg"},
        "coordinate_system": {
            "X": "main flow toward external Robozon Track 2",
            "Y": "left/right across main flow; C is +Y, D is -Y",
            "Z": "up; conveyor surface Z=82",
        },
        "route_graph": {
            "B": [
                "A_input",
                "six_side_CV",
                "ZPA_buffer",
                "divert_C_neutral",
                "divert_D_neutral",
                "B_center",
                "external_Track2_infeed",
            ],
            "C": [
                "divert_C_active",
                "powered_nosebar_transfer_C",
                "C_takeaway",
                "C_active_centering",
                "C_oversize_inspection",
                "C_outfeed",
                "powered_corner_C",
                "C_ZPA_1",
                "C_ZPA_2_manual_pick",
            ],
            "D": [
                "divert_D_active",
                "powered_nosebar_transfer_D",
                "D_takeaway",
                "D_active_centering",
                "D_carton_stabilizer",
                "D_outfeed",
                "powered_corner_D_east",
                "D_ZPA_east",
                "powered_corner_D_north",
                "D_ZPA_north_1_to_4",
                "D_gap_controlled_45deg_merge",
                "B_center",
                "external_Track2_infeed",
            ],
        },
        "joints": [
            {
                "id": "J-C-DIVERT-YAW",
                "assembly": "RH3D-ASM-040",
                "type": "revolute_synchronized",
                "axis": [0, 0, 1],
                "count": P.cassette_count,
                "range": [-P.c_angle_deg, P.c_angle_deg],
                "working": P.c_angle_deg,
                "hardware": "M4x25 + washer + M4 nyloc; do not clamp pivot",
            },
            {
                "id": "J-D-DIVERT-YAW",
                "assembly": "RH3D-ASM-050",
                "type": "revolute_synchronized",
                "axis": [0, 0, 1],
                "count": P.cassette_count,
                "range": [-P.d_angle_deg, P.d_angle_deg],
                "working": -P.d_angle_deg,
                "hardware": "M4x25 + washer + M4 nyloc; do not clamp pivot",
            },
            {
                "id": "J-C-CENTER",
                "assembly": "RH3D-ASM-065",
                "type": "symmetric_prismatic",
                "axis": [0, 1, 0],
                "free_gap_range": [P.centering_work_gap_c, P.centering_service_gap],
                "working": P.centering_work_gap_c,
                "drive": "NEMA17 + opposed T8x2 + GT2 16T",
            },
            {
                "id": "J-D-CENTER",
                "assembly": "RH3D-ASM-075",
                "type": "symmetric_prismatic",
                "axis": [0, 1, 0],
                "free_gap_range": [P.centering_work_gap_d, P.centering_service_gap],
                "working": P.centering_work_gap_d,
                "drive": "NEMA17 + opposed T8x2 + GT2 16T",
            },
            {
                "id": "J-C-BAND-GUIDES",
                "assembly": "RH3D-ASM-066",
                "type": "revolute_mirrored",
                "axis": [1, 0, 0],
                "count": 2,
                "range": [0, 105],
                "working": 70,
                "drive": "2x MG996R + M4x25 pivots",
            },
            {
                "id": "J-D-FOLD-L",
                "assembly": "RH3D-ASM-076",
                "type": "revolute",
                "axis": [1, 0, 0],
                "range": [0, 105],
                "working": 78,
                "drive": "MG996R + M4 pivot shaft",
            },
            {
                "id": "J-D-FOLD-R",
                "assembly": "RH3D-ASM-076",
                "type": "revolute_mirrored",
                "axis": [1, 0, 0],
                "range": [0, -105],
                "working": -78,
                "drive": "MG996R + M4 pivot shaft",
            },
            {
                "id": "J-C-CORNER-LIFT",
                "assembly": "RH3D-ASM-110",
                "type": "prismatic",
                "axis": [0, 0, 1],
                "range": [0, 2.5],
                "working": 2.5,
                "drive": "MG996R eccentric shaft",
            },
            {
                "id": "J-D-CORNER-LIFT-1-2",
                "assembly": "RH3D-ASM-120",
                "type": "prismatic_synchronized",
                "axis": [0, 0, 1],
                "count": 2,
                "range": [0, 2.5],
                "working": 2.5,
                "drive": "MG996R eccentric shaft",
            },
        ],
        "powered_belts": {
            "count_zoned_straight": 25,
            "count_right_angle_pop_up": 3,
            "nominal_surface_z": P.table_surface_z,
            "branch_entry_width": P.belt_clear_width,
            "D_return_north_zone_length": P.d_return_north_length / P.d_return_north_zones,
            "branch_total_before_terminal_corner": branch_total,
        },
        "controller_partition": {
            "Raspberry_Pi_5_x3": [
                "two CSI cameras per node; six cameras total",
                "shared GPIO capture request + PTP frame timestamps + encoder position",
                "Camera Module 3 rolling-shutter skew must be calibrated or rejected",
                "barcode/OCR/CV",
                "dimension and category result",
                "result timestamp and tracking id",
            ],
            "Arduino_Mega_2560": [
                "photoeyes and encoder",
                "motor PWM/enable",
                "servo and NEMA motion",
                "ZPA occupancy state machine",
                "Track2 ready/jam dry-contact",
                "emergency-stop monitored enable",
            ],
            "RS485_zone_nodes_x7": [
                "Arduino Nano/ATmega328P + isolated RS485",
                "two TB6612FNG dual H-bridges per pod",
                "four independent DC motors per pod; 28 channels total",
                "local fuse and 12 V to 5 V buck",
                "fail-safe stop on heartbeat timeout",
            ],
        },
        "suggested_io": {
            "DI": {
                "2": "scanner entry photoeye interrupt",
                "3": "main encoder interrupt",
                "18": "Track2 READY",
                "19": "Track2 JAM/FAULT",
                "20": "E-stop feedback",
                "22-37": "zone photoeyes",
                "38-41": "centering endstops",
            },
            "DO_PWM": {
                "4-13": "bench/service override only",
                "PCA9685_x2": "18 servos via isolated 6 V supply",
            },
            "communications": {
                "Serial1": "Pi 5 framed messages with CRC and parcel id",
                "Serial2": "isolated RS485 bus to seven four-motor zone pods",
                "I2C": "optional current/temperature monitors only",
            },
        },
        "state_exports": {
            "centering_C": ["open", "working", "service"],
            "repack_C": ["open", "tensioned", "service"],
            "centering_D": ["open", "working", "service"],
            "repack_D": ["open", "folded", "service"],
            "divert_C": ["neutral", "active"],
            "divert_D": ["neutral", "active"],
        },
    }
    (BOM_DIR / f"RH3D_kinematics_rev{REVISION}.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2),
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
- Circle coefficient: configurable; revD default {P.circle_ratio_default:.1f}. Customer PDF page 7 is internally
  inconsistent: prose says 0.7 while the formula and examples say 0.8. Default 0.8 matches the diagram and
  current CV specification; customer confirmation remains mandatory.
- Kinematics: six yaw cassettes per divert module, synchronized by one tie bar.
- Divert roller face: {P.roller_face:.1f} mm versus {P.belt_clear_width:.1f} mm belt;
  0.5 mm uncovered margin per side.
- C active yaw: {P.c_angle_deg:.1f} deg; D active yaw: {P.d_angle_deg:.1f} deg.
- Nominal diametral moving clearance: {P.moving_clearance_diametral:.1f} mm.
- Branch C direction: +Y; branch D direction: -Y. Each branch starts with a fifth, independently
  driven 65 mm nosebar belt; there are no passive red/purple transfer plates at the divert exit.
- C is centered, strap-stabilized and terminates in two independent powered ZPA
  zones for oversize/manual pick; it is not falsely reclassified as Track-2-compatible.
- D passes through active symmetric centering and the carton stabilizer, then returns through
  six powered ZPA zones and a 45-degree gap-controlled merge before Track 2.
- Six-side scanner: {P.scanner_camera_count} Camera Module 3 Wide positions, two independently
  driven belt halves and a {P.scanner_window_length:.1f} mm bottom optical window.
- Compute partition: three synchronized Raspberry Pi 5 nodes (two CSI cameras each) for CV;
  Arduino Mega 2560 for supervision and seven RS485 zone pods for 28 DC motors.
- Main sorter after point B is an external Track-2 interface. No fabricated 8-bin or 8-sector topology
  is included.
- MASTER_FULL_DETAIL is the exact canonical working-state assembly. It contains no LOD substitutes;
  mutually exclusive C/D active and service poses remain separate STEP files for animation instead of
  being stacked into geometrically impossible duplicate bodies.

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
The C strap stabilizer and D carton stabilizer are mechanically animated demonstrator concepts.
Strap tension and seal/cut force, cardboard grain direction, folding force, tape adhesion and recovery
from a failed consumable feed require a physical DOE before either cell can be represented as
production packaging equipment.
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
    master_full_detail = make_master_full_detail_assembly(full_states["B"])
    review_assembly = make_full_assembly(
        assemblies,
        "B",
        include_foundation=False,
    )
    review_lod = make_review_lod_assembly()
    checks: list[str] = []
    checks.extend(validate_part_envelopes(parts))
    checks.extend(validate_divert_kinematics(1, P.c_angle_deg))
    checks.extend(validate_divert_kinematics(-1, P.d_angle_deg))
    checks.extend(validate_repack_kinematics())
    checks.extend(validate_architecture(assemblies, full_states))
    checks.extend(validate_step_roundtrip(parts, assemblies, full_states))
    checks.extend(validate_master_full_detail(master_full_detail, full_states["B"]))
    part_rows = export_parts(parts)
    checks.extend(validate_exported_step_parts(parts))
    checks.extend(validate_exported_stl_meshes(parts))
    export_assemblies(
        assemblies,
        full_states,
        master_full_detail,
        review_assembly,
        review_lod,
    )
    export_svg_previews(assemblies, review_lod)
    hardware_summary = write_hardware_ledger(full_states["B"])
    purchased = purchased_records()
    write_bom(part_rows, purchased)
    write_kinematics_manifest()
    write_validation_report(checks)
    print(f"Generated print-ready CAD package: {OUT}")
    print(f"Printable parts: {len(parts)}")
    print(f"Assembly STEP files: {len(assemblies) + len(full_states) + 4}")
    print(f"Hardware ledger entries: {sum(hardware_summary.values())}")
    print(f"Validation checks: {len(checks)}")


if __name__ == "__main__":
    main()
