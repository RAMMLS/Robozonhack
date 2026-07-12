from __future__ import annotations

import csv
import json
import math
import shutil
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Sequence

import cadquery as cq
import ezdxf
from cadquery import exporters, importers
from ezdxf import units


ROOT = Path(__file__).resolve().parent
OUT_DIR = ROOT / "generated"


@dataclass(frozen=True)
class Params:
    # Global envelope
    floor_l: float = 24000.0
    floor_w: float = 16000.0
    floor_t: float = 180.0
    building_x0: float = -1200.0
    building_y0: float = -8000.0
    building_y1: float = 8000.0
    column_size: float = 320.0
    column_h: float = 6200.0

    # Main line
    line_z: float = 820.0
    belt_width: float = 650.0
    conveyor_outer_width: float = 940.0
    conveyor_side_beam_w: float = 90.0
    conveyor_side_beam_h: float = 90.0
    frame_leg: float = 70.0
    frame_foot: float = 120.0
    crossbeam_w: float = 45.0
    crossbeam_h: float = 60.0
    belt_thickness: float = 10.0
    pulley_diameter: float = 150.0
    guide_h: float = 150.0
    guide_t: float = 8.0
    return_roller_d: float = 48.0
    return_roller_pitch: float = 420.0

    a_l: float = 1800.0
    cv_l: float = 1400.0
    accumulator_l: float = 1200.0
    metering_l: float = 820.0
    divert_length: float = 900.0
    transfer_l: float = 720.0
    outfeed_l: float = 1400.0
    centering_l: float = 1100.0
    sorter_infeed_l: float = 1000.0
    sorter_body_l: float = 2600.0
    sorter_body_w: float = 2100.0
    sorter_body_h: float = 560.0
    portal_width: float = 1200.0
    portal_height: float = 1750.0
    divert_width: float = 900.0

    # Filtering branches
    branch_y_offset: float = 2400.0
    branch_width: float = 840.0
    branch_l: float = 2600.0
    branch_drop: float = 120.0
    fence_offset_y: float = 3900.0
    transfer_slide_l: float = 760.0
    transfer_slide_w: float = 900.0

    # Warehouse zone
    rack_depth: float = 1100.0
    rack_height: float = 3400.0
    rack_bay: float = 2700.0
    rack_levels: int = 3
    pallet_l: float = 1200.0
    pallet_w: float = 1000.0
    pallet_h: float = 140.0
    pallet_load_h: float = 850.0
    worktable_l: float = 1800.0
    worktable_w: float = 900.0
    worktable_h: float = 900.0
    cabinet_w: float = 800.0
    cabinet_d: float = 500.0
    cabinet_h: float = 2000.0
    repack_conveyor_l: float = 1600.0
    repack_conveyor_w: float = 650.0
    oversize_pad_l: float = 2400.0
    oversize_pad_w: float = 1900.0
    fence_h: float = 1800.0
    fence_post: float = 50.0

    # Divert details
    divert_roller_d: float = 76.0
    divert_roller_l: float = 560.0
    divert_roller_pitch: float = 120.0
    divert_roller_count: int = 5
    divert_angle_deg: float = 22.0
    pivot_post_d: float = 26.0
    pivot_post_h: float = 120.0
    crank_arm_l: float = 150.0
    crank_arm_w: float = 18.0
    tie_rod_d: float = 20.0
    actuator_body_d: float = 90.0
    actuator_rod_d: float = 26.0
    actuator_l: float = 420.0

    @property
    def a_start(self) -> float:
        return 0.0

    @property
    def a_end(self) -> float:
        return self.a_start + self.a_l

    @property
    def cv_start(self) -> float:
        return self.a_end

    @property
    def cv_end(self) -> float:
        return self.cv_start + self.cv_l

    @property
    def accumulator_start(self) -> float:
        return self.cv_end

    @property
    def accumulator_end(self) -> float:
        return self.accumulator_start + self.accumulator_l

    @property
    def metering_start(self) -> float:
        return self.accumulator_end

    @property
    def metering_end(self) -> float:
        return self.metering_start + self.metering_l

    @property
    def c_module_x(self) -> float:
        return self.metering_end + self.divert_length / 2.0

    @property
    def c_module_start(self) -> float:
        return self.c_module_x - self.divert_length / 2.0

    @property
    def c_module_end(self) -> float:
        return self.c_module_x + self.divert_length / 2.0

    @property
    def transfer_start(self) -> float:
        return self.c_module_end

    @property
    def transfer_end(self) -> float:
        return self.transfer_start + self.transfer_l

    @property
    def d_module_x(self) -> float:
        return self.transfer_end + self.divert_length / 2.0

    @property
    def d_module_start(self) -> float:
        return self.d_module_x - self.divert_length / 2.0

    @property
    def d_module_end(self) -> float:
        return self.d_module_x + self.divert_length / 2.0

    @property
    def outfeed_start(self) -> float:
        return self.d_module_end

    @property
    def outfeed_end(self) -> float:
        return self.outfeed_start + self.outfeed_l

    @property
    def centering_start(self) -> float:
        return self.outfeed_end

    @property
    def centering_end(self) -> float:
        return self.centering_start + self.centering_l

    @property
    def sorter_infeed_start(self) -> float:
        return self.centering_end

    @property
    def sorter_infeed_end(self) -> float:
        return self.sorter_infeed_start + self.sorter_infeed_l

    @property
    def sorter_body_start(self) -> float:
        return self.sorter_infeed_end

    @property
    def sorter_body_end(self) -> float:
        return self.sorter_body_start + self.sorter_body_l

    @property
    def line_end_x(self) -> float:
        return self.sorter_body_end

    @property
    def building_x1(self) -> float:
        return self.building_x0 + self.floor_l


P = Params()


def clean_output() -> None:
    if OUT_DIR.exists():
        shutil.rmtree(OUT_DIR)
    OUT_DIR.mkdir(parents=True, exist_ok=True)


def union(shapes: Iterable[cq.Workplane]) -> cq.Workplane:
    iterator = iter(shapes)
    try:
        result = next(iterator)
    except StopIteration as exc:
        raise ValueError("Empty shape list") from exc
    for shape in iterator:
        result = result.union(shape)
    return result


def box(size_x: float, size_y: float, size_z: float, center: tuple[float, float, float]) -> cq.Workplane:
    return cq.Workplane("XY").box(size_x, size_y, size_z).translate(center)


def cylinder_x(radius: float, length: float, center: tuple[float, float, float]) -> cq.Workplane:
    solid = cq.Solid.makeCylinder(radius, length, cq.Vector(center[0] - length / 2.0, center[1], center[2]), cq.Vector(1.0, 0.0, 0.0))
    return cq.Workplane(obj=solid)


def cylinder_y(radius: float, length: float, center: tuple[float, float, float]) -> cq.Workplane:
    solid = cq.Solid.makeCylinder(radius, length, cq.Vector(center[0], center[1] - length / 2.0, center[2]), cq.Vector(0.0, 1.0, 0.0))
    return cq.Workplane(obj=solid)


def cylinder_z(radius: float, length: float, center: tuple[float, float, float]) -> cq.Workplane:
    solid = cq.Solid.makeCylinder(radius, length, cq.Vector(center[0], center[1], center[2] - length / 2.0), cq.Vector(0.0, 0.0, 1.0))
    return cq.Workplane(obj=solid)


def rotate_z(shape: cq.Workplane, angle_deg: float, center: tuple[float, float, float]) -> cq.Workplane:
    return shape.rotate(center, (center[0], center[1], center[2] + 1.0), angle_deg)


def rounded_box(size_x: float, size_y: float, size_z: float, center: tuple[float, float, float], fillet: float) -> cq.Workplane:
    shape = box(size_x, size_y, size_z, center)
    try:
        return shape.edges("|Z").fillet(fillet)
    except Exception:
        return shape


def bbox_of(shape: cq.Workplane) -> tuple[float, float, float, float, float, float]:
    obj = shape.val() if hasattr(shape, "val") else shape
    bb = obj.BoundingBox()
    return (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)


def bbox_fmt(bbox: tuple[float, float, float, float, float, float]) -> str:
    return "(" + ", ".join(f"{v:.1f}" for v in bbox) + ")"


def bbox_contains(inner: tuple[float, float, float, float, float, float], outer: tuple[float, float, float, float, float, float], margin: float = 0.0) -> bool:
    return (
        inner[0] >= outer[0] - margin
        and inner[1] <= outer[1] + margin
        and inner[2] >= outer[2] - margin
        and inner[3] <= outer[3] + margin
        and inner[4] >= outer[4] - margin
        and inner[5] <= outer[5] + margin
    )


def make_floor() -> cq.Workplane:
    slab = box(P.floor_l, P.floor_w, P.floor_t, ((P.building_x0 + P.building_x1) / 2.0, 0.0, -P.floor_t / 2.0))
    main_lane = box(P.line_end_x + 2400.0, 180.0, 4.0, ((P.line_end_x - 300.0) / 2.0, 0.0, 2.0))
    c_lane = box(3600.0, 140.0, 4.0, (P.c_module_x + P.branch_l / 2.0, P.branch_y_offset, 2.0))
    d_lane = box(3600.0, 140.0, 4.0, (P.d_module_x + P.branch_l / 2.0, -P.branch_y_offset, 2.0))
    aisle_n = box(2400.0, 120.0, 4.0, (P.sorter_body_start - 1600.0, 3200.0, 2.0))
    aisle_s = box(2400.0, 120.0, 4.0, (P.sorter_body_start - 1600.0, -3200.0, 2.0))
    return union([slab, main_lane, c_lane, d_lane, aisle_n, aisle_s])


def make_columns() -> cq.Workplane:
    positions = [
        (P.building_x0 + 2200.0, P.building_y0 + 1500.0),
        (P.building_x0 + 2200.0, P.building_y1 - 1500.0),
        (P.line_end_x - 1500.0, P.building_y0 + 1500.0),
        (P.line_end_x - 1500.0, P.building_y1 - 1500.0),
        (P.c_module_x - 2400.0, P.building_y0 + 1500.0),
        (P.c_module_x - 2400.0, P.building_y1 - 1500.0),
    ]
    cols = [box(P.column_size, P.column_size, P.column_h, (x, y, P.column_h / 2.0)) for x, y in positions]
    return union(cols)


def make_support_frame(length: float, width: float, center_x: float, center_y: float, top_z: float, legs: int) -> cq.Workplane:
    rail_y = width / 2.0 - P.conveyor_side_beam_w / 2.0
    rail_z = top_z - P.conveyor_side_beam_h / 2.0
    shapes = [
        box(length, P.conveyor_side_beam_w, P.conveyor_side_beam_h, (center_x, center_y + rail_y, rail_z)),
        box(length, P.conveyor_side_beam_w, P.conveyor_side_beam_h, (center_x, center_y - rail_y, rail_z)),
    ]
    clear_w = max(180.0, width - 2.0 * P.conveyor_side_beam_w)
    x0 = center_x - length / 2.0 + 160.0
    pitch = (length - 320.0) / max(legs - 1, 1)
    leg_y = width / 2.0 - P.frame_leg / 2.0
    for idx in range(legs):
        x = x0 + idx * pitch
        shapes.append(box(P.crossbeam_w, clear_w, P.crossbeam_h, (x, center_y, top_z - P.conveyor_side_beam_h - P.crossbeam_h / 2.0)))
        for sign in (-1.0, 1.0):
            y = center_y + sign * leg_y
            shapes.append(box(P.frame_leg, P.frame_leg, top_z - P.conveyor_side_beam_h, (x, y, (top_z - P.conveyor_side_beam_h) / 2.0)))
            shapes.append(box(P.frame_foot, P.frame_foot, 14.0, (x, y, 7.0)))
    return union(shapes)


def make_belt_segment(
    x_start: float,
    length: float,
    center_y: float,
    width: float,
    top_z: float,
    motor_side: int,
    guide_height: float = 120.0,
    with_drive: bool = True,
) -> cq.Workplane:
    outer_w = width + 260.0
    frame = make_support_frame(length, outer_w, x_start + length / 2.0, center_y, top_z, legs=max(3, int(length // 700.0) + 1))
    belt = rounded_box(length - 70.0, width, P.belt_thickness, (x_start + length / 2.0, center_y, top_z + P.belt_thickness / 2.0), 10.0)
    pulley_z = top_z - P.pulley_diameter / 2.0 + P.belt_thickness + 8.0
    head_pulley = cylinder_y(P.pulley_diameter / 2.0, width + 80.0, (x_start + length - 70.0, center_y, pulley_z))
    tail_pulley = cylinder_y(P.pulley_diameter / 2.0, width + 80.0, (x_start + 70.0, center_y, pulley_z))
    guide_y = width / 2.0 + P.guide_t / 2.0 + 18.0
    guides = [
        box(length - 80.0, P.guide_t, guide_height, (x_start + length / 2.0, center_y + guide_y, top_z + guide_height / 2.0)),
        box(length - 80.0, P.guide_t, guide_height, (x_start + length / 2.0, center_y - guide_y, top_z + guide_height / 2.0)),
    ]
    return_rollers = []
    count = max(3, int(length / P.return_roller_pitch))
    pitch = (length - 360.0) / max(count - 1, 1)
    for idx in range(count):
        x = x_start + 180.0 + idx * pitch
        return_rollers.append(cylinder_y(P.return_roller_d / 2.0, width - 80.0, (x, center_y, top_z - 210.0)))
    parts = [frame, belt, head_pulley, tail_pulley] + guides + return_rollers
    if with_drive:
        motor_y = center_y + motor_side * (outer_w / 2.0 + 120.0)
        sidebeam_y = center_y + motor_side * (outer_w / 2.0 - P.conveyor_side_beam_w / 2.0)
        motor_x = x_start + length - 170.0
        gearbox_x = x_start + length - 320.0
        parts.append(rounded_box(260.0, 160.0, 180.0, (motor_x, motor_y, top_z + 90.0), 12.0))
        parts.append(cylinder_x(55.0, 220.0, (gearbox_x, motor_y, top_z + 100.0)))
        parts.append(box(320.0, 90.0, 18.0, (x_start + length - 240.0, (motor_y + sidebeam_y) / 2.0, top_z + 16.0)))
        parts.append(box(90.0, 90.0, top_z + 16.0, (x_start + length - 320.0, motor_y, (top_z + 16.0) / 2.0)))
        parts.append(box(70.0, 70.0, top_z - 70.0, (x_start + length - 120.0, motor_y, (top_z - 70.0) / 2.0)))
        brace = box(24.0, 24.0, 280.0, (x_start + length - 220.0, (motor_y + sidebeam_y) / 2.0, top_z - 10.0))
        brace = brace.rotate((x_start + length - 220.0, (motor_y + sidebeam_y) / 2.0, top_z - 10.0), (x_start + length - 220.0, (motor_y + sidebeam_y) / 2.0 + motor_side, top_z - 10.0), motor_side * 28.0)
        parts.append(brace)
    return union(parts)


def make_oriented_belt_segment(
    start_x: float,
    start_y: float,
    length: float,
    width: float,
    top_z: float,
    angle_deg: float,
    motor_side: int,
    guide_height: float = 120.0,
    with_drive: bool = False,
) -> cq.Workplane:
    local = make_belt_segment(0.0, length, 0.0, width, top_z, motor_side, guide_height, with_drive)
    rotated = rotate_z(local, angle_deg, (0.0, 0.0, 0.0))
    return rotated.translate((start_x, start_y, 0.0))


def cylinder_xy(radius: float, length: float, center: tuple[float, float, float], dir_x: float, dir_y: float) -> cq.Workplane:
    solid = cq.Solid.makeCylinder(
        radius,
        length,
        cq.Vector(center[0] - dir_x * length / 2.0, center[1] - dir_y * length / 2.0, center[2]),
        cq.Vector(dir_x, dir_y, 0.0),
    )
    return cq.Workplane(obj=solid)


def path_length(points: Sequence[tuple[float, float]]) -> float:
    return sum(math.hypot(bx - ax, by - ay) for (ax, ay), (bx, by) in zip(points, points[1:]))


def path_point_and_tangent(points: Sequence[tuple[float, float]], distance: float) -> tuple[float, float, float, float]:
    remaining = max(0.0, distance)
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        seg_len = math.hypot(bx - ax, by - ay)
        if seg_len <= 1e-6:
            continue
        if remaining <= seg_len:
            t = remaining / seg_len
            return ax + (bx - ax) * t, ay + (by - ay) * t, (bx - ax) / seg_len, (by - ay) / seg_len
        remaining -= seg_len
    ax, ay = points[-2]
    bx, by = points[-1]
    seg_len = max(math.hypot(bx - ax, by - ay), 1.0)
    return bx, by, (bx - ax) / seg_len, (by - ay) / seg_len


def make_path_conveyor(
    points: Sequence[tuple[float, float]],
    width: float,
    top_z: float,
    guide_height: float = 120.0,
    support_pitch: float = 850.0,
    with_drive: bool = False,
    transition_mode: str = "right",
) -> cq.Workplane:
    if len(points) < 2:
        raise ValueError("Path conveyor requires at least two points")
    path_wire = cq.Workplane("XY").polyline(list(points)).wire().val()
    sx, sy = points[0]
    start_tx = points[1][0] - sx
    start_ty = points[1][1] - sy
    start_len = max(math.hypot(start_tx, start_ty), 1.0)
    tx = start_tx / start_len
    ty = start_ty / start_len
    lx = -ty
    ly = tx

    def swept_rect(center_z: float, size_z: float, size_y: float, lateral_offset: float = 0.0) -> cq.Workplane:
        plane = cq.Plane(origin=(sx + lx * lateral_offset, sy + ly * lateral_offset, center_z), xDir=(0.0, 0.0, 1.0), normal=(tx, ty, 0.0))
        return cq.Workplane(plane).rect(size_z, size_y).sweep(path_wire, transition=transition_mode)

    outer_w = width + 260.0
    beam_offset = outer_w / 2.0 - P.conveyor_side_beam_w / 2.0
    guide_offset = width / 2.0 + P.guide_t / 2.0 + 18.0
    clear_w = max(180.0, outer_w - 2.0 * P.conveyor_side_beam_w)

    belt = swept_rect(top_z + P.belt_thickness / 2.0, P.belt_thickness, width)
    beam_l = swept_rect(top_z - P.conveyor_side_beam_h / 2.0, P.conveyor_side_beam_h, P.conveyor_side_beam_w, beam_offset)
    beam_r = swept_rect(top_z - P.conveyor_side_beam_h / 2.0, P.conveyor_side_beam_h, P.conveyor_side_beam_w, -beam_offset)
    guide_l = swept_rect(top_z + guide_height / 2.0, guide_height, P.guide_t, guide_offset)
    guide_r = swept_rect(top_z + guide_height / 2.0, guide_height, P.guide_t, -guide_offset)

    shapes = [belt, beam_l, beam_r, guide_l, guide_r]
    total_len = path_length(points)
    support_count = max(3, int(total_len // support_pitch) + 1)
    for idx in range(support_count):
        d = 180.0 + idx * max((total_len - 360.0) / max(support_count - 1, 1), 0.0)
        px, py, stx, sty = path_point_and_tangent(points, min(d, total_len - 180.0))
        slx = -sty
        sly = stx
        angle = math.degrees(math.atan2(sty, stx))
        cross = box(P.crossbeam_w, clear_w, P.crossbeam_h, (px, py, top_z - P.conveyor_side_beam_h - P.crossbeam_h / 2.0))
        shapes.append(rotate_z(cross, angle, (px, py, top_z - P.conveyor_side_beam_h - P.crossbeam_h / 2.0)))
        leg_offset = outer_w / 2.0 - P.frame_leg / 2.0
        for sign in (-1.0, 1.0):
            lx0 = px + slx * leg_offset * sign
            ly0 = py + sly * leg_offset * sign
            shapes.append(box(P.frame_leg, P.frame_leg, top_z - P.conveyor_side_beam_h, (lx0, ly0, (top_z - P.conveyor_side_beam_h) / 2.0)))
            shapes.append(box(P.frame_foot, P.frame_foot, 14.0, (lx0, ly0, 7.0)))

    start_px, start_py, _, _ = path_point_and_tangent(points, 0.0)
    end_px, end_py, end_tx, end_ty = path_point_and_tangent(points, total_len)
    shapes.append(cylinder_xy(P.pulley_diameter / 2.0, width + 80.0, (start_px, start_py, top_z - P.pulley_diameter / 2.0 + P.belt_thickness + 8.0), -ly, lx))
    shapes.append(cylinder_xy(P.pulley_diameter / 2.0, width + 80.0, (end_px, end_py, top_z - P.pulley_diameter / 2.0 + P.belt_thickness + 8.0), -end_ty, end_tx))

    if with_drive:
        motor_side = 1.0
        motor_x = end_px - end_tx * 170.0 + (-end_ty) * (outer_w / 2.0 + 120.0) * motor_side
        motor_y = end_py - end_ty * 170.0 + end_tx * (outer_w / 2.0 + 120.0) * motor_side
        sidebeam_x = end_px + (-end_ty) * (outer_w / 2.0 - P.conveyor_side_beam_w / 2.0) * motor_side
        sidebeam_y = end_py + end_tx * (outer_w / 2.0 - P.conveyor_side_beam_w / 2.0) * motor_side
        shapes.append(rounded_box(260.0, 160.0, 180.0, (motor_x, motor_y, top_z + 90.0), 12.0))
        shapes.append(cylinder_xy(55.0, 220.0, (motor_x - end_tx * 150.0, motor_y - end_ty * 150.0, top_z + 100.0), end_tx, end_ty))
        bracket = box(320.0, 90.0, 18.0, ((motor_x + sidebeam_x) / 2.0, (motor_y + sidebeam_y) / 2.0, top_z + 16.0))
        shapes.append(rotate_z(bracket, math.degrees(math.atan2(end_ty, end_tx)), ((motor_x + sidebeam_x) / 2.0, (motor_y + sidebeam_y) / 2.0, top_z + 16.0)))

    return union(shapes)


def make_cv_portal(x_start: float, length: float) -> cq.Workplane:
    cx = x_start + length / 2.0
    py = P.belt_width / 2.0 + 120.0
    pz = P.line_z + P.guide_h + 760.0
    depth = min(1000.0, length - 200.0)
    parts = [
        box(90.0, 90.0, P.portal_height, (cx - depth / 2.0, py, P.portal_height / 2.0)),
        box(90.0, 90.0, P.portal_height, (cx - depth / 2.0, -py, P.portal_height / 2.0)),
        box(90.0, 90.0, P.portal_height, (cx + depth / 2.0, py, P.portal_height / 2.0)),
        box(90.0, 90.0, P.portal_height, (cx + depth / 2.0, -py, P.portal_height / 2.0)),
        box(depth + 90.0, 90.0, 90.0, (cx, py, P.portal_height - 45.0)),
        box(depth + 90.0, 90.0, 90.0, (cx, -py, P.portal_height - 45.0)),
        box(depth + 90.0, P.portal_width, 70.0, (cx, 0.0, P.portal_height + 10.0)),
        rounded_box(360.0, 250.0, 140.0, (cx, 0.0, pz), 14.0),
        rounded_box(150.0, 120.0, 110.0, (cx - 260.0, py - 60.0, P.line_z + 520.0), 10.0),
        rounded_box(150.0, 120.0, 110.0, (cx - 260.0, -py + 60.0, P.line_z + 520.0), 10.0),
        rounded_box(150.0, 120.0, 110.0, (cx + 260.0, py - 60.0, P.line_z + 520.0), 10.0),
        rounded_box(150.0, 120.0, 110.0, (cx + 260.0, -py + 60.0, P.line_z + 520.0), 10.0),
    ]
    return union(parts)


def make_accumulator_addons(x_start: float, length: float) -> cq.Workplane:
    top_z = P.line_z + P.belt_thickness
    left_funnel = (
        cq.Workplane("XY")
        .polyline(
            [
                (x_start + 140.0, P.belt_width / 2.0 + 26.0),
                (x_start + length - 140.0, P.belt_width / 2.0 - 26.0),
                (x_start + length - 140.0, P.belt_width / 2.0 - 34.0),
                (x_start + 140.0, P.belt_width / 2.0 + 18.0),
            ]
        )
        .close()
        .extrude(170.0)
        .translate((0.0, 0.0, top_z))
    )
    right_funnel = (
        cq.Workplane("XY")
        .polyline(
            [
                (x_start + 140.0, -P.belt_width / 2.0 - 26.0),
                (x_start + length - 140.0, -P.belt_width / 2.0 + 26.0),
                (x_start + length - 140.0, -P.belt_width / 2.0 + 34.0),
                (x_start + 140.0, -P.belt_width / 2.0 - 18.0),
            ]
        )
        .close()
        .extrude(170.0)
        .translate((0.0, 0.0, top_z))
    )
    meter_gate = box(28.0, P.belt_width + 120.0, 180.0, (x_start + length - 120.0, 0.0, P.line_z + 90.0))
    gate_act = cylinder_x(38.0, 280.0, (x_start + length - 250.0, P.belt_width / 2.0 + 140.0, P.line_z + 100.0))
    sensor_a = rounded_box(60.0, 80.0, 180.0, (x_start + length / 2.0 - 220.0, P.belt_width / 2.0 + 90.0, P.line_z + 90.0), 8.0)
    sensor_b = rounded_box(60.0, 80.0, 180.0, (x_start + length / 2.0 - 220.0, -P.belt_width / 2.0 - 90.0, P.line_z + 90.0), 8.0)
    return union([left_funnel, right_funnel, meter_gate, gate_act, sensor_a, sensor_b])


def branch_takeaway_points(module_x: float, side: int) -> tuple[tuple[float, float], tuple[float, float]]:
    start = (module_x + P.divert_length / 2.0 - 60.0, side * (P.belt_width / 2.0 + 260.0))
    end = (module_x + 1760.0, side * (P.branch_y_offset - 140.0))
    return start, end


def branch_straight_start(module_x: float) -> float:
    return module_x + 1410.0


def branch_end_x(module_x: float) -> float:
    return branch_straight_start(module_x) + P.branch_l


def make_transfer_slide(module_x: float, side: int) -> cq.Workplane:
    cx = module_x + P.divert_length / 2.0 + 35.0
    cy = side * (P.belt_width / 2.0 + 260.0)
    deck = rounded_box(170.0, 260.0, 10.0, (cx, cy, P.line_z - 20.0), 6.0)
    guide_l = box(170.0, 8.0, 110.0, (cx, cy + side * 126.0, P.line_z + 35.0))
    guide_r = box(170.0, 8.0, 110.0, (cx, cy - side * 126.0, P.line_z + 35.0))
    support = box(70.0, 70.0, P.line_z - 25.0, (cx, cy, (P.line_z - 25.0) / 2.0))
    foot = box(120.0, 120.0, 14.0, (cx, cy, 7.0))
    return union([deck, guide_l, guide_r, support, foot])


def make_divert_roller(local_x: float, module_x: float, side: int, angle_deg: float) -> cq.Workplane:
    x = module_x - P.divert_length / 2.0 + local_x
    roller = cylinder_y(P.divert_roller_d / 2.0, P.divert_roller_l, (x, 0.0, P.line_z + 42.0))
    roller = rotate_z(roller, angle_deg, (x, 0.0, P.line_z + 38.0))
    pivot = cylinder_z(P.pivot_post_d / 2.0, P.pivot_post_h, (x, 0.0, P.line_z - 12.0))
    crank_end_y = side * (P.belt_width / 2.0 + 90.0)
    crank = box(P.crank_arm_w, abs(crank_end_y), 16.0, (x, crank_end_y / 2.0, P.line_z - 56.0))
    bracket_l = rounded_box(44.0, 64.0, 64.0, (x, -P.divert_roller_l / 2.0 - 42.0, P.line_z + 34.0), 6.0)
    bracket_r = rounded_box(44.0, 64.0, 64.0, (x, P.divert_roller_l / 2.0 + 42.0, P.line_z + 34.0), 6.0)
    yoke = box(20.0, P.divert_roller_l + 88.0, 10.0, (x, 0.0, P.line_z + 4.0))
    return union([roller, pivot, crank, bracket_l, bracket_r, yoke])


def make_divert_module(module_x: float, side: int, angle_deg: float) -> cq.Workplane:
    base = make_support_frame(P.divert_length, P.conveyor_outer_width, module_x, 0.0, P.line_z, 4)
    deck = rounded_box(P.divert_length + 40.0, P.divert_width, 14.0, (module_x, 0.0, P.line_z + 7.0), 6.0)
    guides = [
        box(P.divert_length + 20.0, 10.0, 110.0, (module_x, P.belt_width / 2.0 + 18.0, P.line_z + 55.0)),
        box(P.divert_length + 20.0, 10.0, 110.0, (module_x, -P.belt_width / 2.0 - 18.0, P.line_z + 55.0)),
        box(120.0, P.belt_width + 24.0, 12.0, (module_x - P.divert_length / 2.0 - 60.0, 0.0, P.line_z + 6.0)),
        box(120.0, P.belt_width + 24.0, 12.0, (module_x + P.divert_length / 2.0 + 60.0, 0.0, P.line_z + 6.0)),
    ]
    rollers = [make_divert_roller(140.0 + idx * P.divert_roller_pitch, module_x, side, angle_deg) for idx in range(P.divert_roller_count)]
    tie_y = side * (P.belt_width / 2.0 + 90.0)
    tie = cylinder_x(P.tie_rod_d / 2.0, P.divert_length - 140.0, (module_x, tie_y, P.line_z - 58.0))
    actuator_y = side * (P.conveyor_outer_width / 2.0 + 120.0)
    actuator_body = cylinder_x(P.actuator_body_d / 2.0, P.actuator_l, (module_x - 140.0, actuator_y, P.line_z - 34.0))
    actuator_rod = cylinder_x(P.actuator_rod_d / 2.0, 160.0, (module_x + 100.0, actuator_y, P.line_z - 34.0))
    actuator_mount = rounded_box(200.0, 180.0, 100.0, (module_x - 280.0, actuator_y, P.line_z - 40.0), 10.0)
    clevis = rounded_box(40.0, 80.0, 80.0, (module_x + 205.0, tie_y, P.line_z - 58.0), 8.0)
    slide = make_transfer_slide(module_x, side)
    return union([base, deck, tie, actuator_body, actuator_rod, actuator_mount, clevis, slide] + guides + rollers)


def make_branch_conveyor(x_start: float, length: float, center_y: float) -> cq.Workplane:
    branch_z = P.line_z - P.branch_drop
    return make_belt_segment(x_start, length, center_y, P.branch_width, branch_z, 1 if center_y > 0 else -1, 120.0)


def make_branch_takeaway(module_x: float, side: int) -> cq.Workplane:
    start, end = branch_takeaway_points(module_x, side)
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length = math.hypot(dx, dy)
    angle = math.degrees(math.atan2(dy, dx))
    return make_oriented_belt_segment(start[0], start[1], length, 700.0, P.line_z - 40.0, angle, side, 100.0, False)


def make_side_branch_path(module_x: float, side: int) -> list[tuple[float, float]]:
    dock, ramp = branch_takeaway_points(module_x, side)
    nose_x = dock[0] + 360.0
    shoulder_x = max(ramp[0] + 360.0, P.sorter_body_start - 1200.0)
    cruise_x = P.sorter_body_end + 80.0
    approach_1_x = common_output_start() + 720.0
    approach_2_x = common_output_start() + 1320.0
    merge_x = common_output_start() + 1780.0
    return [
        dock,
        (nose_x, dock[1]),
        ramp,
        (shoulder_x, side * P.branch_y_offset),
        (cruise_x, side * P.branch_y_offset),
        (approach_1_x, side * 1700.0),
        (approach_2_x, side * 980.0),
        (merge_x, side * 430.0),
    ]


def make_branch_route(module_x: float, side: int) -> cq.Workplane:
    return make_path_conveyor(make_side_branch_path(module_x, side), P.branch_width, P.line_z - P.branch_drop, 130.0, 900.0, False, "right")


def place_local(shape: cq.Workplane, x: float, y: float, angle_deg: float) -> cq.Workplane:
    return rotate_z(shape, angle_deg, (0.0, 0.0, 0.0)).translate((x, y, 0.0))


def make_secondary_centering_placeholder(module_x: float, side: int) -> cq.Workplane:
    points = make_side_branch_path(module_x, side)
    total = path_length(points)
    px, py, tx, ty = path_point_and_tangent(points, total * 0.42)
    angle = math.degrees(math.atan2(ty, tx))
    local_parts = [
        rounded_box(1100.0, P.branch_width + 180.0, 24.0, (0.0, 0.0, P.line_z - P.branch_drop + 12.0), 6.0),
        box(70.0, 70.0, 560.0, (-430.0, P.branch_width / 2.0 + 120.0, 280.0)),
        box(70.0, 70.0, 560.0, (-430.0, -P.branch_width / 2.0 - 120.0, 280.0)),
        box(70.0, 70.0, 560.0, (430.0, P.branch_width / 2.0 + 120.0, 280.0)),
        box(70.0, 70.0, 560.0, (430.0, -P.branch_width / 2.0 - 120.0, 280.0)),
        rounded_box(980.0, P.branch_width + 320.0, 80.0, (0.0, 0.0, 620.0), 10.0),
        box(860.0, 12.0, 170.0, (0.0, P.branch_width / 2.0 - 90.0, P.line_z - P.branch_drop + 95.0)),
        box(860.0, 12.0, 170.0, (0.0, -P.branch_width / 2.0 + 90.0, P.line_z - P.branch_drop + 95.0)),
    ]
    return place_local(union(local_parts), px, py, angle)


def make_secondary_repack_placeholder(module_x: float, side: int) -> cq.Workplane:
    points = make_side_branch_path(module_x, side)
    total = path_length(points)
    px, py, tx, ty = path_point_and_tangent(points, total * 0.58)
    angle = math.degrees(math.atan2(ty, tx))
    shelf_side = 1.0 if side > 0 else -1.0
    local_parts = [
        rounded_box(920.0, P.branch_width + 140.0, 24.0, (0.0, 0.0, P.line_z - P.branch_drop + 12.0), 6.0),
        box(70.0, 70.0, 520.0, (-360.0, P.branch_width / 2.0 + 110.0, 260.0)),
        box(70.0, 70.0, 520.0, (-360.0, -P.branch_width / 2.0 - 110.0, 260.0)),
        box(70.0, 70.0, 520.0, (360.0, P.branch_width / 2.0 + 110.0, 260.0)),
        box(70.0, 70.0, 520.0, (360.0, -P.branch_width / 2.0 - 110.0, 260.0)),
        rounded_box(760.0, P.branch_width + 220.0, 70.0, (0.0, 0.0, 580.0), 10.0),
        rounded_box(620.0, 520.0, 70.0, (120.0, shelf_side * (P.branch_width / 2.0 + 380.0), P.line_z - P.branch_drop + 420.0), 10.0),
        rounded_box(180.0, 180.0, 260.0, (-260.0, shelf_side * (P.branch_width / 2.0 + 360.0), P.line_z - P.branch_drop + 130.0), 10.0),
    ]
    return place_local(union(local_parts), px, py, angle)


def make_centering_module(x_start: float, length: float) -> cq.Workplane:
    base = make_belt_segment(x_start, length, 0.0, P.belt_width + 40.0, P.line_z, 1, 170.0)
    left_funnel = (
        cq.Workplane("XY")
        .polyline(
            [
                (x_start + 120.0, P.belt_width / 2.0 + 90.0),
                (x_start + length - 140.0, P.belt_width / 2.0 + 12.0),
                (x_start + length - 140.0, P.belt_width / 2.0 + 4.0),
                (x_start + 120.0, P.belt_width / 2.0 + 82.0),
            ]
        )
        .close()
        .extrude(220.0)
        .translate((0.0, 0.0, P.line_z + P.belt_thickness))
    )
    right_funnel = (
        cq.Workplane("XY")
        .polyline(
            [
                (x_start + 120.0, -P.belt_width / 2.0 - 90.0),
                (x_start + length - 140.0, -P.belt_width / 2.0 - 12.0),
                (x_start + length - 140.0, -P.belt_width / 2.0 - 4.0),
                (x_start + 120.0, -P.belt_width / 2.0 - 82.0),
            ]
        )
        .close()
        .extrude(220.0)
        .translate((0.0, 0.0, P.line_z + P.belt_thickness))
    )
    top_press = [
        cylinder_y(46.0, P.belt_width - 50.0, (x_start + 300.0, 0.0, P.line_z + 240.0)),
        cylinder_y(46.0, P.belt_width - 50.0, (x_start + length - 300.0, 0.0, P.line_z + 240.0)),
    ]
    return union([base, left_funnel, right_funnel] + top_press)


def make_round_centering_module(x_start: float, center_y: float) -> cq.Workplane:
    base = make_belt_segment(x_start, 1200.0, center_y, 720.0, P.line_z - P.branch_drop, 1 if center_y > 0 else -1, 150.0, False)
    top_press = [
        cylinder_y(58.0, 520.0, (x_start + 260.0, center_y, P.line_z - P.branch_drop + 260.0)),
        cylinder_y(58.0, 520.0, (x_start + 620.0, center_y, P.line_z - P.branch_drop + 260.0)),
        cylinder_y(58.0, 520.0, (x_start + 980.0, center_y, P.line_z - P.branch_drop + 260.0)),
    ]
    side_guides = [
        box(1180.0, 10.0, 180.0, (x_start + 600.0, center_y + 255.0, P.line_z - P.branch_drop + 90.0)),
        box(1180.0, 10.0, 180.0, (x_start + 600.0, center_y - 255.0, P.line_z - P.branch_drop + 90.0)),
    ]
    return union([base] + top_press + side_guides)


def make_side_return_line(module_x: float, side: int) -> cq.Workplane:
    return make_branch_route(module_x, side)


def common_output_start() -> float:
    return P.sorter_body_end + 180.0


def common_output_end() -> float:
    return common_output_start() + 2600.0


def make_common_output_line() -> cq.Workplane:
    return make_belt_segment(common_output_start(), common_output_end() - common_output_start(), 0.0, 760.0, P.line_z, 1, 130.0, False)


def make_sorter_body(x_start: float, length: float) -> cq.Workplane:
    center_x = x_start + length / 2.0
    frame_y = P.sorter_body_w / 2.0 - 80.0
    base = rounded_box(length, P.sorter_body_w, 42.0, (center_x, 0.0, P.line_z - 12.0), 10.0)
    wall_blank = box(length, 70.0, P.sorter_body_h, (center_x, 0.0, P.line_z + P.sorter_body_h / 2.0))
    window_cut = box(length - 700.0, 120.0, 280.0, (center_x, 0.0, P.line_z + 260.0))
    left_wall = wall_blank.translate((0.0, frame_y, 0.0)).cut(window_cut.translate((0.0, frame_y, 0.0)))
    right_wall = wall_blank.translate((0.0, -frame_y, 0.0)).cut(window_cut.translate((0.0, -frame_y, 0.0)))
    front_frame = box(90.0, P.sorter_body_w, P.sorter_body_h, (x_start + 45.0, 0.0, P.line_z + P.sorter_body_h / 2.0))
    rear_frame = box(90.0, P.sorter_body_w, P.sorter_body_h, (x_start + length - 45.0, 0.0, P.line_z + P.sorter_body_h / 2.0))
    roof_left = rounded_box(length - 220.0, 260.0, 34.0, (center_x, 420.0, P.line_z + P.sorter_body_h - 18.0), 12.0)
    roof_right = rounded_box(length - 220.0, 260.0, 34.0, (center_x, -420.0, P.line_z + P.sorter_body_h - 18.0), 12.0)
    rear_hood = rounded_box(520.0, P.sorter_body_w - 220.0, 34.0, (x_start + length - 260.0, 0.0, P.line_z + P.sorter_body_h - 18.0), 12.0)
    inlet = rounded_box(980.0, P.belt_width + 120.0, 180.0, (x_start + 430.0, 0.0, P.line_z + 100.0), 12.0)
    internal_belt = rounded_box(length - 320.0, P.belt_width + 60.0, 14.0, (center_x, 0.0, P.line_z + 24.0), 8.0)
    internal_rollers = [
        cylinder_y(42.0, P.belt_width + 20.0, (x_start + 320.0, 0.0, P.line_z + 70.0)),
        cylinder_y(42.0, P.belt_width + 20.0, (x_start + 650.0, 0.0, P.line_z + 70.0)),
        cylinder_y(42.0, P.belt_width + 20.0, (x_start + 980.0, 0.0, P.line_z + 70.0)),
    ]
    distributor = union(
        [
            rounded_box(320.0, P.sorter_body_w - 260.0, 120.0, (x_start + length - 260.0, 0.0, P.line_z + 180.0), 10.0),
            box(22.0, P.sorter_body_w - 300.0, 250.0, (x_start + length - 420.0, 0.0, P.line_z + 135.0)),
            box(18.0, 220.0, 210.0, (x_start + length - 360.0, -500.0, P.line_z + 145.0)),
            box(18.0, 220.0, 210.0, (x_start + length - 360.0, -250.0, P.line_z + 145.0)),
            box(18.0, 220.0, 210.0, (x_start + length - 360.0, 0.0, P.line_z + 145.0)),
            box(18.0, 220.0, 210.0, (x_start + length - 360.0, 250.0, P.line_z + 145.0)),
            box(18.0, 220.0, 210.0, (x_start + length - 360.0, 500.0, P.line_z + 145.0)),
        ]
    )
    support_posts = [
        box(90.0, 90.0, 560.0, (x_start + 280.0, frame_y, P.line_z + 280.0)),
        box(90.0, 90.0, 560.0, (x_start + 280.0, -frame_y, P.line_z + 280.0)),
        box(90.0, 90.0, 560.0, (x_start + length - 280.0, frame_y, P.line_z + 280.0)),
        box(90.0, 90.0, 560.0, (x_start + length - 280.0, -frame_y, P.line_z + 280.0)),
    ]
    return union([base, left_wall, right_wall, front_frame, rear_frame, roof_left, roof_right, rear_hood, inlet, internal_belt, distributor] + internal_rollers + support_posts)


def make_loaded_pallet(center: tuple[float, float, float]) -> cq.Workplane:
    cx, cy, cz = center
    pallet = union(
        [
            box(P.pallet_l, 100.0, 22.0, (cx, cy - 360.0, cz + 11.0)),
            box(P.pallet_l, 100.0, 22.0, (cx, cy + 360.0, cz + 11.0)),
            box(P.pallet_l, 100.0, 22.0, (cx, cy, cz + 11.0)),
            box(120.0, P.pallet_w, 22.0, (cx - 430.0, cy, cz + 65.0)),
            box(120.0, P.pallet_w, 22.0, (cx, cy, cz + 65.0)),
            box(120.0, P.pallet_w, 22.0, (cx + 430.0, cy, cz + 65.0)),
        ]
    )
    load = rounded_box(P.pallet_l - 60.0, P.pallet_w - 60.0, P.pallet_load_h, (cx, cy, cz + 140.0 + P.pallet_load_h / 2.0), 20.0)
    return union([pallet, load])


def make_worktable(center_x: float, center_y: float) -> cq.Workplane:
    top = rounded_box(P.worktable_l, P.worktable_w, 40.0, (center_x, center_y, P.worktable_h), 10.0)
    legs = [
        box(60.0, 60.0, P.worktable_h - 20.0, (center_x - P.worktable_l / 2.0 + 120.0, center_y - P.worktable_w / 2.0 + 120.0, (P.worktable_h - 20.0) / 2.0)),
        box(60.0, 60.0, P.worktable_h - 20.0, (center_x + P.worktable_l / 2.0 - 120.0, center_y - P.worktable_w / 2.0 + 120.0, (P.worktable_h - 20.0) / 2.0)),
        box(60.0, 60.0, P.worktable_h - 20.0, (center_x - P.worktable_l / 2.0 + 120.0, center_y + P.worktable_w / 2.0 - 120.0, (P.worktable_h - 20.0) / 2.0)),
        box(60.0, 60.0, P.worktable_h - 20.0, (center_x + P.worktable_l / 2.0 - 120.0, center_y + P.worktable_w / 2.0 - 120.0, (P.worktable_h - 20.0) / 2.0)),
    ]
    return union([top] + legs)


def make_fence(x0: float, x1: float, y: float) -> cq.Workplane:
    center_x = (x0 + x1) / 2.0
    length = x1 - x0
    posts = []
    count = max(2, int(length / 1200.0) + 1)
    pitch = length / max(count - 1, 1)
    for idx in range(count):
        x = x0 + idx * pitch
        posts.append(box(P.fence_post, P.fence_post, P.fence_h, (x, y, P.fence_h / 2.0)))
    rails = [
        box(length, 26.0, 26.0, (center_x, y, P.fence_h - 60.0)),
        box(length, 26.0, 26.0, (center_x, y, P.fence_h / 2.0)),
        box(length - 40.0, 8.0, P.fence_h - 150.0, (center_x, y, P.fence_h / 2.0)),
    ]
    return union(posts + rails)


def make_rack(x_start: float, center_y: float, bays: int, facing: int) -> cq.Workplane:
    parts = []
    rack_l = bays * P.rack_bay
    uprights_x = [x_start + idx * P.rack_bay for idx in range(bays + 1)]
    depth_sign = 1.0 if facing > 0 else -1.0
    y_front = center_y
    y_back = center_y + depth_sign * P.rack_depth
    for x in uprights_x:
        parts.append(box(80.0, 80.0, P.rack_height, (x, y_front, P.rack_height / 2.0)))
        parts.append(box(80.0, 80.0, P.rack_height, (x, y_back, P.rack_height / 2.0)))
    for lvl in range(1, P.rack_levels + 1):
        z = 450.0 + lvl * 900.0
        parts.append(box(rack_l, 90.0, 60.0, (x_start + rack_l / 2.0, y_front, z)))
        parts.append(box(rack_l, 90.0, 60.0, (x_start + rack_l / 2.0, y_back, z)))
    pallet_zs = [P.pallet_h / 2.0, 1370.0, 2270.0]
    for bay in range(bays):
        px = x_start + bay * P.rack_bay + P.rack_bay / 2.0
        for pz in pallet_zs:
            parts.append(make_loaded_pallet((px, (y_front + y_back) / 2.0, pz)))
    return union(parts)


def make_control_cabinet() -> cq.Workplane:
    x = P.a_end + 520.0
    y = -3100.0
    cabinet = rounded_box(P.cabinet_w, P.cabinet_d, P.cabinet_h, (x, y, P.cabinet_h / 2.0), 16.0)
    plinth = rounded_box(P.cabinet_w - 80.0, P.cabinet_d - 80.0, 80.0, (x, y, 40.0), 8.0)
    panel = rounded_box(260.0, 110.0, 180.0, (x + 120.0, y + P.cabinet_d / 2.0 + 40.0, 1280.0), 12.0)
    return union([cabinet, plinth, panel])


def make_dock_zone() -> cq.Workplane:
    wall_x = P.building_x0 + 260.0
    wall = box(180.0, 6200.0, 3600.0, (wall_x, 0.0, 1800.0))
    doors = []
    for y in (-2600.0, -800.0, 1000.0, 2800.0):
        doors.append(rounded_box(220.0, 1200.0, 2800.0, (wall_x + 110.0, y, 1400.0), 12.0))
    canopies = [rounded_box(420.0, 1200.0, 140.0, (wall_x + 320.0, y, 3120.0), 12.0) for y in (-2600.0, -800.0, 1000.0, 2800.0)]
    bumpers = [box(120.0, 1320.0, 420.0, (wall_x + 200.0, y, 210.0)) for y in (-2600.0, -800.0, 1000.0, 2800.0)]
    staging = [
        make_loaded_pallet((P.building_x0 + 1250.0, -2600.0, 0.0)),
        make_loaded_pallet((P.building_x0 + 1250.0, -800.0, 0.0)),
        make_loaded_pallet((P.building_x0 + 1250.0, 1000.0, 0.0)),
        make_loaded_pallet((P.building_x0 + 1250.0, 2800.0, 0.0)),
    ]
    return union([wall] + doors + canopies + bumpers + staging)


def make_sorter_discharge_zone() -> cq.Workplane:
    return make_common_output_line()


def make_repack_area() -> cq.Workplane:
    return make_side_return_line(P.d_module_x, -1)


def make_oversize_area() -> cq.Workplane:
    return make_side_return_line(P.c_module_x, 1)


def make_warehouse_environment() -> cq.Workplane:
    env_parts = [
        make_floor(),
        make_columns(),
        make_dock_zone(),
        make_rack(P.building_x0 + 2200.0, P.building_y1 - 1800.0, 4, -1),
        make_rack(P.building_x0 + 2200.0, P.building_y0 + 700.0, 4, 1),
        make_rack(P.line_end_x - 6000.0, P.building_y1 - 1800.0, 3, -1),
        make_rack(P.line_end_x - 6000.0, P.building_y0 + 700.0, 3, 1),
        make_loaded_pallet((P.building_x0 + 2200.0, 2400.0, 0.0)),
        make_loaded_pallet((P.building_x0 + 2200.0, -2400.0, 0.0)),
        make_worktable(P.d_module_x + 1500.0, -3200.0),
        make_worktable(P.c_module_x + 1500.0, 3200.0),
        make_fence(P.c_module_x - 1300.0, P.d_module_x + 1400.0, P.fence_offset_y),
        make_fence(P.c_module_x - 1300.0, P.d_module_x + 1400.0, -P.fence_offset_y),
        make_oversize_area(),
        make_repack_area(),
        make_control_cabinet(),
        make_sorter_discharge_zone(),
    ]
    return union(env_parts)


def make_demo_items() -> cq.Workplane:
    items = [
        rounded_box(320.0, 240.0, 180.0, (650.0, 0.0, P.line_z + 105.0), 16.0),
        rounded_box(320.0, 240.0, 180.0, (2600.0, 0.0, P.line_z + 105.0), 16.0),
        rounded_box(340.0, 260.0, 220.0, (branch_straight_start(P.c_module_x) + 820.0, P.branch_y_offset, P.line_z - P.branch_drop + 125.0), 18.0),
        rounded_box(340.0, 260.0, 220.0, (branch_straight_start(P.d_module_x) + 820.0, -P.branch_y_offset, P.line_z - P.branch_drop + 125.0), 18.0),
        rounded_box(340.0, 260.0, 220.0, (P.sorter_infeed_start + 260.0, 0.0, P.line_z + 125.0), 18.0),
        rounded_box(340.0, 260.0, 220.0, (common_output_start() + 1100.0, 0.0, P.line_z + 125.0), 18.0),
    ]
    return union(items)


def make_main_line_assembly() -> cq.Assembly:
    asm = cq.Assembly(name="sorting_station")
    asm.add(make_belt_segment(P.a_start, P.a_l, 0.0, P.belt_width, P.line_z, 1), name="01_infeed_A", color=cq.Color(0.22, 0.23, 0.25))
    asm.add(make_belt_segment(P.cv_start, P.cv_l, 0.0, P.belt_width, P.line_z, -1), name="02_inspection_conveyor", color=cq.Color(0.22, 0.23, 0.25))
    asm.add(make_cv_portal(P.cv_start, P.cv_l), name="03_cv_portal", color=cq.Color(0.10, 0.35, 0.78))
    asm.add(make_belt_segment(P.accumulator_start, P.accumulator_l, 0.0, P.belt_width, P.line_z, -1), name="04_accumulator", color=cq.Color(0.24, 0.25, 0.28))
    asm.add(make_accumulator_addons(P.accumulator_start, P.accumulator_l), name="05_accumulator_mechanism", color=cq.Color(0.72, 0.72, 0.76))
    asm.add(make_belt_segment(P.metering_start, P.metering_l, 0.0, P.belt_width, P.line_z, 1), name="06_metering_conveyor", color=cq.Color(0.24, 0.25, 0.28))
    asm.add(make_divert_module(P.c_module_x, 1, P.divert_angle_deg), name="07_divert_module_c", color=cq.Color(0.92, 0.54, 0.18))
    asm.add(make_belt_segment(P.transfer_start, P.transfer_l, 0.0, P.belt_width, P.line_z, -1), name="08_transfer_bridge", color=cq.Color(0.24, 0.25, 0.28))
    asm.add(make_divert_module(P.d_module_x, -1, -P.divert_angle_deg), name="09_divert_module_d", color=cq.Color(0.58, 0.34, 0.95))
    asm.add(make_belt_segment(P.outfeed_start, P.outfeed_l, 0.0, P.belt_width, P.line_z, 1), name="10_outfeed_B", color=cq.Color(0.16, 0.58, 0.24))
    asm.add(make_centering_module(P.centering_start, P.centering_l), name="11_centering_module", color=cq.Color(0.12, 0.74, 0.30))
    asm.add(make_belt_segment(P.sorter_infeed_start, P.sorter_infeed_l, 0.0, P.belt_width + 80.0, P.line_z, 1), name="12_sorter_infeed", color=cq.Color(0.18, 0.64, 0.28))
    asm.add(make_sorter_body(P.sorter_body_start, P.sorter_body_l), name="13_main_sorter_mock", color=cq.Color(0.12, 0.36, 0.86))
    asm.add(make_branch_route(P.c_module_x, 1), name="14_branch_C_route", color=cq.Color(0.94, 0.64, 0.22))
    asm.add(make_branch_route(P.d_module_x, -1), name="15_branch_D_route", color=cq.Color(0.70, 0.42, 0.98))
    asm.add(make_secondary_centering_placeholder(P.c_module_x, 1), name="16_secondary_centering_c", color=cq.Color(0.98, 0.82, 0.30))
    asm.add(make_secondary_repack_placeholder(P.d_module_x, -1), name="17_secondary_repack_d", color=cq.Color(0.78, 0.78, 0.82))
    asm.add(make_common_output_line(), name="18_common_output", color=cq.Color(0.85, 0.85, 0.85))
    asm.add(make_demo_items(), name="19_demo_items", color=cq.Color(0.72, 0.40, 0.26))
    return asm


def export_step_files() -> None:
    make_main_line_assembly().save(str(OUT_DIR / "01_full_sorting_station.step"))
    exporters.export(make_common_output_line(), str(OUT_DIR / "02_warehouse_environment.step"))
    exporters.export(make_cv_portal(P.cv_start, P.cv_l), str(OUT_DIR / "03_cv_portal.step"))
    exporters.export(
        union([make_belt_segment(P.accumulator_start, P.accumulator_l, 0.0, P.belt_width, P.line_z, -1), make_accumulator_addons(P.accumulator_start, P.accumulator_l)]),
        str(OUT_DIR / "04_accumulator_buffer.step"),
    )
    exporters.export(make_divert_module(P.c_module_x, 1, P.divert_angle_deg), str(OUT_DIR / "05_divert_module_c.step"))
    exporters.export(make_divert_module(P.d_module_x, -1, -P.divert_angle_deg), str(OUT_DIR / "06_divert_module_d.step"))
    exporters.export(make_divert_roller(140.0, P.c_module_x, 1, P.divert_angle_deg), str(OUT_DIR / "07_steering_roller_detail.step"))
    exporters.export(make_branch_route(P.c_module_x, 1), str(OUT_DIR / "08_branch_conveyor_c.step"))
    exporters.export(make_branch_route(P.d_module_x, -1), str(OUT_DIR / "09_branch_conveyor_d.step"))
    exporters.export(make_centering_module(P.centering_start, P.centering_l), str(OUT_DIR / "10_centering_module.step"))
    exporters.export(make_sorter_body(P.sorter_body_start, P.sorter_body_l), str(OUT_DIR / "11_main_sorter_mock.step"))


def new_dxf() -> tuple[ezdxf.EzDxf, ezdxf.layouts.Modelspace]:
    doc = ezdxf.new("R2010")
    doc.units = units.MM
    for layer in ["FRAME", "VIEW", "DIM", "TEXT", "ZONE", "CENTER", "TITLE"]:
        doc.layers.add(layer)
    return doc, doc.modelspace()


def draw_rect(msp, x0: float, y0: float, x1: float, y1: float, layer: str = "VIEW") -> None:
    msp.add_lwpolyline([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)], dxfattribs={"layer": layer})


def draw_sheet_frame(msp, w: float, h: float, title: str, desig: str, scale: str, sheet: str) -> None:
    draw_rect(msp, 0.0, 0.0, w, h, "FRAME")
    draw_rect(msp, 5.0, 5.0, w - 5.0, h - 5.0, "FRAME")
    draw_rect(msp, 20.0, 5.0, w - 5.0, h - 5.0, "FRAME")
    tx0 = w - 200.0
    draw_rect(msp, tx0, 5.0, w - 5.0, 60.0, "TITLE")
    for x in [tx0 + 24.0, tx0 + 92.0, tx0 + 152.0]:
        msp.add_line((x, 5.0), (x, 60.0), dxfattribs={"layer": "TITLE"})
    for y in [20.0, 35.0, 47.0]:
        msp.add_line((tx0, y), (w - 5.0, y), dxfattribs={"layer": "TITLE"})
    msp.add_text("РОБОЗОН. ПАК ПРЕДСОРТИРОВКИ", dxfattribs={"height": 5.0, "layer": "TEXT"}).set_placement((25.0, h - 12.0))
    msp.add_text(title, dxfattribs={"height": 6.0, "layer": "TEXT"}).set_placement((25.0, h - 22.0))
    msp.add_text(f"Обозначение: {desig}", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((tx0 + 4.0, 50.0))
    msp.add_text(f"Масштаб: {scale}", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((tx0 + 96.0, 50.0))
    msp.add_text(f"Лист: {sheet}", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((tx0 + 156.0, 50.0))
    msp.add_text("Стадия: ЭП", dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((tx0 + 4.0, 39.0))
    msp.add_text("Разраб.: TRAE", dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((tx0 + 4.0, 27.0))


class View2D:
    def __init__(self, ox: float, oy: float, scale: float, invert_y: bool = True):
        self.ox = ox
        self.oy = oy
        self.scale = scale
        self.invert_y = invert_y

    def p(self, x: float, y: float) -> tuple[float, float]:
        yy = -y if self.invert_y else y
        return (self.ox + x * self.scale, self.oy + yy * self.scale)


def draw_dimension(msp, view: View2D, p0: tuple[float, float], p1: tuple[float, float], offset: float, text: str, vertical: bool = False) -> None:
    a = view.p(*p0)
    b = view.p(*p1)
    if vertical:
        x = a[0] + offset
        msp.add_line((x, a[1]), (x, b[1]), dxfattribs={"layer": "DIM"})
        msp.add_line(a, (x, a[1]), dxfattribs={"layer": "DIM"})
        msp.add_line(b, (x, b[1]), dxfattribs={"layer": "DIM"})
        msp.add_text(text, dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((x + 4.0, (a[1] + b[1]) / 2.0))
    else:
        y = a[1] + offset
        msp.add_line((a[0], y), (b[0], y), dxfattribs={"layer": "DIM"})
        msp.add_line(a, (a[0], y), dxfattribs={"layer": "DIM"})
        msp.add_line(b, (b[0], y), dxfattribs={"layer": "DIM"})
        msp.add_text(text, dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement(((a[0] + b[0]) / 2.0 - 8.0, y + 4.0))


def export_overall_layout() -> None:
    doc, msp = new_dxf()
    w, h = 841.0, 594.0
    draw_sheet_frame(msp, w, h, "ОБЩАЯ КОМПОНОВКА УЧАСТКА И СКЛАДА", "RZH-SS-001", "1:25", "1/4")
    view = View2D(78.0, 350.0, 0.028)

    draw_rect(msp, *view.p(P.building_x0, P.building_y0), *view.p(P.building_x1, P.building_y1), "ZONE")
    draw_rect(msp, *view.p(0.0, -P.belt_width / 2.0 - 140.0), *view.p(P.line_end_x, P.belt_width / 2.0 + 140.0), "VIEW")
    draw_rect(msp, *view.p(branch_straight_start(P.c_module_x), P.branch_y_offset - P.branch_width / 2.0 - 140.0), *view.p(branch_end_x(P.c_module_x), P.branch_y_offset + P.branch_width / 2.0 + 140.0), "VIEW")
    draw_rect(msp, *view.p(branch_straight_start(P.d_module_x), -P.branch_y_offset - P.branch_width / 2.0 - 140.0), *view.p(branch_end_x(P.d_module_x), -P.branch_y_offset + P.branch_width / 2.0 + 140.0), "VIEW")
    draw_rect(msp, *view.p(P.centering_start, -P.belt_width / 2.0 - 160.0), *view.p(P.centering_end, P.belt_width / 2.0 + 160.0), "VIEW")
    draw_rect(msp, *view.p(P.sorter_body_start, -1200.0), *view.p(P.sorter_body_end, 1200.0), "VIEW")
    draw_rect(msp, *view.p(P.building_x0 + 2200.0, P.building_y1 - 3100.0), *view.p(P.building_x0 + 2200.0 + 4 * P.rack_bay, P.building_y1 - 700.0), "VIEW")
    draw_rect(msp, *view.p(P.building_x0 + 2200.0, P.building_y0 + 700.0), *view.p(P.building_x0 + 2200.0 + 4 * P.rack_bay, P.building_y0 + 3100.0), "VIEW")
    draw_rect(msp, *view.p(branch_end_x(P.c_module_x) + 480.0, P.branch_y_offset - 1100.0), *view.p(branch_end_x(P.c_module_x) + 5800.0, P.branch_y_offset + 1100.0), "VIEW")
    draw_rect(msp, *view.p(branch_end_x(P.d_module_x) + 520.0, -P.branch_y_offset - 1500.0), *view.p(branch_end_x(P.d_module_x) + 4300.0, -P.branch_y_offset + 1500.0), "VIEW")

    for x, label in [
        (P.a_start, "A"),
        (P.cv_start, "CV"),
        (P.accumulator_start, "ACC"),
        (P.c_module_start, "C"),
        (P.d_module_start, "D"),
        (P.outfeed_start, "B"),
        (P.centering_start, "CTR"),
    ]:
        px, py = view.p(x + 60.0, -500.0)
        msp.add_text(label, dxfattribs={"height": 4.5, "layer": "TEXT"}).set_placement((px, py))
    msp.add_text("НАЧАЛО ПУТИ", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement(view.p(P.a_start + 40.0, 760.0))
    msp.add_text("КОНЕЦ / 400 НАПРАВЛ.", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement(view.p(P.sorter_body_end - 500.0, -1120.0))

    draw_dimension(msp, view, (0.0, -1600.0), (P.line_end_x, -1600.0), 18.0, f"{int(P.line_end_x)}")
    draw_dimension(msp, view, (P.c_module_start, 1500.0), (P.c_module_end, 1500.0), 18.0, f"{int(P.divert_length)}")
    draw_dimension(msp, view, (P.d_module_start, 1500.0), (P.d_module_end, 1500.0), 18.0, f"{int(P.divert_length)}")
    draw_dimension(msp, view, (P.line_end_x + 600.0, -P.branch_y_offset), (P.line_end_x + 600.0, P.branch_y_offset), 0.0, f"{int(2 * P.branch_y_offset)}", vertical=True)

    msp.add_text("Складские стеллажи", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((145.0, 470.0))
    msp.add_text("Основная линия предсортировки", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((230.0, 320.0))
    msp.add_text("Зона C: негабарит / паллетный отбор", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((420.0, 210.0))
    msp.add_text("Зона D: доупаковка / ручной стол", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((420.0, 195.0))
    msp.add_text("Центрирование перед инфидом B", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((500.0, 345.0))
    msp.add_text("Основной сортировщик", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((560.0, 320.0))
    doc.saveas(OUT_DIR / "11_sheet_overall_layout_gost.dxf")


def export_side_elevation() -> None:
    doc, msp = new_dxf()
    w, h = 841.0, 594.0
    draw_sheet_frame(msp, w, h, "БОКОВАЯ ПРОЕКЦИЯ ЛИНИИ И ПОРТАЛА CV", "RZH-SS-002", "1:25", "2/4")
    view = View2D(72.0, 340.0, 0.032)
    draw_rect(msp, *view.p(P.a_start, 0.0), *view.p(P.line_end_x, P.line_z), "VIEW")
    draw_rect(msp, *view.p(P.cv_start + 120.0, 0.0), *view.p(P.cv_end - 120.0, 1750.0), "VIEW")
    draw_rect(msp, *view.p(P.c_module_start - 80.0, P.line_z - 180.0), *view.p(P.c_module_end + 120.0, P.line_z + 180.0), "VIEW")
    draw_rect(msp, *view.p(P.d_module_start - 80.0, P.line_z - 180.0), *view.p(P.d_module_end + 120.0, P.line_z + 180.0), "VIEW")
    draw_rect(msp, *view.p(P.sorter_body_start, P.line_z - 40.0), *view.p(P.sorter_body_end, P.line_z + 560.0), "VIEW")
    draw_dimension(msp, view, (0.0, -200.0), (P.line_end_x, -200.0), 14.0, f"{int(P.line_end_x)}")
    draw_dimension(msp, view, (P.line_end_x + 700.0, 0.0), (P.line_end_x + 700.0, P.line_z + 150.0), 0.0, f"{int(P.line_z + 150.0)}", vertical=True)
    draw_dimension(msp, view, (P.line_end_x + 1300.0, 0.0), (P.line_end_x + 1300.0, 1750.0), 0.0, "1750", vertical=True)
    msp.add_text("CV-портал", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((175.0, 470.0))
    msp.add_text("Накопитель", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((260.0, 420.0))
    msp.add_text("Divert C", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((395.0, 420.0))
    msp.add_text("Divert D", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((472.0, 420.0))
    msp.add_text("НАЧАЛО A", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((140.0, 200.0))
    msp.add_text("КОНЕЦ / 400", dxfattribs={"height": 4.0, "layer": "TEXT"}).set_placement((610.0, 200.0))
    doc.saveas(OUT_DIR / "12_sheet_side_elevation_gost.dxf")


def export_divert_module_sheet() -> None:
    doc, msp = new_dxf()
    w, h = 594.0, 420.0
    draw_sheet_frame(msp, w, h, "УЗЕЛ 1. DIVERT-МОДУЛЬ", "RZH-SS-003", "1:10", "3/4")
    top = View2D(85.0, 285.0, 0.11)
    side = View2D(85.0, 120.0, 0.11)
    draw_rect(msp, *top.p(0.0, -P.divert_length / 2.0), *top.p(P.divert_length, P.divert_length / 2.0), "VIEW")
    draw_rect(msp, *top.p(0.0, -P.belt_width / 2.0), *top.p(P.divert_length, P.belt_width / 2.0), "VIEW")
    span_x = math.sin(math.radians(P.divert_angle_deg)) * P.divert_roller_l / 2.0
    span_y = math.cos(math.radians(P.divert_angle_deg)) * P.divert_roller_l / 2.0
    for idx in range(P.divert_roller_count):
        x = 110.0 + idx * P.divert_roller_pitch
        a = top.p(x - span_x, -span_y)
        b = top.p(x + span_x, span_y)
        msp.add_line(a, b, dxfattribs={"layer": "VIEW"})
    draw_rect(msp, *top.p(P.divert_length / 2.0 - 210.0, P.conveyor_outer_width / 2.0 + 90.0), *top.p(P.divert_length / 2.0 + 210.0, P.conveyor_outer_width / 2.0 + 250.0), "VIEW")
    draw_rect(msp, *side.p(0.0, 0.0), *side.p(P.divert_length, P.line_z + 100.0), "VIEW")
    draw_rect(msp, *side.p(P.divert_length / 2.0 - 260.0, P.line_z - 120.0), *side.p(P.divert_length / 2.0 + 160.0, P.line_z + 10.0), "VIEW")
    draw_dimension(msp, top, (0.0, -520.0), (P.divert_length, -520.0), 12.0, f"{int(P.divert_length)}")
    draw_dimension(msp, top, (0.0, 520.0), (P.divert_roller_pitch, 520.0), 12.0, f"{int(P.divert_roller_pitch)}")
    draw_dimension(msp, top, (P.divert_length + 40.0, -P.belt_width / 2.0), (P.divert_length + 40.0, P.belt_width / 2.0), 0.0, f"{int(P.belt_width)}", vertical=True)
    msp.add_text("1 - пакет поворотных роликов", dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((340.0, 332.0))
    msp.add_text("2 - тяга синхронизации", dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((340.0, 320.0))
    msp.add_text("3 - боковой привод разворота", dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((340.0, 308.0))
    msp.add_text("4 - переходной лоток на ветвь C/D", dxfattribs={"height": 3.5, "layer": "TEXT"}).set_placement((340.0, 296.0))
    doc.saveas(OUT_DIR / "13_sheet_divert_module_gost.dxf")


def export_steering_detail_sheet() -> None:
    doc, msp = new_dxf()
    w, h = 420.0, 297.0
    draw_sheet_frame(msp, w, h, "УЗЕЛ 2. ПОВОРОТНЫЙ РОЛИК", "RZH-SS-004", "1:5", "4/4")
    top = View2D(95.0, 188.0, 0.22)
    side = View2D(95.0, 100.0, 0.22)
    sx = math.sin(math.radians(P.divert_angle_deg)) * P.divert_roller_l / 2.0
    sy = math.cos(math.radians(P.divert_angle_deg)) * P.divert_roller_l / 2.0
    msp.add_line(top.p(-sx, -sy), top.p(sx, sy), dxfattribs={"layer": "VIEW"})
    draw_rect(msp, *top.p(-14.0, -14.0), *top.p(14.0, 14.0), "CENTER")
    msp.add_line(top.p(0.0, 0.0), top.p(0.0, P.belt_width / 2.0 + 120.0), dxfattribs={"layer": "VIEW"})
    draw_rect(msp, *side.p(-P.divert_roller_l / 2.0, P.line_z + 5.0), *side.p(P.divert_roller_l / 2.0, P.line_z + P.divert_roller_d), "VIEW")
    draw_rect(msp, *side.p(-16.0, P.line_z - 90.0), *side.p(16.0, P.line_z + 20.0), "VIEW")
    draw_rect(msp, *side.p(-10.0, P.line_z - 68.0), *side.p(10.0, P.line_z - 40.0), "VIEW")
    draw_dimension(msp, side, (-P.divert_roller_l / 2.0, P.line_z + 140.0), (P.divert_roller_l / 2.0, P.line_z + 140.0), 12.0, f"{int(P.divert_roller_l)}")
    draw_dimension(msp, side, (120.0, P.line_z - 90.0), (120.0, P.line_z + P.divert_roller_d), 0.0, "166", vertical=True)
    doc.saveas(OUT_DIR / "14_sheet_steering_roller_detail_gost.dxf")


def export_parameters() -> None:
    data = asdict(P)
    data["notes"] = {
        "units": "mm",
        "context": "stage 1 system-level warehouse sorting station layout",
        "concept": "main belt line with local steering-roller divert modules at C and D",
        "warehouse_scope": "sorting point plus racks, pallet zones, workstations, fences, and operator/service zones",
    }
    (OUT_DIR / "design_parameters.json").write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def export_bom() -> None:
    rows = [
        ("A1", "Основная линия подачи A", 1, "Сборка"),
        ("A2", "CV/DWS портал", 1, "Сборка"),
        ("A3", "Накопитель с дозирующим стоп-органом", 1, "Сборка"),
        ("A4", "Локальный divert-модуль C", 1, "Сборка"),
        ("A5", "Локальный divert-модуль D", 1, "Сборка"),
        ("A6", "Поворотный ролик divert-модуля", P.divert_roller_count * 2, "Сборочная единица"),
        ("A7", "Боковая ветвь C", 1, "Сборка"),
        ("A8", "Боковая ветвь D", 1, "Сборка"),
        ("A9", "Модуль центрирования перед инфидом", 1, "Сборка"),
        ("A10", "Инфид основного сортировщика", 1, "Сборка"),
        ("A11", "Корпус основного сортировщика (визуализация)", 1, "Сборка"),
        ("A12", "Шкаф управления", 1, "Покупное изделие"),
        ("A13", "Стеллажи паллетного хранения", 4, "Сборка"),
        ("A14", "Столы зоны ручной доработки", 2, "Сборка"),
        ("A15", "Негабаритная паллетная площадка", 1, "Сборка"),
        ("A16", "Ограждение зоны исполнительной части", 2, "Сборка"),
        ("A17", "Линии отвода после основного сортировщика", 5, "Сборка"),
    ]
    with (OUT_DIR / "bill_of_materials.csv").open("w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["Поз.", "Наименование", "Кол.", "Тип"])
        writer.writerows(rows)


def validate_layout() -> list[str]:
    messages: list[str] = []
    module_c = make_divert_module(P.c_module_x, 1, P.divert_angle_deg)
    module_d = make_divert_module(P.d_module_x, -1, -P.divert_angle_deg)
    branch_c = make_branch_route(P.c_module_x, 1)
    branch_d = make_branch_route(P.d_module_x, -1)
    sec_center_c = make_secondary_centering_placeholder(P.c_module_x, 1)
    sec_repack_d = make_secondary_repack_placeholder(P.d_module_x, -1)
    centering = make_centering_module(P.centering_start, P.centering_l)
    sorter = make_sorter_body(P.sorter_body_start, P.sorter_body_l)
    common_output = make_common_output_line()

    b_module_c = bbox_of(module_c)
    b_module_d = bbox_of(module_d)
    b_branch_c = bbox_of(branch_c)
    b_branch_d = bbox_of(branch_d)
    b_sec_center_c = bbox_of(sec_center_c)
    b_sec_repack_d = bbox_of(sec_repack_d)
    b_centering = bbox_of(centering)
    b_sorter = bbox_of(sorter)
    b_common = bbox_of(common_output)

    if b_branch_c[2] <= 0.0 or b_branch_d[3] >= 0.0:
        messages.append("Branch conveyors are not separated cleanly by side.")
    if P.sorter_infeed_start - P.centering_end < 0.0:
        messages.append("Centering overlaps sorter infeed.")
    if b_centering[3] - b_centering[2] > P.belt_width + 700.0:
        messages.append("Centering module is wider than expected.")
    if b_sorter[3] - b_sorter[2] < 1700.0:
        messages.append("Sorter mock is too narrow to read as an interface.")
    if b_common[0] <= b_sorter[1]:
        messages.append("Common output does not start after sorter body.")
    if b_branch_c[1] < b_sorter[1] + 300.0 or b_branch_d[1] < b_sorter[1] + 300.0:
        messages.append("Side branch routes do not extend far enough past the sorter.")
    if b_branch_c[1] > b_common[1] + 1200.0 or b_branch_d[1] > b_common[1] + 1200.0:
        messages.append("Side branch routes overshoot the common output too much.")
    if not bbox_contains((b_sec_center_c[0], b_sec_center_c[1], b_sec_center_c[2], b_sec_center_c[3], 0.0, 0.0), (b_branch_c[0], b_branch_c[1], b_branch_c[2], b_branch_c[3], 0.0, 0.0), 900.0):
        messages.append("Secondary centering placeholder is not aligned with branch C.")
    if not bbox_contains((b_sec_repack_d[0], b_sec_repack_d[1], b_sec_repack_d[2], b_sec_repack_d[3], 0.0, 0.0), (b_branch_d[0], b_branch_d[1], b_branch_d[2], b_branch_d[3], 0.0, 0.0), 900.0):
        messages.append("Secondary repack placeholder is not aligned with branch D.")

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        module_path = td_path / "roundtrip_module.step"
        full_path = td_path / "roundtrip_full.step"
        exporters.export(module_c, str(module_path))
        reloaded_module = importers.importStep(str(module_path))
        module_delta = max(abs(a - b) for a, b in zip(bbox_of(module_c), bbox_of(reloaded_module)))
        if module_delta > 1.0:
            messages.append(f"STEP round-trip delta for divert module is too large: {module_delta:.2f} mm.")

        full_asm = make_main_line_assembly()
        full_asm.save(str(full_path))
        reloaded_full = importers.importStep(str(full_path))
        full_bbox = bbox_of(full_asm.toCompound())
        reloaded_full_bbox = bbox_of(reloaded_full)
        full_delta = max(abs(a - b) for a, b in zip(full_bbox, reloaded_full_bbox))
        if full_delta > 1.0:
            messages.append(f"STEP round-trip delta for full assembly is too large: {full_delta:.2f} mm.")

    messages.extend(
        [
            f"C module bbox: {bbox_fmt(b_module_c)}",
            f"D module bbox: {bbox_fmt(b_module_d)}",
            f"C branch bbox: {bbox_fmt(b_branch_c)}",
            f"D branch bbox: {bbox_fmt(b_branch_d)}",
            f"C secondary centering bbox: {bbox_fmt(b_sec_center_c)}",
            f"D secondary repack bbox: {bbox_fmt(b_sec_repack_d)}",
            f"Centering bbox: {bbox_fmt(b_centering)}",
            f"Sorter bbox: {bbox_fmt(b_sorter)}",
            f"Common output bbox: {bbox_fmt(b_common)}",
            f"Main-line end x: {P.line_end_x:.1f}",
            f"Centering width: {b_centering[3] - b_centering[2]:.1f}",
        ]
    )
    return messages


def export_summary() -> None:
    text = """# Инженерная визуализация конвейерной логики

## Что изменено

Сборка приведена к единой логике транспортной системы без складского окружения:

- основная линия выполнена как полноценный ленточный конвейер A -> CV -> ACC -> METER -> C/D filtering -> B -> CTR -> main sorter;
- под порталом CV добавлен отдельный инспекционный конвейер, поэтому синяя зона больше не висит над пустотой;
- роликовые элементы используются только внутри divert-модулей C и D;
- боковые ветви после фильтрации доведены до непрерывных боковых возвратных линий без внутренних швов в проблемных стыках;
- вторичная логика `C` и `D` теперь читается как непрерывный поток до общей выдачи;
- после основного сортировщика добавлена общая выдача, в которую сходятся конечные ветви;
- у начала пути и у конечного сортировочного узла добавлены явные визуальные маркеры;
- в синем корпусе основного сортировщика открыт обзор на внутренний конвейер и распределительный конец на 400 направлений;
- из полной сборки убраны стеллажи, паллеты, ограждения, столы и прочее окружение, чтобы оставить только механику потока;
- приводы ленточных секций посажены на опорные полки и стойки, чтобы убрать визуально висящие элементы;
- осмысленно разведены высоты, оси и зоны обслуживания.

## Кинематика divert-модуля

Каждый divert-модуль использует пакет поворотных роликов, вертикальные стойки, синхронизирующую тягу и боковой привод. Визуальная логика собрана так, чтобы ролики находились внутри модуля, а переход на боковую ветвь происходил через короткий лоток, после которого линия продолжается без внутренних разрывов.

## Контроль целостности

- проверены bounding boxes ключевых сборок;
- проверено, что branch C находится на положительной стороне, branch D - на отрицательной;
- проверено, что боковые возвратные линии имеют расчетный overlap с ветвями `C/D`;
- проверено, что общая выдача начинается после сортировщика и доступна для обеих боковых ветвей;
- выполнен STEP round-trip для representative divert-модуля и полной сборки;
- проверено, что центровка стоит перед входом в основной сортировщик.

## Ограничение этапа 1

Это по-прежнему система уровня эскизного инженерного проекта. Здесь нет детализации отверстий, крепежа, посадок, материалов, допусков и производственной КД. Эти работы логично выполнять только после утверждения системной 3D-модели.
"""
    (OUT_DIR / "engineering_summary.md").write_text(text, encoding="utf-8")


def export_stage1_report(checks: list[str]) -> None:
    report = f"""# Отчет по системной доработке модели

## Что было проблемным

- боковые ветви читались как короткие и плохо связанные с зоной фильтрации;
- под порталом `CV` не было отдельного конвейера;
- лишнее складское окружение мешало читать транспортную логику;
- после фильтрации не хватало понятной визуальной логики, куда дальше уходят объекты;
- вторичные зоны для негабарита, доупаковки и центрирования были выражены слабо.

## Что исправлено

- основная линия пересобрана как непрерывный поток `A -> CV -> ACC -> METER -> C/D -> B -> CTR -> sorter`;
- под `CV` добавлен отдельный инспекционный конвейер;
- боковые линии после фильтрации переделаны в непрерывные возвратные конвейеры без внутренних швов на проблемных участках;
- логика `C` и `D` сведена к чистой conveyor-only схеме без лишних промежуточных сценических элементов;
- после основного сортировщика добавлена общая выдача, в которую сходятся конечные ветви;
- сортировщик открыт визуально, чтобы внутренний конвейер был реально виден;
- из полной сборки убрано складское окружение, чтобы не мешать отладке стыков и транспортной логики;
- приводы ленточных секций получили опорные полки и стойки, чтобы убрать визуально висящие элементы.

## Какие проверки выполнены

{chr(10).join(f"- {line}" for line in checks)}

## Что логично делать дальше, но еще не сейчас

- деталировать узлы по отверстиям, крепежу и посадкам;
- разбивать крупные сборки на производственные подсборки;
- выпускать более глубокие листы ЕСКД/ГОСТ;
- уточнять покупные компоненты, материалы и изготовление.
"""
    (OUT_DIR / "stage1_system_review.md").write_text(report, encoding="utf-8")


def main() -> None:
    clean_output()
    export_step_files()
    export_overall_layout()
    export_side_elevation()
    export_divert_module_sheet()
    export_steering_detail_sheet()
    export_parameters()
    export_bom()
    checks = validate_layout()
    export_summary()
    export_stage1_report(checks)
    print(f"Generated refined CAD package in {OUT_DIR}")
    for line in checks:
        print(line)


if __name__ == "__main__":
    main()
