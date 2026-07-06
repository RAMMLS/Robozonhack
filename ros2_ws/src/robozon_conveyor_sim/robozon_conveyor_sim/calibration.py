from __future__ import annotations

from argparse import ArgumentParser
from dataclasses import dataclass
from pathlib import Path
import csv
import math
import sys
from typing import Iterable

import yaml


@dataclass(frozen=True)
class TrajectorySample:
    time_s: float
    item_id: str
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    route: str


@dataclass(frozen=True)
class Acceptance:
    max_xy_error_m: float
    max_z_error_m: float
    max_yaw_error_rad: float
    max_route_time_error_s: float
    min_samples_per_item: int


@dataclass(frozen=True)
class CalibrationReport:
    passed: bool
    compared_items: tuple[str, ...]
    max_xy_error_m: float
    rms_xy_error_m: float
    max_z_error_m: float
    max_yaw_error_rad: float
    max_route_time_error_s: float
    route_mismatches: tuple[str, ...]
    missing_samples: tuple[str, ...]


def default_config_path() -> Path:
    return Path(__file__).resolve().parents[1] / "config" / "physical_calibration.yaml"


def load_calibration_config(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as file:
        data = yaml.safe_load(file)
    if not isinstance(data, dict) or "calibration" not in data:
        raise ValueError(f"Invalid calibration config: {path}")
    return data


def acceptance_from_config(config: dict) -> Acceptance:
    acceptance = config["calibration"]["acceptance"]
    return Acceptance(
        max_xy_error_m=float(acceptance["max_xy_error_m"]),
        max_z_error_m=float(acceptance["max_z_error_m"]),
        max_yaw_error_rad=float(acceptance["max_yaw_error_rad"]),
        max_route_time_error_s=float(acceptance["max_route_time_error_s"]),
        min_samples_per_item=int(acceptance["min_samples_per_item"]),
    )


def load_trajectory_csv(path: Path) -> list[TrajectorySample]:
    with path.open("r", encoding="utf-8", newline="") as file:
        rows = (line for line in file if line.strip() and not line.lstrip().startswith("#"))
        reader = csv.DictReader(rows)
        required = {"time_s", "item_id", "x_m", "y_m", "z_m", "yaw_rad", "route"}
        if reader.fieldnames is None or set(reader.fieldnames) < required:
            raise ValueError(f"{path} must contain columns: {', '.join(sorted(required))}")
        samples = [
            TrajectorySample(
                time_s=float(row["time_s"]),
                item_id=row["item_id"],
                x_m=float(row["x_m"]),
                y_m=float(row["y_m"]),
                z_m=float(row["z_m"]),
                yaw_rad=float(row["yaw_rad"]),
                route=row["route"],
            )
            for row in reader
        ]
    if not samples:
        raise ValueError(f"No trajectory samples in {path}")
    return sorted(samples, key=lambda sample: (sample.item_id, sample.time_s))


def compare_trajectories(
    real_samples: Iterable[TrajectorySample],
    simulated_samples: Iterable[TrajectorySample],
    acceptance: Acceptance,
) -> CalibrationReport:
    real_by_item = _group_by_item(real_samples)
    sim_by_item = _group_by_item(simulated_samples)
    compared_items = tuple(sorted(real_by_item.keys() & sim_by_item.keys()))
    missing_samples: list[str] = []
    route_mismatches: list[str] = []
    xy_errors: list[float] = []
    z_errors: list[float] = []
    yaw_errors: list[float] = []
    route_time_errors: list[float] = []

    for item_id in compared_items:
        real_item = real_by_item[item_id]
        sim_item = sim_by_item[item_id]
        if len(real_item) < acceptance.min_samples_per_item:
            missing_samples.append(f"{item_id}: real has {len(real_item)} samples")
            continue
        if len(sim_item) < acceptance.min_samples_per_item:
            missing_samples.append(f"{item_id}: simulated has {len(sim_item)} samples")
            continue

        for real_sample in real_item:
            simulated = _interpolate_sample(sim_item, real_sample.time_s)
            if simulated is None:
                missing_samples.append(f"{item_id}: no simulated sample at t={real_sample.time_s:.3f}")
                continue
            xy_errors.append(math.hypot(simulated.x_m - real_sample.x_m, simulated.y_m - real_sample.y_m))
            z_errors.append(abs(simulated.z_m - real_sample.z_m))
            yaw_errors.append(abs(_angle_delta(simulated.yaw_rad, real_sample.yaw_rad)))

        real_final_route = _last_non_main_route(real_item)
        sim_final_route = _last_non_main_route(sim_item)
        if real_final_route != sim_final_route:
            route_mismatches.append(f"{item_id}: real={real_final_route} simulated={sim_final_route}")

        real_route_time = _first_route_time(real_item, real_final_route)
        sim_route_time = _first_route_time(sim_item, real_final_route)
        if real_route_time is not None and sim_route_time is not None:
            route_time_errors.append(abs(sim_route_time - real_route_time))
        elif real_final_route != "main":
            missing_samples.append(f"{item_id}: missing route entry time for {real_final_route}")

    max_xy = max(xy_errors, default=math.inf)
    rms_xy = math.sqrt(sum(error * error for error in xy_errors) / len(xy_errors)) if xy_errors else math.inf
    max_z = max(z_errors, default=math.inf)
    max_yaw = max(yaw_errors, default=math.inf)
    max_route_time = max(route_time_errors, default=0.0)
    passed = (
        bool(compared_items)
        and not missing_samples
        and not route_mismatches
        and max_xy <= acceptance.max_xy_error_m
        and max_z <= acceptance.max_z_error_m
        and max_yaw <= acceptance.max_yaw_error_rad
        and max_route_time <= acceptance.max_route_time_error_s
    )
    return CalibrationReport(
        passed=passed,
        compared_items=compared_items,
        max_xy_error_m=max_xy,
        rms_xy_error_m=rms_xy,
        max_z_error_m=max_z,
        max_yaw_error_rad=max_yaw,
        max_route_time_error_s=max_route_time,
        route_mismatches=tuple(route_mismatches),
        missing_samples=tuple(missing_samples),
    )


def format_report(report: CalibrationReport, config: dict) -> str:
    status = config["calibration"].get("status", "unknown")
    lines = [
        f"calibration_status: {status}",
        f"passed: {str(report.passed).lower()}",
        f"items: {', '.join(report.compared_items) if report.compared_items else '<none>'}",
        f"max_xy_error_mm: {report.max_xy_error_m * 1000.0:.3f}",
        f"rms_xy_error_mm: {report.rms_xy_error_m * 1000.0:.3f}",
        f"max_z_error_mm: {report.max_z_error_m * 1000.0:.3f}",
        f"max_yaw_error_deg: {math.degrees(report.max_yaw_error_rad):.3f}",
        f"max_route_time_error_s: {report.max_route_time_error_s:.3f}",
    ]
    if report.route_mismatches:
        lines.append("route_mismatches:")
        lines.extend(f"  - {mismatch}" for mismatch in report.route_mismatches)
    if report.missing_samples:
        lines.append("missing_samples:")
        lines.extend(f"  - {sample}" for sample in report.missing_samples)
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = ArgumentParser(description="Compare measured prototype trajectories against Gazebo trajectories.")
    parser.add_argument("--config", type=Path, default=default_config_path())
    parser.add_argument("--real", type=Path, help="CSV with measured prototype trajectory.")
    parser.add_argument("--sim", type=Path, help="CSV with simulated Gazebo trajectory.")
    parser.add_argument("--require-calibrated", action="store_true")
    args = parser.parse_args(argv)

    config = load_calibration_config(args.config)
    status = config["calibration"].get("status", "unknown")
    if args.require_calibrated and status != "calibrated":
        print(f"calibration_status: {status}")
        print(config["calibration"].get("status_reason", "Calibration is not marked as calibrated."))
        return 2

    if args.real is None or args.sim is None:
        print(f"calibration_status: {status}")
        print("Supply --real and --sim CSV files to compute physical error.")
        return 0

    report = compare_trajectories(
        load_trajectory_csv(args.real),
        load_trajectory_csv(args.sim),
        acceptance_from_config(config),
    )
    print(format_report(report, config))
    return 0 if report.passed else 1


def _group_by_item(samples: Iterable[TrajectorySample]) -> dict[str, list[TrajectorySample]]:
    grouped: dict[str, list[TrajectorySample]] = {}
    for sample in samples:
        grouped.setdefault(sample.item_id, []).append(sample)
    for item_samples in grouped.values():
        item_samples.sort(key=lambda sample: sample.time_s)
    return grouped


def _interpolate_sample(samples: list[TrajectorySample], time_s: float) -> TrajectorySample | None:
    if time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    for left, right in zip(samples, samples[1:]):
        if left.time_s <= time_s <= right.time_s:
            if math.isclose(left.time_s, right.time_s):
                return left
            ratio = (time_s - left.time_s) / (right.time_s - left.time_s)
            return TrajectorySample(
                time_s=time_s,
                item_id=left.item_id,
                x_m=left.x_m + (right.x_m - left.x_m) * ratio,
                y_m=left.y_m + (right.y_m - left.y_m) * ratio,
                z_m=left.z_m + (right.z_m - left.z_m) * ratio,
                yaw_rad=left.yaw_rad + _angle_delta(right.yaw_rad, left.yaw_rad) * ratio,
                route=left.route if ratio < 0.5 else right.route,
            )
    return samples[0] if math.isclose(time_s, samples[0].time_s) else samples[-1]


def _angle_delta(left_rad: float, right_rad: float) -> float:
    return math.atan2(math.sin(left_rad - right_rad), math.cos(left_rad - right_rad))


def _last_non_main_route(samples: list[TrajectorySample]) -> str:
    for sample in reversed(samples):
        if sample.route and sample.route != "main":
            return sample.route
    return "main"


def _first_route_time(samples: list[TrajectorySample], route: str) -> float | None:
    for sample in samples:
        if sample.route == route:
            return sample.time_s
    return None


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
