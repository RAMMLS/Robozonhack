from __future__ import annotations

from argparse import ArgumentParser
from csv import DictWriter
from pathlib import Path
import sys


REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = REPO_ROOT / "ros2_ws" / "src" / "robozon_conveyor_sim"
sys.path.insert(0, str(PACKAGE_ROOT))

from robozon_conveyor_sim.core import ConveyorConfig, ConveyorSimulator, load_catalog  # noqa: E402


def parse_values(raw: str) -> list[float]:
    return [float(part.strip()) for part in raw.split(",") if part.strip()]


def run_sweep(speeds: list[float], rates: list[float], duration_s: float) -> list[dict[str, float]]:
    catalog = load_catalog(PACKAGE_ROOT / "config" / "object_catalog.yaml")
    rows = []
    for speed in speeds:
        for rate in rates:
            config = ConveyorConfig(
                belt_speed_mps=speed,
                spawn_rate_per_min=rate,
                random_seed=7,
            )
            snapshot = ConveyorSimulator(config, catalog).run_for(duration_s)
            metrics = snapshot.metrics
            rows.append(
                {
                    "belt_speed_mps": speed,
                    "spawn_rate_per_min": rate,
                    "duration_s": duration_s,
                    "processed_count": metrics.processed_count,
                    "throughput_per_hour": round(metrics.throughput_per_hour, 3),
                    "average_cycle_time_s": round(metrics.average_cycle_time_s, 3),
                    "roller_rpm": round(metrics.roller_rpm, 3),
                    "scanner_hits": metrics.scanner_hits,
                    "decisions": metrics.decisions,
                    "late_decisions": metrics.late_decisions,
                    "jam_count": metrics.jam_count,
                    "route_b": metrics.route_b,
                    "route_c": metrics.route_c,
                    "route_d": metrics.route_d,
                }
            )
    return rows


def main() -> int:
    parser = ArgumentParser(description="Run deterministic conveyor parameter sweeps.")
    parser.add_argument("--speeds", default="0.35,0.45,0.55", help="Comma-separated belt speeds in m/s.")
    parser.add_argument("--rates", default="18,24,36,48", help="Comma-separated spawn rates per minute.")
    parser.add_argument("--duration", type=float, default=60.0, help="Simulation duration in seconds.")
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "simulation" / "results" / "parameter_sweep.csv"),
        help="CSV output path.",
    )
    args = parser.parse_args()

    rows = run_sweep(parse_values(args.speeds), parse_values(args.rates), args.duration)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as handle:
        writer = DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"wrote {len(rows)} rows to {output}")
    for row in rows:
        print(row)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
