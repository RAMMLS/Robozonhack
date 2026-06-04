from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Any

import yaml


DEFAULT_SCENARIO: dict[str, Any] = {
    "scenario": {"name": "default", "duration_sec": 300},
    "conveyor": {
        "belt_speed_mps": 0.7,
        "length_m": 12.0,
        "zone_count": 6,
        "nominal_rate_items_per_min": 36,
    },
    "routes": [
        {"lane_id": "lane_fast", "capacity_items": 40},
        {"lane_id": "lane_fragile", "capacity_items": 20},
        {"lane_id": "lane_heavy", "capacity_items": 18},
        {"lane_id": "manual_inspection", "capacity_items": 12},
        {"lane_id": "overflow", "capacity_items": 30},
    ],
    "product_mix": [
        {
            "sku_prefix": "FM",
            "category": "fast_moving",
            "target_lane": "lane_fast",
            "share": 1.0,
            "weight_kg_range": [0.2, 3.0],
            "dims_mm_range": {
                "length": [120, 450],
                "width": [80, 320],
                "height": [30, 220],
            },
        }
    ],
    "faults": {
        "jam_probability_per_item": 0.0,
        "low_confidence_probability": 0.0,
        "overflow_when_lane_load_ratio_gte": 0.85,
        "jam_recovery_sec": 8,
    },
    "metrics": {"publish_period_sec": 5},
}


def load_scenario(path: str | None) -> dict[str, Any]:
    """Load a YAML scenario and merge it with stable defaults."""
    if not path:
        return deepcopy(DEFAULT_SCENARIO)

    scenario_path = Path(path).expanduser()
    if not scenario_path.is_file():
        raise FileNotFoundError(f"Scenario file does not exist: {scenario_path}")

    with scenario_path.open("r", encoding="utf-8") as scenario_file:
        loaded = yaml.safe_load(scenario_file) or {}

    return _deep_merge(deepcopy(DEFAULT_SCENARIO), loaded)


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            base[key] = _deep_merge(base[key], value)
        else:
            base[key] = value
    return base

