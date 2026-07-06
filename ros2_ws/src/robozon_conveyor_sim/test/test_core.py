from pathlib import Path
import math

import pytest

from robozon_conveyor_sim.core import (
    CATEGORY_ROUND,
    CATEGORY_SORTABLE,
    CATEGORY_WRONG_DIMS,
    ConveyorConfig,
    ConveyorSimulator,
    ItemState,
    _footprints_overlap_dimensions,
    classify_item,
    load_catalog,
    load_config,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_classification_dimension_rule_has_priority():
    assert classify_item((301.0, 200.5, 200.0), False) == CATEGORY_SORTABLE
    assert classify_item((91.2, 305.0, 91.3), True) == CATEGORY_ROUND
    assert classify_item((401.0, 300.5, 400.0), False) == CATEGORY_WRONG_DIMS
    assert classify_item((9.0, 13.2, 148.5), True) == CATEGORY_ROUND


def test_catalog_matches_expected_routes():
    catalog = load_catalog(PACKAGE_ROOT / "config" / "object_catalog.yaml")
    routes = {spec.name: classify_item(spec.dimensions_mm, spec.circular_section) for spec in catalog}

    assert routes["Korob 300x200x200"] == CATEGORY_SORTABLE
    assert routes["Lunchbox"] == CATEGORY_SORTABLE
    assert routes["Bottle"] == CATEGORY_ROUND
    assert routes["Plate"] == CATEGORY_ROUND
    assert routes["Puff"] == CATEGORY_WRONG_DIMS
    assert routes["Pen"] == CATEGORY_ROUND


def test_item_footprint_uses_horizontal_deck_dimensions():
    bottle = ItemState(
        item_id=1,
        spec_name="Bottle",
        dimensions_mm=(91.2, 305.0, 91.3),
        circular_section=True,
        x_m=0.0,
    )

    assert bottle.size_m == pytest.approx((0.0912, 0.0913, 0.305))
    assert bottle.footprint_length_m == pytest.approx(0.0912)
    assert bottle.footprint_width_m == pytest.approx(0.0913)


def test_simulation_moves_every_roller_and_processes_items():
    catalog = load_catalog(PACKAGE_ROOT / "config" / "object_catalog.yaml")
    config = ConveyorConfig(spawn_rate_per_min=36.0, random_seed=3)
    sim = ConveyorSimulator(config, catalog)

    initial_angles = sim.snapshot().roller_angles_rad
    snapshot = sim.run_for(24.0)

    assert len(snapshot.roller_angles_rad) == config.roller_count
    assert len(snapshot.roller_steer_angles_rad) == config.roller_count
    assert len(snapshot.stages) == 3
    assert any(abs(after - before) > 0.01 for before, after in zip(initial_angles, snapshot.roller_angles_rad))
    assert snapshot.metrics.processed_count > 0
    assert snapshot.metrics.average_cycle_time_s > 0.0
    assert snapshot.metrics.roller_rpm > 100.0
    assert snapshot.metrics.route_b > 0
    assert snapshot.metrics.route_c > 0
    assert snapshot.metrics.route_d > 0


def test_filter_stage_turns_long_rollers_to_45_degrees():
    catalog = load_catalog(PACKAGE_ROOT / "config" / "object_catalog.yaml")
    wrong_dimension_item = [spec for spec in catalog if spec.name == "Puff"]
    config = ConveyorConfig(spawn_rate_per_min=60.0, random_seed=11)
    sim = ConveyorSimulator(config, wrong_dimension_item)

    peak_steer = 0.0
    active_stage_seen = False
    for _ in range(int(config.tick_hz * 8.0)):
        snapshot = sim.step(1.0 / config.tick_hz)
        peak_steer = max(peak_steer, max(abs(angle) for angle in snapshot.roller_steer_angles_rad))
        active_stage_seen = active_stage_seen or any(stage.active and stage.route == "C" for stage in snapshot.stages)
        if peak_steer > math.radians(44.0):
            break

    assert active_stage_seen
    assert math.radians(44.0) < peak_steer <= math.radians(45.0)


def test_stress_scenario_preserves_determinism():
    catalog = load_catalog(PACKAGE_ROOT / "config" / "object_catalog.yaml")
    config = load_config(PACKAGE_ROOT / "config" / "scenario_stress.yaml")
    first = ConveyorSimulator(config, catalog).run_for(8.0)
    second = ConveyorSimulator(config, catalog).run_for(8.0)

    assert first.metrics.processed_count == second.metrics.processed_count
    assert first.metrics.jam_count == second.metrics.jam_count
    assert [item.spec_name for item in first.items] == [item.spec_name for item in second.items]


def test_active_footprints_do_not_intersect_under_dense_flow():
    catalog = load_catalog(PACKAGE_ROOT / "config" / "object_catalog.yaml")
    config = ConveyorConfig(
        spawn_rate_per_min=72.0,
        belt_speed_mps=0.5,
        min_gap_m=0.18,
        safety_gap_m=0.08,
        max_items=28,
        random_seed=23,
    )
    sim = ConveyorSimulator(config, catalog)

    collision_prevention_seen = False
    for _ in range(int(config.tick_hz * 60.0)):
        snapshot = sim.step(1.0 / config.tick_hz)
        collision_prevention_seen = (
            collision_prevention_seen
            or snapshot.metrics.collision_preventions > 0
            or snapshot.metrics.stage_waits > 0
        )
        for index, first in enumerate(snapshot.items):
            for second in snapshot.items[index + 1 :]:
                overlaps = _footprints_overlap_dimensions(
                    first.dimensions_mm,
                    first.x_m,
                    first.y_m,
                    first.yaw_rad,
                    second.dimensions_mm,
                    second.x_m,
                    second.y_m,
                    second.yaw_rad,
                    config.safety_gap_m - 1.0e-6,
                )
                assert not overlaps, (
                    first.item_id,
                    second.item_id,
                    first.state,
                    second.state,
                    first.x_m,
                    second.x_m,
                )

    assert collision_prevention_seen
    assert snapshot.metrics.processed_count > 20
    assert snapshot.metrics.missed_filters == 0
