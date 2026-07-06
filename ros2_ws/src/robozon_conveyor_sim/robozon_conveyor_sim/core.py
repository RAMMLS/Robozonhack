from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
from random import Random
from typing import Any
import json
import math

try:
    import yaml
except ImportError:  # pragma: no cover - ROS 2 installations normally provide PyYAML.
    yaml = None


MIN_SORTER_DIMS_MM = (2.0, 10.0, 10.0)
MAX_SORTER_DIMS_MM = (320.0, 320.0, 450.0)

CATEGORY_SORTABLE = "sortable"
CATEGORY_WRONG_DIMS = "wrong_dimensions"
CATEGORY_ROUND = "round_section"

ROUTE_BY_CATEGORY = {
    CATEGORY_SORTABLE: "B",
    CATEGORY_WRONG_DIMS: "C",
    CATEGORY_ROUND: "D",
}

LANE_BY_ROUTE_M = {
    "B": 0.0,
    "C": 0.42,
    "D": -0.42,
}

ROUTE_LABELS = {
    "B": "sortable",
    "C": "wrong_dimensions",
    "D": "round_section",
}


@dataclass(frozen=True)
class ObjectSpec:
    name: str
    dimensions_mm: tuple[float, float, float]
    circular_section: bool = False
    mesh: str | None = None
    mass_kg: float = 0.4
    color: tuple[float, float, float] = (0.3, 0.5, 0.8)


@dataclass
class ConveyorConfig:
    length_m: float = 4.2
    width_m: float = 0.5
    height_m: float = 0.7
    belt_speed_mps: float = 0.45
    tick_hz: float = 60.0
    roller_count: int = 36
    roller_diameter_m: float = 0.064
    spawn_rate_per_min: float = 24.0
    scanner_x_m: float = 0.55
    exit_x_m: float = 4.12
    decision_latency_s: float = 0.12
    actuator_latency_s: float = 0.18
    filter_angle_deg: float = 45.0
    roller_steer_rate_radps: float = 5.2
    deflection_efficiency: float = 0.92
    min_gap_m: float = 0.38
    jam_gap_m: float = 0.16
    safety_gap_m: float = 0.08
    stage_clearance_m: float = 0.12
    max_items: int = 16
    random_seed: int = 7
    use_mesh_markers: bool = False


@dataclass
class ItemState:
    item_id: int
    spec_name: str
    dimensions_mm: tuple[float, float, float]
    circular_section: bool
    x_m: float
    y_m: float = 0.0
    yaw_rad: float = 0.0
    category: str | None = None
    route: str | None = None
    state: str = "infeed"
    mesh: str | None = None
    color: tuple[float, float, float] = (0.3, 0.5, 0.8)
    created_at_s: float = 0.0
    scanner_at_s: float | None = None
    decision_due_s: float | None = None
    decision_at_s: float | None = None
    actuator_due_s: float | None = None
    actuator_at_s: float | None = None
    exited_at_s: float | None = None
    jammed: bool = False
    active_stage: str | None = None

    @property
    def size_m(self) -> tuple[float, float, float]:
        x, y, z = self.dimensions_mm
        return (max(x / 1000.0, 0.012), max(z / 1000.0, 0.012), max(y / 1000.0, 0.012))

    @property
    def footprint_length_m(self) -> float:
        return _footprint_dimensions_m(self.dimensions_mm)[0]

    @property
    def footprint_width_m(self) -> float:
        return _footprint_dimensions_m(self.dimensions_mm)[1]

    @property
    def footprint_radius_m(self) -> float:
        length, width = _footprint_dimensions_m(self.dimensions_mm)
        return 0.5 * math.hypot(length, width)


@dataclass
class ConveyorEvent:
    time_s: float
    item_id: int | None
    kind: str
    message: str
    payload: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class FilterStage:
    name: str
    route: str
    category: str
    x_start_m: float
    x_end_m: float
    angle_rad: float
    exit_y_m: float


@dataclass(frozen=True)
class StageState:
    name: str
    route: str
    category: str
    x_start_m: float
    x_end_m: float
    angle_rad: float
    exit_y_m: float
    active: bool


@dataclass
class ConveyorMetrics:
    sim_time_s: float = 0.0
    processed_count: int = 0
    active_count: int = 0
    throughput_per_hour: float = 0.0
    average_cycle_time_s: float = 0.0
    roller_rpm: float = 0.0
    jam_count: int = 0
    scanner_hits: int = 0
    decisions: int = 0
    late_decisions: int = 0
    route_b: int = 0
    route_c: int = 0
    route_d: int = 0
    missed_filters: int = 0
    collision_preventions: int = 0
    stage_waits: int = 0


@dataclass
class ConveyorSnapshot:
    time_s: float
    items: list[ItemState]
    roller_angles_rad: list[float]
    roller_steer_angles_rad: list[float]
    stages: list[StageState]
    metrics: ConveyorMetrics
    sensors: dict[str, bool]
    events: list[ConveyorEvent]

    def to_json(self) -> str:
        return json.dumps(_to_primitive(self), ensure_ascii=False, separators=(",", ":"))


def _to_primitive(value: Any) -> Any:
    if hasattr(value, "__dataclass_fields__"):
        return {key: _to_primitive(val) for key, val in asdict(value).items()}
    if isinstance(value, dict):
        return {key: _to_primitive(val) for key, val in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_primitive(val) for val in value]
    return value


def classify_item(dimensions_mm: tuple[float, float, float], circular_section: bool) -> str:
    """Classify with the Track 3 priority: dimensions first, circular section second."""

    ordered = tuple(sorted(float(value) for value in dimensions_mm))
    below_min = any(value < minimum for value, minimum in zip(ordered, MIN_SORTER_DIMS_MM))
    above_max = any(value > maximum for value, maximum in zip(ordered, MAX_SORTER_DIMS_MM))

    if below_min or above_max:
        return CATEGORY_WRONG_DIMS
    if circular_section:
        return CATEGORY_ROUND
    return CATEGORY_SORTABLE


def load_catalog(path: str | Path) -> list[ObjectSpec]:
    if yaml is None:
        raise RuntimeError("PyYAML is required to load YAML object catalogs.")

    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    items = raw.get("objects", raw if isinstance(raw, list) else [])
    catalog = []
    for item in items:
        catalog.append(
            ObjectSpec(
                name=str(item["name"]),
                dimensions_mm=tuple(float(v) for v in item["dimensions_mm"]),
                circular_section=bool(item.get("circular_section", False)),
                mesh=item.get("mesh"),
                mass_kg=float(item.get("mass_kg", 0.4)),
                color=tuple(float(v) for v in item.get("color", [0.3, 0.5, 0.8])),
            )
        )
    return catalog


def load_config(path: str | Path) -> ConveyorConfig:
    if yaml is None:
        raise RuntimeError("PyYAML is required to load YAML conveyor scenarios.")

    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    raw = raw.get("conveyor", raw)
    known = {field_name for field_name in ConveyorConfig.__dataclass_fields__}
    values = {key: value for key, value in raw.items() if key in known}
    return ConveyorConfig(**values)


class ConveyorSimulator:
    """Deterministic kinematic conveyor model used by ROS nodes and unit tests."""

    def __init__(self, config: ConveyorConfig, catalog: list[ObjectSpec]):
        if not catalog:
            raise ValueError("Object catalog must not be empty.")

        self.config = config
        self.catalog = catalog
        self.random = Random(config.random_seed)
        self.time_s = 0.0
        self._next_item_id = 1
        self._spawn_budget = 0.0
        self._roller_angles = [0.0 for _ in range(config.roller_count)]
        self._roller_steer_angles = [0.0 for _ in range(config.roller_count)]
        self._stages = _default_filter_stages(config)
        self._items: list[ItemState] = []
        self._events: list[ConveyorEvent] = []
        self._cycle_times: list[float] = []
        self._metrics = ConveyorMetrics()
        self._last_jam_pairs: set[tuple[int, int]] = set()
        self._last_blocked_pairs: set[tuple[int, int]] = set()
        self._last_stage_waits: set[tuple[int, str]] = set()

    @property
    def roller_rpm(self) -> float:
        radius = max(self.config.roller_diameter_m / 2.0, 0.001)
        return self.config.belt_speed_mps / (2.0 * math.pi * radius) * 60.0

    def step(self, dt_s: float) -> ConveyorSnapshot:
        dt_s = max(0.0, min(float(dt_s), 0.1))
        self.time_s += dt_s
        self._events = []
        self._advance_rollers(dt_s)
        self._spawn_budget += dt_s
        self._spawn_items_if_due()
        self._advance_items(dt_s)
        self._update_metrics()
        return self.snapshot()

    def run_for(self, duration_s: float, dt_s: float | None = None) -> ConveyorSnapshot:
        step = dt_s if dt_s is not None else 1.0 / self.config.tick_hz
        remaining = max(0.0, duration_s)
        snapshot = self.snapshot()
        while remaining > 1.0e-9:
            actual = min(step, remaining)
            snapshot = self.step(actual)
            remaining -= actual
        return snapshot

    def snapshot(self) -> ConveyorSnapshot:
        return ConveyorSnapshot(
            time_s=self.time_s,
            items=[_copy_item(item) for item in self._items],
            roller_angles_rad=list(self._roller_angles),
            roller_steer_angles_rad=list(self._roller_steer_angles),
            stages=self._stage_states(),
            metrics=self._metrics,
            sensors=self._sensor_state(),
            events=list(self._events),
        )

    def _advance_rollers(self, dt_s: float) -> None:
        radius = max(self.config.roller_diameter_m / 2.0, 0.001)
        angular_speed = self.config.belt_speed_mps / radius
        for index, angle in enumerate(self._roller_angles):
            self._roller_angles[index] = (angle + angular_speed * dt_s) % (2.0 * math.pi)
            target = self._target_steer_for_roller(index)
            self._roller_steer_angles[index] = _approach(
                self._roller_steer_angles[index],
                target,
                self.config.roller_steer_rate_radps * dt_s,
            )

    def _spawn_items_if_due(self) -> None:
        if self.config.spawn_rate_per_min <= 0.0:
            return

        interval_s = 60.0 / self.config.spawn_rate_per_min
        while self._spawn_budget >= interval_s and len(self._items) < self.config.max_items:
            spec = self.catalog[(self._next_item_id - 1) % len(self.catalog)]
            if self._can_spawn(spec):
                self._spawn_budget -= interval_s
                self._spawn_item(spec)
            else:
                break

    def _can_spawn(self, spec: ObjectSpec) -> bool:
        candidate_length, _ = _footprint_dimensions_m(spec.dimensions_mm)
        candidate_radius = _footprint_radius_m(spec.dimensions_mm)
        for item in self._items:
            if _footprints_overlap_dimensions(
                spec.dimensions_mm,
                0.0,
                0.0,
                0.0,
                item.dimensions_mm,
                item.x_m,
                item.y_m,
                item.yaw_rad,
                self.config.safety_gap_m,
            ):
                return False
            if item.x_m < self.config.min_gap_m + candidate_length * 0.5 + item.footprint_length_m * 0.5:
                return False
        return True

    def _spawn_item(self, spec: ObjectSpec) -> None:
        jitter_y = self.random.uniform(-0.055, 0.055)
        yaw = self.random.uniform(-0.10, 0.10)
        item = ItemState(
            item_id=self._next_item_id,
            spec_name=spec.name,
            dimensions_mm=spec.dimensions_mm,
            circular_section=spec.circular_section,
            x_m=0.0,
            y_m=jitter_y,
            yaw_rad=yaw,
            mesh=spec.mesh,
            color=spec.color,
            created_at_s=self.time_s,
        )
        self._next_item_id += 1
        self._items.append(item)
        self._emit(item.item_id, "spawn", f"{item.spec_name} entered the conveyor", {"spec": item.spec_name})

    def _advance_items(self, dt_s: float) -> None:
        self._apply_jam_model()
        remaining = []
        moved: list[ItemState] = []
        active_blocked_pairs: set[tuple[int, int]] = set()
        active_stage_waits: set[tuple[int, str]] = set()

        ordered_items = sorted(self._items, key=lambda state: state.x_m, reverse=True)
        for index, item in enumerate(ordered_items):
            item.active_stage = None
            if not item.jammed:
                unmoved = [other for other in ordered_items[index + 1 :] if other.exited_at_s is None]
                block = self._move_item(item, dt_s, [*moved, *unmoved])
                if block is not None:
                    if isinstance(block, int):
                        active_blocked_pairs.add((item.item_id, block))
                    else:
                        active_stage_waits.add((item.item_id, block))

            if item.scanner_at_s is None and item.x_m >= self.config.scanner_x_m:
                self._scan_item(item)

            if item.decision_due_s is not None and item.decision_at_s is None and self.time_s >= item.decision_due_s:
                self._commit_decision(item)

            if item.exited_at_s is not None:
                continue
            if item.x_m >= self.config.exit_x_m:
                if item.route is not None:
                    self._metrics.missed_filters += 1
                    self._emit(
                        item.item_id,
                        "missed_filter",
                        f"{item.spec_name} reached the fallback exit after route {item.route}",
                        {"route": item.route},
                    )
                self._finish_item(item)
            else:
                remaining.append(item)
                moved.append(item)

        for pair in active_blocked_pairs:
            if pair not in self._last_blocked_pairs:
                self._metrics.collision_preventions += 1
                self._metrics.jam_count += 1
                self._emit(
                    pair[0],
                    "collision_prevented",
                    f"item {pair[0]} stopped before intersecting item {pair[1]}",
                    {"blocked_by_item_id": pair[1]},
                )
        for wait in active_stage_waits:
            if wait not in self._last_stage_waits:
                self._metrics.stage_waits += 1
                self._emit(
                    wait[0],
                    "stage_wait",
                    f"item {wait[0]} waits before occupied {wait[1]}",
                    {"stage": wait[1]},
                )
        self._last_blocked_pairs = active_blocked_pairs
        self._last_stage_waits = active_stage_waits
        self._items = sorted(remaining, key=lambda state: state.item_id)

    def _scan_item(self, item: ItemState) -> None:
        item.scanner_at_s = self.time_s
        item.category = classify_item(item.dimensions_mm, item.circular_section)
        item.route = ROUTE_BY_CATEGORY[item.category]
        item.decision_due_s = self.time_s + self.config.decision_latency_s
        item.state = "scanned"
        self._metrics.scanner_hits += 1
        self._emit(
            item.item_id,
            "scan",
            f"scanner classified {item.spec_name} as {item.category}",
            {"category": item.category, "route": item.route},
        )

    def _commit_decision(self, item: ItemState) -> None:
        item.decision_at_s = self.time_s
        item.actuator_due_s = self.time_s + self.config.actuator_latency_s
        item.state = "decision_ready"
        self._metrics.decisions += 1
        stage = self._stage_for_route(item.route)
        late = bool(stage and item.x_m > stage.x_start_m)
        if late:
            self._metrics.late_decisions += 1
        self._emit(
            item.item_id,
            "decision",
            f"route {item.route} is ready for {item.spec_name}",
            {"route": item.route, "late": late},
        )

    def _actuate_if_ready(self, item: ItemState, stage: FilterStage) -> None:
        if item.actuator_due_s is None or item.actuator_at_s is not None:
            return
        if self.time_s < item.actuator_due_s:
            return
        item.actuator_at_s = self.time_s
        item.state = "routing"
        self._emit(
            item.item_id,
            "actuator",
            f"{stage.name} turns rollers to {math.degrees(stage.angle_rad):.0f} deg for route {stage.route}",
            {"route": item.route, "stage": stage.name, "angle_deg": math.degrees(stage.angle_rad)},
        )

    def _move_item(self, item: ItemState, dt_s: float, blockers: list[ItemState]) -> int | str | None:
        stage = self._matching_stage_for_item(item)
        if stage is None:
            candidate_x = item.x_m + self.config.belt_speed_mps * dt_s
            candidate_y = item.y_m
            stage_wait = self._stage_wait_reason(item, candidate_x)
            if stage_wait is not None:
                self._retreat_until_clear(item, [other for other in blockers if other.x_m > item.x_m])
                item.state = "queued_for_stage"
                item.jammed = True
                return stage_wait
            blocked_by = self._blocking_item_id(item, candidate_x, candidate_y, item.yaw_rad, blockers)
            if blocked_by is not None:
                item.state = "blocked"
                item.jammed = True
                return blocked_by
            item.x_m = candidate_x
            return None

        self._actuate_if_ready(item, stage)
        if item.actuator_at_s is None:
            candidate_x = item.x_m + self.config.belt_speed_mps * dt_s
            blocked_by = self._blocking_item_id(item, candidate_x, item.y_m, item.yaw_rad, blockers)
            if blocked_by is not None:
                item.state = "blocked"
                item.jammed = True
                return blocked_by
            item.x_m = candidate_x
            return None

        item.active_stage = stage.name
        item.state = "filtering"
        angle = stage.angle_rad
        longitudinal_speed = self.config.belt_speed_mps * max(0.45, math.cos(abs(angle)))
        lateral_speed = self.config.belt_speed_mps * math.sin(angle) * self.config.deflection_efficiency
        candidate_x = item.x_m + longitudinal_speed * dt_s
        candidate_y = item.y_m + lateral_speed * dt_s
        candidate_yaw = _approach(item.yaw_rad, angle * 0.45, 0.9 * dt_s)
        blocked_by = self._blocking_item_id(item, candidate_x, candidate_y, candidate_yaw, blockers)
        if blocked_by is not None:
            item.state = "blocked"
            item.jammed = True
            return blocked_by
        item.x_m = candidate_x
        item.y_m = candidate_y
        item.yaw_rad = candidate_yaw

        reached_lateral_exit = item.y_m >= stage.exit_y_m if stage.exit_y_m > 0.0 else item.y_m <= stage.exit_y_m
        reached_stage_end = item.x_m >= stage.x_end_m + 0.03
        if reached_lateral_exit or reached_stage_end:
            item.y_m = stage.exit_y_m
            item.state = "routed"
            self._finish_item(item)
        return None

    def _finish_item(self, item: ItemState) -> None:
        item.exited_at_s = self.time_s
        route = item.route or "unknown"
        if route == "B":
            self._metrics.route_b += 1
        elif route == "C":
            self._metrics.route_c += 1
        elif route == "D":
            self._metrics.route_d += 1
        self._metrics.processed_count += 1
        self._cycle_times.append(self.time_s - item.created_at_s)
        self._emit(
            item.item_id,
            "exit",
            f"{item.spec_name} exited through route {route}",
            {
                "route": route,
                "cycle_time_s": self.time_s - item.created_at_s,
                "x_m": item.x_m,
                "y_m": item.y_m,
                "state": item.state,
            },
        )

    def _apply_jam_model(self) -> None:
        for item in self._items:
            item.jammed = False

        active_pairs = set()
        ordered = sorted(self._items, key=lambda item: item.x_m)
        for lead_index, lead in enumerate(ordered):
            for follow in ordered[:lead_index]:
                if not _footprints_overlap(
                    follow,
                    follow.x_m,
                    follow.y_m,
                    follow.yaw_rad,
                    lead,
                    lead.x_m,
                    lead.y_m,
                    lead.yaw_rad,
                    self.config.safety_gap_m,
                ):
                    continue
                follow.jammed = True
                pair = (follow.item_id, lead.item_id)
                active_pairs.add(pair)
                if pair not in self._last_jam_pairs:
                    center_distance = math.hypot(lead.x_m - follow.x_m, lead.y_m - follow.y_m)
                    self._metrics.jam_count += 1
                    self._emit(
                        follow.item_id,
                        "jam",
                        f"item {follow.item_id} stopped behind item {lead.item_id}",
                        {"lead_item_id": lead.item_id, "center_distance_m": center_distance},
                    )
        self._last_jam_pairs = active_pairs

    def _sensor_state(self) -> dict[str, bool]:
        scanner = any(abs(item.x_m - self.config.scanner_x_m) < 0.045 for item in self._items)
        exit_gate = any(abs(item.x_m - self.config.exit_x_m) < 0.08 for item in self._items)
        sensors = {"scanner": scanner, "exit": exit_gate}
        for stage in self._stages:
            sensors[stage.name] = self._stage_is_active(stage)
        return sensors

    def _update_metrics(self) -> None:
        elapsed = max(self.time_s, 1.0e-9)
        self._metrics.sim_time_s = self.time_s
        self._metrics.active_count = len(self._items)
        self._metrics.throughput_per_hour = self._metrics.processed_count / elapsed * 3600.0
        self._metrics.average_cycle_time_s = (
            sum(self._cycle_times) / len(self._cycle_times) if self._cycle_times else 0.0
        )
        self._metrics.roller_rpm = self.roller_rpm

    def _emit(self, item_id: int | None, kind: str, message: str, payload: dict[str, Any] | None = None) -> None:
        self._events.append(
            ConveyorEvent(
                time_s=self.time_s,
                item_id=item_id,
                kind=kind,
                message=message,
                payload=payload or {},
            )
        )

    def _matching_stage_for_item(self, item: ItemState) -> FilterStage | None:
        if item.route is None:
            return None
        for stage in self._stages:
            if item.route != stage.route:
                continue
            if stage.x_start_m <= item.x_m <= stage.x_end_m:
                return stage
        return None

    def _stage_for_route(self, route: str | None) -> FilterStage | None:
        if route is None:
            return None
        for stage in self._stages:
            if stage.route == route:
                return stage
        return None

    def _stage_wait_reason(self, item: ItemState, candidate_x: float) -> str | None:
        stage = self._stage_for_route(item.route)
        if stage is None or item.x_m >= stage.x_start_m:
            return None
        entry_limit = stage.x_start_m - item.footprint_radius_m - self.config.stage_clearance_m
        if candidate_x < entry_limit:
            return None
        if self._stage_is_reserved(stage, item):
            if item.x_m < entry_limit:
                item.x_m = min(candidate_x, entry_limit)
            return stage.name
        return None

    def _stage_is_reserved(self, stage: FilterStage, item: ItemState) -> bool:
        start = stage.x_start_m - self.config.stage_clearance_m
        end = stage.x_end_m + self.config.stage_clearance_m
        for other in self._items:
            if other.item_id == item.item_id:
                continue
            if other.x_m <= item.x_m:
                continue
            other_start = other.x_m - other.footprint_radius_m
            other_end = other.x_m + other.footprint_radius_m
            if other_end >= start and other_start <= end:
                return True
        return False

    def _blocking_item_id(
        self,
        item: ItemState,
        candidate_x: float,
        candidate_y: float,
        candidate_yaw: float,
        blockers: list[ItemState],
    ) -> int | None:
        for other in blockers:
            if _footprints_overlap(
                item,
                candidate_x,
                candidate_y,
                candidate_yaw,
                other,
                other.x_m,
                other.y_m,
                other.yaw_rad,
                self.config.safety_gap_m,
            ):
                return other.item_id
        return None

    def _retreat_until_clear(self, item: ItemState, blockers: list[ItemState]) -> None:
        step_m = 0.002
        for _ in range(300):
            if self._blocking_item_id(item, item.x_m, item.y_m, item.yaw_rad, blockers) is None:
                return
            item.x_m = max(0.0, item.x_m - step_m)

    def _stage_is_active(self, stage: FilterStage) -> bool:
        for item in self._items:
            if item.route != stage.route:
                continue
            if item.actuator_due_s is None or self.time_s < item.actuator_due_s:
                continue
            if stage.x_start_m - 0.12 <= item.x_m <= stage.x_end_m + 0.03:
                return True
        return False

    def _stage_states(self) -> list[StageState]:
        return [
            StageState(
                name=stage.name,
                route=stage.route,
                category=stage.category,
                x_start_m=stage.x_start_m,
                x_end_m=stage.x_end_m,
                angle_rad=stage.angle_rad,
                exit_y_m=stage.exit_y_m,
                active=self._stage_is_active(stage),
            )
            for stage in self._stages
        ]

    def _target_steer_for_roller(self, roller_index: int) -> float:
        roller_x = self.config.length_m * (roller_index + 0.5) / self.config.roller_count
        for stage in self._stages:
            if stage.x_start_m <= roller_x <= stage.x_end_m and self._stage_is_active(stage):
                return stage.angle_rad
        return 0.0


def _copy_item(item: ItemState) -> ItemState:
    return ItemState(**asdict(item))


def _footprint_dimensions_m(dimensions_mm: tuple[float, float, float]) -> tuple[float, float]:
    length_x_mm, _, width_y_mm = dimensions_mm
    return max(float(length_x_mm), 1.0) / 1000.0, max(float(width_y_mm), 1.0) / 1000.0


def _footprint_radius_m(dimensions_mm: tuple[float, float, float]) -> float:
    length, width = _footprint_dimensions_m(dimensions_mm)
    return 0.5 * math.hypot(length, width)


def _footprints_overlap(
    first: ItemState,
    first_x_m: float,
    first_y_m: float,
    first_yaw_rad: float,
    second: ItemState,
    second_x_m: float,
    second_y_m: float,
    second_yaw_rad: float,
    margin_m: float,
) -> bool:
    return _footprints_overlap_dimensions(
        first.dimensions_mm,
        first_x_m,
        first_y_m,
        first_yaw_rad,
        second.dimensions_mm,
        second_x_m,
        second_y_m,
        second_yaw_rad,
        margin_m,
    )


def _footprints_overlap_dimensions(
    first_dimensions_mm: tuple[float, float, float],
    first_x_m: float,
    first_y_m: float,
    first_yaw_rad: float,
    second_dimensions_mm: tuple[float, float, float],
    second_x_m: float,
    second_y_m: float,
    second_yaw_rad: float,
    margin_m: float,
) -> bool:
    first_length, first_width = _footprint_dimensions_m(first_dimensions_mm)
    second_length, second_width = _footprint_dimensions_m(second_dimensions_mm)
    margin_each = max(0.0, margin_m) * 0.5
    first_half = (first_length * 0.5 + margin_each, first_width * 0.5 + margin_each)
    second_half = (second_length * 0.5 + margin_each, second_width * 0.5 + margin_each)
    first_axes = _footprint_axes(first_yaw_rad)
    second_axes = _footprint_axes(second_yaw_rad)

    for axis in (*first_axes, *second_axes):
        first_min, first_max = _project_footprint((first_x_m, first_y_m), first_half, first_axes, axis)
        second_min, second_max = _project_footprint((second_x_m, second_y_m), second_half, second_axes, axis)
        if first_max <= second_min or second_max <= first_min:
            return False
    return True


def _footprint_axes(yaw_rad: float) -> tuple[tuple[float, float], tuple[float, float]]:
    cos_yaw = math.cos(yaw_rad)
    sin_yaw = math.sin(yaw_rad)
    return ((cos_yaw, sin_yaw), (-sin_yaw, cos_yaw))


def _project_footprint(
    center: tuple[float, float],
    half_extents: tuple[float, float],
    local_axes: tuple[tuple[float, float], tuple[float, float]],
    axis: tuple[float, float],
) -> tuple[float, float]:
    center_projection = center[0] * axis[0] + center[1] * axis[1]
    radius = (
        half_extents[0] * abs(local_axes[0][0] * axis[0] + local_axes[0][1] * axis[1])
        + half_extents[1] * abs(local_axes[1][0] * axis[0] + local_axes[1][1] * axis[1])
    )
    return center_projection - radius, center_projection + radius


def _default_filter_stages(config: ConveyorConfig) -> tuple[FilterStage, FilterStage, FilterStage]:
    angle = math.radians(abs(config.filter_angle_deg))
    return (
        FilterStage(
            name="stage_1_size",
            route="C",
            category=CATEGORY_WRONG_DIMS,
            x_start_m=config.length_m * 0.24,
            x_end_m=config.length_m * 0.38,
            angle_rad=angle,
            exit_y_m=0.48,
        ),
        FilterStage(
            name="stage_2_round",
            route="D",
            category=CATEGORY_ROUND,
            x_start_m=config.length_m * 0.48,
            x_end_m=config.length_m * 0.62,
            angle_rad=-angle,
            exit_y_m=-0.48,
        ),
        FilterStage(
            name="stage_3_sortable",
            route="B",
            category=CATEGORY_SORTABLE,
            x_start_m=config.length_m * 0.72,
            x_end_m=config.length_m * 0.86,
            angle_rad=angle,
            exit_y_m=0.48,
        ),
    )


def _approach(current: float, target: float, max_delta: float) -> float:
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + math.copysign(max_delta, delta)
