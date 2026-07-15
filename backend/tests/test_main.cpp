#include "backend/router.hpp"
#include "backend/scheduler.hpp"

#include <cstdlib>
#include <iostream>

namespace {

void require(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "test failure: " << message << '\n';
    std::exit(1);
  }
}

}  // namespace

int main() {
  using namespace robozon::backend;

  const RoutingPolicy policy {};

  {
    const ClassificationResult result = classify_by_pdf_rules(
        DimensionsMm {9.0, 10.0, 10.0},
        true,
        policy);
    require(
        result == ClassificationResult::oversize,
        "oversize must win over round-section route");
  }

  {
    const DetectionInput input {
        .item_id = "round-ok",
        .run_id = "test-001",
        .observed_at_s = 0.0,
        .position_along_conveyor_m = 0.10,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.05,
        .confidence = 0.95,
        .dimensions_mm = {100.0, 100.0, 120.0},
        .has_round_section = true,
    };
    const RouteSelection selection = select_target_zone(input, policy);
    require(selection.target_zone.has_value(), "round object should have a zone");
    require(
        *selection.target_zone == TargetZone::d_repack,
        "round object inside dimensions must go to D");
  }

  {
    const DetectionInput input {
        .item_id = "low-confidence",
        .run_id = "test-002",
        .observed_at_s = 0.0,
        .position_along_conveyor_m = 0.10,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.05,
        .confidence = 0.20,
        .dimensions_mm = {100.0, 100.0, 120.0},
        .has_round_section = false,
    };
    const RouteSelection selection = select_target_zone(input, policy);
    require(
        selection.status == DecisionStatus::low_confidence,
        "low confidence must block route selection");
    require(
        !selection.target_zone.has_value(),
        "low confidence should not emit a target zone");
  }

  {
    const DetectionInput input {
        .item_id = "late-item",
        .run_id = "test-003",
        .observed_at_s = 10.0,
        .position_along_conveyor_m = 1.15,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.30,
        .confidence = 0.90,
        .dimensions_mm = {500.0, 100.0, 100.0},
        .has_round_section = false,
    };
    const RouteSelection selection = select_target_zone(input, policy);
    const ScheduledCommand command = schedule_command(
        input,
        selection,
        StageLayout {.zone_b_position_m = 2.20, .zone_c_position_m = 1.40, .zone_d_position_m = 1.80},
        TimingParameters {.actuator_latency_s = 0.15, .angle_settle_time_s = 0.10, .safety_margin_s = 0.05});
    require(
        command.status == DecisionStatus::late_decision,
        "late command must be marked as late_decision");
    require(
        command.command_time_s == command.decision_ready_time_s,
        "late decision should clamp command_time to decision_ready_time");
  }

  std::cout << "backend_tests: ok\n";
  return 0;
}

