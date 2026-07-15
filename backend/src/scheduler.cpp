#include "backend/scheduler.hpp"

#include <algorithm>

namespace robozon::backend {

double stage_position_for_zone(TargetZone zone, const StageLayout& layout) {
  switch (zone) {
    case TargetZone::b_main_sorter:
      return layout.zone_b_position_m;
    case TargetZone::c_oversize:
      return layout.zone_c_position_m;
    case TargetZone::d_repack:
      return layout.zone_d_position_m;
  }

  return layout.zone_b_position_m;
}

ScheduledCommand schedule_command(
    const DetectionInput& input,
    const RouteSelection& selection,
    const StageLayout& layout,
    const TimingParameters& timing) {
  ScheduledCommand command {};
  command.item_id = selection.item_id;
  command.run_id = selection.run_id;
  command.target_zone = selection.target_zone;
  command.status = selection.status;
  command.reason = selection.reason;
  command.decision_ready_time_s = selection.decision_ready_time_s;

  if (!selection.target_zone.has_value()) {
    return command;
  }

  if (input.belt_speed_mps <= 0.0) {
    command.status = DecisionStatus::invalid_input;
    command.reason = "belt_speed_mps must be positive";
    return command;
  }

  command.stage_position_m =
      stage_position_for_zone(*selection.target_zone, layout);

  if (command.stage_position_m <= input.position_along_conveyor_m) {
    command.status = DecisionStatus::invalid_input;
    command.reason = "item is already past the target zone";
    return command;
  }

  const double time_to_stage_s =
      (command.stage_position_m - input.position_along_conveyor_m) /
      input.belt_speed_mps;
  const double actuation_lead_s =
      timing.actuator_latency_s +
      timing.angle_settle_time_s +
      timing.safety_margin_s;

  command.predicted_arrival_time_s = input.observed_at_s + time_to_stage_s;
  command.command_time_s = command.predicted_arrival_time_s - actuation_lead_s;
  command.slack_time_s =
      command.command_time_s - command.decision_ready_time_s;

  if (command.slack_time_s < 0.0) {
    command.status = DecisionStatus::late_decision;
    command.reason = "decision is ready too late for the requested stage";
    command.command_time_s = command.decision_ready_time_s;
  }

  return command;
}

}  // namespace robozon::backend

