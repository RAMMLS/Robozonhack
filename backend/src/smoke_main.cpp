#include "backend/router.hpp"
#include "backend/scheduler.hpp"

#include <iostream>

int main() {
  using namespace robozon::backend;

  const RoutingPolicy policy {};
  const StageLayout layout {};
  const TimingParameters timing {
      .actuator_latency_s = 0.08,
      .angle_settle_time_s = 0.12,
      .safety_margin_s = 0.05,
  };

  const DetectionInput input {
      .item_id = "sample-bottle",
      .run_id = "smoke-001",
      .observed_at_s = 12.0,
      .position_along_conveyor_m = 0.35,
      .belt_speed_mps = 1.0,
      .inference_latency_s = 0.18,
      .confidence = 0.93,
      .dimensions_mm = {80.0, 80.0, 220.0},
      .has_round_section = true,
  };

  const RouteSelection selection = select_target_zone(input, policy);
  const ScheduledCommand command =
      schedule_command(input, selection, layout, timing);

  std::cout << "item_id=" << command.item_id << '\n';
  std::cout << "run_id=" << command.run_id << '\n';
  std::cout << "status=" << to_string(command.status) << '\n';

  if (command.target_zone.has_value()) {
    std::cout << "target_zone=" << to_string(*command.target_zone) << '\n';
  } else {
    std::cout << "target_zone=<none>\n";
  }

  std::cout << "decision_ready_time_s=" << command.decision_ready_time_s << '\n';
  std::cout << "predicted_arrival_time_s=" << command.predicted_arrival_time_s
            << '\n';
  std::cout << "command_time_s=" << command.command_time_s << '\n';
  std::cout << "slack_time_s=" << command.slack_time_s << '\n';
  std::cout << "reason=" << command.reason << '\n';

  return 0;
}

