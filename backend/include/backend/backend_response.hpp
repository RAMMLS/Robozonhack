#pragma once

#include "backend/cv_payload.hpp"
#include "backend/types.hpp"

#include <string>

namespace robozon::backend {

struct BackendResponse {
  std::string item_id;
  std::string run_id;
  double confidence {0.0};
  std::optional<TargetZone> requested_route;
  std::optional<TargetZone> target_zone;
  DecisionStatus status {DecisionStatus::invalid_input};
  std::string reason;
  double observed_at_s {0.0};
  double decision_ready_time_s {0.0};
  double stage_position_m {0.0};
  double predicted_arrival_time_s {0.0};
  double command_time_s {0.0};
  double slack_time_s {0.0};
};

[[nodiscard]] BackendResponse make_backend_response(
    const CvPredictionPayload& payload,
    const ScheduledCommand& command);

[[nodiscard]] BackendResponse invalid_backend_response(std::string reason);

}  // namespace robozon::backend
