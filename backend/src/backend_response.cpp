#include "backend/backend_response.hpp"

#include <utility>

namespace robozon::backend {

BackendResponse make_backend_response(
    const CvPredictionPayload& payload,
    const ScheduledCommand& command) {
  BackendResponse response {};
  response.item_id = command.item_id;
  response.run_id = command.run_id;
  response.confidence = payload.confidence;
  response.requested_route = payload.route;
  response.target_zone = command.target_zone;
  response.status = command.status;
  response.reason = command.reason;
  response.observed_at_s = payload.observed_at_s;
  response.decision_ready_time_s = command.decision_ready_time_s;
  response.stage_position_m = command.stage_position_m;
  response.predicted_arrival_time_s = command.predicted_arrival_time_s;
  response.command_time_s = command.command_time_s;
  response.slack_time_s = command.slack_time_s;
  return response;
}

BackendResponse invalid_backend_response(std::string reason) {
  BackendResponse response {};
  response.status = DecisionStatus::invalid_input;
  response.reason = std::move(reason);
  return response;
}

}  // namespace robozon::backend
