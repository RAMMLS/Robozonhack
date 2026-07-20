#include "backend/pipeline.hpp"

#include "backend/input_adapter.hpp"
#include "backend/json_codec.hpp"
#include "backend/router.hpp"
#include "backend/scheduler.hpp"

namespace robozon::backend {

BackendResponse process_prediction_json(
    std::string_view json_text,
    const RoutingPolicy& policy,
    const StageLayout& layout,
    const TimingParameters& timing) {
  const CvPayloadParseResult parsed = parse_cv_prediction_json(json_text);
  if (!parsed.payload.has_value()) {
    return invalid_backend_response(parsed.error);
  }

  const DetectionInput input = detection_input_from_payload(*parsed.payload);
  const RouteSelection selection = select_target_zone(input, policy);
  const ScheduledCommand command =
      schedule_command(input, selection, layout, timing);
  return make_backend_response(*parsed.payload, command);
}

}  // namespace robozon::backend
