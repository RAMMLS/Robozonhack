#include "backend/input_adapter.hpp"

namespace robozon::backend {

std::optional<TargetZone> parse_target_zone(std::string_view value) {
  if (value == "B" || value == "b") {
    return TargetZone::b_main_sorter;
  }
  if (value == "C" || value == "c") {
    return TargetZone::c_oversize;
  }
  if (value == "D" || value == "d") {
    return TargetZone::d_repack;
  }
  return std::nullopt;
}

DetectionInput detection_input_from_payload(const CvPredictionPayload& payload) {
  DetectionInput input {};
  input.item_id = payload.item_id;
  input.run_id = payload.run_id;
  input.observed_at_s = payload.observed_at_s;
  input.position_along_conveyor_m = payload.position_along_conveyor_m;
  input.belt_speed_mps = payload.belt_speed_mps;
  input.inference_latency_s = payload.inference_latency_s;
  input.confidence = payload.confidence;
  input.predicted_route = payload.route;

  if (payload.dimensions_mm.has_value()) {
    input.dimensions_mm = *payload.dimensions_mm;
  }

  if (payload.has_round_section.has_value()) {
    input.has_round_section = *payload.has_round_section;
  }

  return input;
}

}  // namespace robozon::backend
