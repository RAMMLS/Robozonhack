#pragma once

#include "backend/types.hpp"

#include <optional>
#include <string>

namespace robozon::backend {

struct CvPredictionPayload {
  std::string item_id;
  std::string run_id;
  double observed_at_s {0.0};
  double position_along_conveyor_m {0.0};
  double belt_speed_mps {1.0};
  double inference_latency_s {0.0};
  double confidence {1.0};
  std::optional<TargetZone> route;
  std::optional<DimensionsMm> dimensions_mm;
  std::optional<bool> has_round_section;
};

}  // namespace robozon::backend
