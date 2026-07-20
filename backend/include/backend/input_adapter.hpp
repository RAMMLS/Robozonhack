#pragma once

#include "backend/cv_payload.hpp"

#include <optional>
#include <string_view>

namespace robozon::backend {

[[nodiscard]] std::optional<TargetZone> parse_target_zone(std::string_view value);

[[nodiscard]] DetectionInput detection_input_from_payload(
    const CvPredictionPayload& payload);

}  // namespace robozon::backend
