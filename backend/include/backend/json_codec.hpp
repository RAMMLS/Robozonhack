#pragma once

#include "backend/backend_response.hpp"
#include "backend/cv_payload.hpp"

#include <optional>
#include <string>
#include <string_view>

namespace robozon::backend {

struct CvPayloadParseResult {
  std::optional<CvPredictionPayload> payload;
  std::string error;
};

[[nodiscard]] CvPayloadParseResult parse_cv_prediction_json(
    std::string_view json_text);

[[nodiscard]] std::string to_json(const BackendResponse& response);

}  // namespace robozon::backend
