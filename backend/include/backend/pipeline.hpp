#pragma once

#include "backend/backend_response.hpp"
#include "backend/types.hpp"

#include <string_view>

namespace robozon::backend {

[[nodiscard]] BackendResponse process_prediction_json(
    std::string_view json_text,
    const RoutingPolicy& policy,
    const StageLayout& layout,
    const TimingParameters& timing);

}  // namespace robozon::backend
