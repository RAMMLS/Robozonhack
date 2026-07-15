#pragma once

#include "backend/types.hpp"

namespace robozon::backend {

[[nodiscard]] ClassificationResult classify_by_pdf_rules(
    const DimensionsMm& dimensions_mm,
    bool has_round_section,
    const RoutingPolicy& policy);

[[nodiscard]] std::optional<TargetZone> route_from_classification(
    ClassificationResult result);

[[nodiscard]] RouteSelection select_target_zone(
    const DetectionInput& input,
    const RoutingPolicy& policy);

}  // namespace robozon::backend

