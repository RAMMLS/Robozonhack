#include "backend/router.hpp"

#include <algorithm>
#include <array>

namespace robozon::backend {

namespace {

bool is_below_minimum(const DimensionsMm& dims, const DimensionsMm& minimum) {
  return dims.x < minimum.x || dims.y < minimum.y || dims.z < minimum.z;
}

bool is_above_maximum(const DimensionsMm& dims, const DimensionsMm& maximum) {
  return dims.x > maximum.x || dims.y > maximum.y || dims.z > maximum.z;
}

bool has_positive_dimensions(const DimensionsMm& dims) {
  return dims.x > 0.0 && dims.y > 0.0 && dims.z > 0.0;
}

}  // namespace

const char* to_string(ClassificationResult value) {
  switch (value) {
    case ClassificationResult::sortable:
      return "sortable";
    case ClassificationResult::oversize:
      return "oversize";
    case ClassificationResult::repack_required:
      return "repack_required";
  }
  return "unknown";
}

const char* to_string(TargetZone value) {
  switch (value) {
    case TargetZone::b_main_sorter:
      return "B";
    case TargetZone::c_oversize:
      return "C";
    case TargetZone::d_repack:
      return "D";
  }
  return "?";
}

const char* to_string(DecisionStatus value) {
  switch (value) {
    case DecisionStatus::ok:
      return "ok";
    case DecisionStatus::low_confidence:
      return "low_confidence";
    case DecisionStatus::missing_route_data:
      return "missing_route_data";
    case DecisionStatus::late_decision:
      return "late_decision";
    case DecisionStatus::invalid_input:
      return "invalid_input";
  }
  return "unknown";
}

ClassificationResult classify_by_pdf_rules(
    const DimensionsMm& dimensions_mm,
    bool has_round_section,
    const RoutingPolicy& policy) {
  if (is_below_minimum(dimensions_mm, policy.min_sorter_dims_mm) ||
      is_above_maximum(dimensions_mm, policy.max_sorter_dims_mm)) {
    return ClassificationResult::oversize;
  }

  if (has_round_section) {
    return ClassificationResult::repack_required;
  }

  return ClassificationResult::sortable;
}

std::optional<TargetZone> route_from_classification(
    ClassificationResult result) {
  switch (result) {
    case ClassificationResult::sortable:
      return TargetZone::b_main_sorter;
    case ClassificationResult::oversize:
      return TargetZone::c_oversize;
    case ClassificationResult::repack_required:
      return TargetZone::d_repack;
  }

  return std::nullopt;
}

RouteSelection select_target_zone(
    const DetectionInput& input,
    const RoutingPolicy& policy) {
  RouteSelection selection {};
  selection.item_id = input.item_id;
  selection.run_id = input.run_id;
  selection.decision_ready_time_s =
      input.observed_at_s + input.inference_latency_s;

  if (input.confidence < policy.min_confidence) {
    selection.status = DecisionStatus::low_confidence;
    selection.reason = "confidence below backend threshold";
    return selection;
  }

  if (input.predicted_route.has_value()) {
    selection.target_zone = input.predicted_route;
    selection.status = DecisionStatus::ok;
    selection.reason = "route selected from CV predicted_route";
    return selection;
  }

  if (input.classification_result.has_value()) {
    selection.target_zone =
        route_from_classification(*input.classification_result);
    selection.status = DecisionStatus::ok;
    selection.reason = "route selected from classification_result";
    return selection;
  }

  if (!has_positive_dimensions(input.dimensions_mm)) {
    selection.status = DecisionStatus::missing_route_data;
    selection.reason =
        "missing predicted_route, classification_result and valid dimensions";
    return selection;
  }

  const ClassificationResult derived = classify_by_pdf_rules(
      input.dimensions_mm,
      input.has_round_section,
      policy);
  selection.target_zone = route_from_classification(derived);
  selection.status = DecisionStatus::ok;
  selection.reason = "route derived from PDF rules";
  return selection;
}

}  // namespace robozon::backend
