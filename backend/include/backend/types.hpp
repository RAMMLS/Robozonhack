#pragma once

#include <optional>
#include <string>

namespace robozon::backend {

enum class ClassificationResult {
  sortable,
  oversize,
  repack_required,
};

enum class TargetZone {
  b_main_sorter,
  c_oversize,
  d_repack,
};

enum class DecisionStatus {
  ok,
  low_confidence,
  missing_route_data,
  late_decision,
  invalid_input,
};

struct DimensionsMm {
  double x {0.0};
  double y {0.0};
  double z {0.0};
};

struct DetectionInput {
  std::string item_id;
  std::string run_id;
  double observed_at_s {0.0};
  double position_along_conveyor_m {0.0};
  double belt_speed_mps {1.0};
  double inference_latency_s {0.0};
  double confidence {1.0};
  DimensionsMm dimensions_mm {};
  bool has_round_section {false};
  std::optional<ClassificationResult> classification_result;
  std::optional<TargetZone> predicted_route;
};

struct RoutingPolicy {
  double min_confidence {0.60};
  DimensionsMm min_sorter_dims_mm {10.0, 10.0, 10.0};
  DimensionsMm max_sorter_dims_mm {450.0, 320.0, 320.0};
};

struct RouteSelection {
  std::string item_id;
  std::string run_id;
  std::optional<TargetZone> target_zone;
  DecisionStatus status {DecisionStatus::missing_route_data};
  std::string reason;
  double decision_ready_time_s {0.0};
};

struct StageLayout {
  double zone_b_position_m {2.20};
  double zone_c_position_m {1.20};
  double zone_d_position_m {1.70};
};

struct TimingParameters {
  double actuator_latency_s {0.10};
  double angle_settle_time_s {0.10};
  double safety_margin_s {0.05};
};

struct ScheduledCommand {
  std::string item_id;
  std::string run_id;
  std::optional<TargetZone> target_zone;
  DecisionStatus status {DecisionStatus::missing_route_data};
  std::string reason;
  double decision_ready_time_s {0.0};
  double stage_position_m {0.0};
  double predicted_arrival_time_s {0.0};
  double command_time_s {0.0};
  double slack_time_s {0.0};
};

[[nodiscard]] const char* to_string(ClassificationResult value);
[[nodiscard]] const char* to_string(TargetZone value);
[[nodiscard]] const char* to_string(DecisionStatus value);

}  // namespace robozon::backend
