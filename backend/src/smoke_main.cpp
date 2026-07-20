#include "backend/json_codec.hpp"
#include "backend/pipeline.hpp"

#include <iostream>

int main() {
  using namespace robozon::backend;

  const RoutingPolicy policy {};
  const StageLayout layout {};
  const TimingParameters timing {
      .actuator_latency_s = 0.08,
      .angle_settle_time_s = 0.12,
      .safety_margin_s = 0.05,
  };

  const std::string_view json_input = R"json(
{
  "item_id": "sample-bottle",
  "run_id": "smoke-001",
  "observed_at_s": 12.0,
  "position_along_conveyor_m": 0.35,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.18,
  "confidence": 0.93,
  "route": "D",
  "dimensions_mm": {
    "x": 80.0,
    "y": 80.0,
    "z": 220.0
  },
  "has_round_section": true
}
)json";

  const BackendResponse response =
      process_prediction_json(json_input, policy, layout, timing);

  std::cout << to_json(response) << '\n';

  return 0;
}
