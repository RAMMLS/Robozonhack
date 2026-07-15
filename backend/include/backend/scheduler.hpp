#pragma once

#include "backend/types.hpp"

namespace robozon::backend {

[[nodiscard]] double stage_position_for_zone(
    TargetZone zone,
    const StageLayout& layout);

[[nodiscard]] ScheduledCommand schedule_command(
    const DetectionInput& input,
    const RouteSelection& selection,
    const StageLayout& layout,
    const TimingParameters& timing);

}  // namespace robozon::backend

