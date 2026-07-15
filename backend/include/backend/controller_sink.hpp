#pragma once

#include "backend/types.hpp"

namespace robozon::backend {

class ControllerSink {
 public:
  virtual ~ControllerSink() = default;
  virtual void send(const ScheduledCommand& command) = 0;
};

}  // namespace robozon::backend

