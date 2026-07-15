# Integration Contract

This file fixes the first payload contract between CV and the C++ backend.

Current build-time dependencies:

- `cmake >= 3.21`
- `gcc`, `clang`, or another compiler with `C++20` support

Runtime dependencies in the first skeleton:

- none outside the standard library

Why the first step stays dependency-light:

- the routing core can be tested without ROS 2, Gazebo, gRPC, or hardware
- the team can iterate on decision logic before freezing transport and adapter
  details
- the `controller_sink` interface leaves a clean place for later ROS 2 or MCU
  integration

Inbound payload fields expected by the current core:

- `item_id`
- `run_id`
- `observed_at_s`
- `position_along_conveyor_m`
- `belt_speed_mps`
- `inference_latency_s`
- `confidence`
- `dimensions_mm.x`
- `dimensions_mm.y`
- `dimensions_mm.z`
- `has_round_section`
- `classification_result` as one of:
  `sortable | oversize | repack_required`
- optional `route_hint` as one of:
  `B | C | D`

Decision rules already encoded in the first version:

- confidence below the policy threshold blocks routing
- oversize dimensions go to `C`
- in-range round-section items go to `D`
- the remaining sortable flow goes to `B`
- timing is converted into a scheduled actuator command with slack tracking

Planned next adapters:

- a thin translator from ROS 2 messages into `DetectionInput`
- a sink implementation for simulation control commands
- structured logging for `late_decision`, `missed_filter`, and route split
