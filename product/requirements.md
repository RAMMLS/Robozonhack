# Requirements

## Scope

- Active deliverable: ROS 2 + Gazebo simulation stand for one detailed roller conveyor.
- Visualization target: Gazebo for contact physics; RViz remains the fast logic
  and metrics view.
- Simulation target rate: 60 Hz for conveyor state, roller joint states, moving
  items, sensors and metrics.
- The model must support repeatable experiments, not only visual playback.

## Conveyor Model

- One arc conveyor with three sequential filtering stages.
- Conveyor width: 500 mm.
- Conveyor height: 700 mm.
- Default simulated length: 4200 mm.
- Gazebo physics stand uses long main rollers plus powered capture rollers in
  each C/D/B divert chute.
- RViz logic roller count: 36 long rollers.
- Every Gazebo physics roller has a revolute spin joint and collision geometry.
- Every RViz logic roller has a steering joint and a spin joint.
- Target filter angle: 45 degrees.
- Every roller spin angle is updated from belt speed and roller diameter.
- Every filter-stage steering angle is driven by the target item type.
- Every item moves independently and keeps its id, dimensions, route and timing.
- The Gazebo physics stand must keep roller cylinders from intersecting and
  must contain test items with physical side rails, transfer plates and
  divert-chute collisions.

## Filter Stages

- Stage 1 routes wrong-dimension items to C.
- Stage 2 routes round-section items to D.
- Stage 3 routes sortable items to B.
- Non-target items pass through a stage while its rollers stay straight.

## Classification

- Minimum accepted dimensions: 10x10x2 mm.
- Maximum accepted dimensions: 450x320x320 mm.
- Dimension rule has priority over shape rule.
- Round-section objects that pass the dimension rule go to route D.
- Wrong-dimension objects go to route C.
- Sortable objects go to route B.

## ROS 2 Interfaces

- `/joint_states` publishes all roller steering and spin joint positions.
- `/robozon/conveyor/markers` publishes the RViz scene.
- `/robozon/conveyor/state` publishes JSON state snapshots.
- `/robozon/conveyor/metrics` publishes JSON metrics.
- `/robozon/conveyor/events` publishes scan, decision, actuator, exit and jam
  events.

## Theory Checks

- Belt speed sweep.
- Item rate sweep.
- Classification latency sensitivity.
- Actuator latency sensitivity.
- Jam detection under dense flow.
- B/C/D route distribution on the supplied STL catalog.
