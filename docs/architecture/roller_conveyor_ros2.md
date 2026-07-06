# ROS 2 Roller Conveyor Architecture

## Purpose

The conveyor simulation is a repeatable ROS 2 stand for checking Track 3
engineering hypotheses. It focuses on one detailed conveyor with long rollers
that steer to 45 degrees in three sequential filtering stages.

## Layers

- `core.py` contains deterministic kinematics, classification and metrics.
- `conveyor_sim_node.py` wraps the core in ROS 2 publishers.
- `roller_conveyor.urdf.xacro` defines the visible conveyor, 36 steering joints
  and 36 spin joints.
- `roller_conveyor.launch.py` starts `robot_state_publisher`, the simulation
  node and RViz.

## Data Flow

1. The simulator spawns objects from `object_catalog.yaml`.
2. Each item moves on the conveyor at `belt_speed_mps`.
3. The scanner gate classifies the item using task rules.
4. The decision becomes available after `decision_latency_s`.
5. The target filter stage applies the route after `actuator_latency_s`.
6. That stage steers its long rollers to `+/-45 deg`.
7. Before each movement step, the simulator checks the next oriented object
   footprint against other active footprints plus `safety_gap_m`.
8. If a filter stage is occupied, following items queue before its reserved
   zone using `stage_clearance_m`.
9. The item receives a lateral velocity component and exits through route B,
   C or D.
10. Metrics and events are published as JSON for analysis.

## ROS Topics

- `/joint_states` - every roller steering and spin joint angle.
- `/robozon/conveyor/markers` - RViz scene markers.
- `/robozon/conveyor/state` - full JSON snapshot.
- `/robozon/conveyor/metrics` - compact JSON metrics.
- `/robozon/conveyor/events` - event stream.

## Collision-Aware Kinematics

This is still a deterministic RViz model, not a force-level physics engine, but
items are no longer allowed to pass through one another. Each item uses the two
largest catalog dimensions as its deck footprint, rotated by the current item
yaw. The same inflated footprint is drawn in RViz under the
`footprint_envelopes` marker namespace.

Dense-flow failure modes are reported through:

- `collision_preventions` - a movement step was stopped before two footprints
  intersected.
- `stage_waits` - an item queued before an occupied filter stage.
- `jam_count` - total flow stops caused by footprint constraints.

## Why RViz First

RViz gives deterministic, lightweight 60 Hz observation of the theory model:
all rollers rotate, all items move, and metrics are easy to inspect. Gazebo can
be added later for contact physics, but it is not required to test timing,
classification priority, route distribution or dense-flow failure modes.
