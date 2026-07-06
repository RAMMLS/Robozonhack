# Acceptance Criteria

- `colcon build --symlink-install --packages-select robozon_conveyor_sim`
  builds the ROS 2 package in a sourced ROS 2 environment.
- `ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py`
  starts the Gazebo contact-physics scene.
- Gazebo shows one 90-degree arc conveyor with steerable C/D/B roller zones,
  transfer plates and physical divert chutes.
- Gazebo joint state topics show nonzero roller spin velocity, and item poses
  move without the Python kinematic node.
- `ros2 launch robozon_conveyor_sim roller_conveyor.launch.py` starts the
  fast logic simulation and RViz scene.
- RViz shows one logic conveyor with 36 long rollers.
- Each roller has visible spin and steering motion through `/joint_states`.
- Three filter stages steer their rollers to 45 degrees for routes C, D and B.
- Boxes and STL-derived objects move along the conveyor as independent items.
- The node publishes `/joint_states` at the configured tick rate.
- The node publishes JSON metrics and events for repeatable analysis.
- Unit tests validate classification, 45-degree stage steering, deterministic
  simulation and asset availability without requiring ROS 2.
- Scenario parameters can be changed without code edits.
