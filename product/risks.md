# Risks

- Gazebo Sim now validates contact physics for rotating rollers and rigid-body
  items, but friction, damping, item mass and contact solver parameters still
  need calibration against a real prototype.
- The Gazebo physics stand now has commanded C/D/B steerable roller zones and
  powered divert chutes. The current demo controller pre-commands the zones;
  automatic item tracking and per-item switching is the next control layer.
- RViz MarkerArray remains useful for timing and routing logic, but it is not
  the contact-physics source of truth.
- Mesh markers for large STL files can reduce visualization FPS. Cube markers
  remain the default for stable 60 Hz observation.
- Classification uses catalog metadata, not computer vision inference. This is
  enough for routing-theory checks, but CV integration remains separate work.
- ROS 2 must be installed and sourced on the review machine for launch testing.
