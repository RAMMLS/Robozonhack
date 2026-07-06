# ROS 2 Jazzy Setup

This runbook is for the current package:

`ros2_ws/src/robozon_conveyor_sim`

## Environment

Install and source ROS 2 Jazzy with these runtime dependencies:

- `rclpy`
- `ros_gz_sim`
- `robot_state_publisher`
- `rviz2`
- `xacro`
- `visualization_msgs`
- `sensor_msgs`
- `std_msgs`

On Linux:

```bash
source /opt/ros/jazzy/setup.bash
```

On Windows with a ROS 2 PowerShell environment, source the matching ROS 2
setup script before building.

## Build

```bash
cd ros2_ws
colcon build --symlink-install --packages-select robozon_conveyor_sim
source install/setup.bash
```

PowerShell helper:

```powershell
scripts\ros2_build.ps1
```

## Launch Gazebo Physics Simulation

This is the real contact-physics stand. Items move only because Gazebo resolves
contact against rotating roller collision bodies.

The current physics world is a 90-degree arc conveyor with steerable C/D/B
divert zones. Each active zone has revolute steering joints, spinning roller
joints, transfer plates and a physical side chute with powered capture rollers.
The checked physics step is `2 ms`; larger steps were faster but less reliable
for small round items under sustained contact pressure.

```bash
ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py gui:=true
```

The launch starts `divert_demo_controller` by default. Disable the pre-commanded
demo steering with:

```bash
ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py gui:=true demo_diverters:=false
```

Headless:

```bash
ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py gui:=false
```

PowerShell helper for the prepared WSL2 environment:

```powershell
scripts\wsl_ros2_launch_physics_conveyor.ps1
scripts\wsl_ros2_launch_physics_conveyor.ps1 -Headless
```

## Launch RViz Simulation

This is the fast logic and metrics stand, not the contact-physics source of
truth.

```bash
ros2 launch robozon_conveyor_sim roller_conveyor.launch.py
```

PowerShell helper:

```powershell
scripts\ros2_launch_roller_conveyor.ps1
```

## Headless Run

Use this when you only need topics and JSON metrics:

```bash
ros2 launch robozon_conveyor_sim roller_conveyor.launch.py rviz:=false
```

## Experiment Arguments

```bash
ros2 launch robozon_conveyor_sim roller_conveyor.launch.py \
  belt_speed_mps:=0.55 \
  spawn_rate_per_min:=45 \
  tick_hz:=60 \
  filter_angle_deg:=45 \
  safety_gap_m:=0.08 \
  stage_clearance_m:=0.12 \
  use_mesh_markers:=false
```

## Inspect Topics

```bash
ros2 topic echo /robozon/conveyor/metrics
ros2 topic echo /robozon/conveyor/events
ros2 topic hz /joint_states
```

Expected `/joint_states` rate is close to the configured `tick_hz`. The message
contains both steering and spin joints for every long roller.

## WSL Launch With Meshes

On the prepared Windows + WSL2 setup:

```powershell
scripts\wsl_ros2_build.ps1
scripts\wsl_ros2_launch_roller_conveyor.ps1 -UseMeshMarkers -BeltSpeed 0.5 -SpawnRate 72 -SafetyGap 0.08 -StageClearance 0.12
```

RViz should show `footprint_envelopes` under each item. Those rectangles are
the collision-aware deck envelopes used by the simulator before every movement
step.

## Inspect Gazebo Physics

```bash
gz topic -e -t /world/roller_conveyor_physics/stats -n 1
gz topic -e -t /world/roller_conveyor_physics/pose/info -n 1
gz topic -e -t /world/roller_conveyor_physics/model/roller_conveyor_physics/joint_state -n 1
```

Expected signs of real physics:

- Roller spin joints report nonzero velocity, about `15.625 rad/s` for
  `0.5 m/s` surface speed and `32 mm` roller radius.
- Dynamic item poses change in `/world/roller_conveyor_physics/pose/info`
  without the Python kinematic node running.
- Dynamic items remain supported by the dense roller pitch and are contained by
- the side rails, transfer plates and C/D/B divert chutes during observation
  runs.
