# Robozonhack: ROS 2 45-Degree Roller Conveyor

The active idea is a ROS 2 + Gazebo simulation stand for one long roller
conveyor with three sequential filtering stages. The Gazebo stand is the
physics source of truth: rollers are collision cylinders with revolute joints
and motor velocity, and items are rigid bodies moved by contact friction.

Stages:

- Stage 1, route `C`: wrong-dimension items.
- Stage 2, route `D`: round-section items.
- Stage 3, route `B`: sortable items for the main sorter.

The goal is not a pretty picture. The goal is a repeatable model for checking
timing and routing theories: belt speed, item rate, classification latency,
actuator latency, jam risk, missed filters and cycle time.

## Main Artifacts

`ros2_ws/src/robozon_conveyor_sim`

- `worlds/roller_conveyor_physics.sdf` is the real Gazebo physics stand.
  It has motorized roller collision bodies on a 90-degree arc, rigid-body
  test items, inertial properties, contact parameters, friction, side rails, an
  entry guard, transfer plates and three C/D/B divert chutes.
- `roller_conveyor_physics.launch.py` starts Gazebo Sim through `ros_gz_sim`.
- `divert_demo_controller` commands the Gazebo steering topics for the C/D/B
  physics demo.
- RViz logic stand with a URDF/Xacro conveyor and 36 long rollers.
- Every roller has two ROS joints: steering around Z and spinning around its
  own axis.
- The RViz simulation node publishes 72 roller joint positions at the
  configured tick rate for fast algorithm inspection.
- RViz MarkerArray shows items, filter stages, sensors, labels, metrics and
  route events.
- Item movement is collision-aware: each object has an oriented footprint on
  the roller deck, a configurable safety gap and queueing before occupied
  filter stages.
- A deterministic Python core can be tested without ROS 2.
- The supplied STL object set is imported into the ROS 2 package and described
  in `config/object_catalog.yaml`.

## Gazebo Physics Run

Docker launch from the repository root:

```powershell
docker compose up -d --build
docker compose logs -f ros2
```

By default this starts Gazebo GUI inside a virtual display. Open it in the
browser:

```powershell
start "http://localhost:8080/"
```

Direct noVNC URL if the browser does not redirect:
`http://localhost:8080/vnc.html?autoconnect=true&resize=scale`

For headless physics only:

```powershell
$env:ROBOZON_GUI="false"
docker compose up -d --build
```

Stop the container with:

```powershell
docker compose down
```

On this Windows machine, the prepared WSL2 Ubuntu path is:

```powershell
scripts\wsl_ros2_build.ps1
scripts\wsl_ros2_launch_physics_conveyor.ps1
```

Headless physics verification:

```powershell
scripts\wsl_ros2_launch_physics_conveyor.ps1 -Headless
```

Native ROS 2 launch:

```bash
ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py gui:=true
```

## RViz Logic Run

In a sourced ROS 2 environment:

```powershell
scripts\ros2_env_check.ps1
scripts\ros2_build.ps1
scripts\ros2_launch_roller_conveyor.ps1
```

For the fast RViz stand on this Windows machine:

```powershell
scripts\wsl_ros2_build.ps1
scripts\wsl_ros2_launch_roller_conveyor.ps1
```

For real STL item meshes in RViz:

```powershell
scripts\wsl_ros2_launch_roller_conveyor.ps1 -UseMeshMarkers -BeltSpeed 0.5 -SpawnRate 72 -SafetyGap 0.08
```

Launch arguments for experiments:

```powershell
ros2 launch robozon_conveyor_sim roller_conveyor.launch.py `
  belt_speed_mps:=0.55 `
  spawn_rate_per_min:=45 `
  tick_hz:=60 `
  filter_angle_deg:=45 `
  safety_gap_m:=0.08 `
  stage_clearance_m:=0.12 `
  use_mesh_markers:=false
```

## Core Tests

```powershell
cd ros2_ws\src\robozon_conveyor_sim
python -m pytest -q
```

Parameter sweep:

```powershell
scripts\run_parameter_sweep.ps1 -Speeds "0.35,0.45,0.55" -Rates "18,24,36,48"
```

The CSV output is written to `simulation/results/parameter_sweep.csv`.

## Classification Priority

1. Check dimensions against `10x10x2 mm` minimum.
2. Check dimensions against `450x320x320 mm` maximum.
3. If dimensions fail, route to `C`.
4. If dimensions pass and the object has a round section, route to `D`.
5. Otherwise route to `B`.

## Theory Checks

- Does the item reach the target filter stage before the decision is ready?
- How quickly must the long rollers steer to reach 45 degrees in time?
- What belt speed and item rate keep missed filters near zero?
- How do dense streams affect jam count and average cycle time?
- Does the supplied STL catalog produce the expected B/C/D distribution?
