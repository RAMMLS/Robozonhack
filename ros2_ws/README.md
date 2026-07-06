# ROS 2 Workspace

Active package:

`src/robozon_conveyor_sim`

## Build

```powershell
colcon build --symlink-install --packages-select robozon_conveyor_sim
```

Then source the workspace:

```powershell
.\install\setup.ps1
```

## Launch

```powershell
ros2 launch robozon_conveyor_sim roller_conveyor.launch.py
```

Useful launch arguments:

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

## Test Core

```powershell
cd src\robozon_conveyor_sim
python -m pytest -q
```
