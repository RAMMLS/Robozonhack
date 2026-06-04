# ROS 2 Jazzy Setup

## Docker

```powershell
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm ros2
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Launch Without Gazebo

```bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=false
```

## Headless Gazebo

Use this mode on Windows/Docker when GUI forwarding is not configured:

```bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=true
```

From Windows PowerShell:

```powershell
.\scripts\ros2_launch_gazebo_headless.ps1
```

## Interactive Gazebo GUI From WSL2

Use this if you run Docker commands from WSL2 Ubuntu with WSLg:

```bash
docker compose -f docker/compose.yaml -f docker/compose.gui.yaml run --rm ros2
```

Then:

```bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=false
```

## Interactive Gazebo GUI From Windows PowerShell

Plain Windows PowerShell has no Linux display socket. If you run `gazebo_headless:=false` without an X server, Gazebo fails with `qt.qpa.xcb: could not connect to display`.

### Option A: noVNC in Docker

This does not require WSLg, VcXsrv or X410. Docker starts a virtual Linux display and exposes it through your browser:

```powershell
.\scripts\ros2_launch_gazebo_vnc.ps1
```

Then open:

```text
http://localhost:6080/vnc.html?autoconnect=true&resize=scale
```

Stop the simulation with `Ctrl+C` in the PowerShell terminal.

### Option B: External X Server

To use GUI from PowerShell:

1. Install and start an X server for Windows, for example VcXsrv or X410.
2. For VcXsrv use: `Multiple windows`, `Display 0`, and `Disable access control`.
3. Start the ROS 2 GUI container:

```powershell
.\scripts\ros2_gui_shell_windows.ps1
```

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=false
```

## Box Smoke Test

```bash
bash scripts/gazebo_spawn_box_smoke.sh
```
