# ROS 2 Workspace

This workspace contains `robozon_sorter_sim`, a ROS 2 package for an Ozon-like sorter simulation.

## Nodes

| Node | Executable | Purpose |
| --- | --- | --- |
| Item source | `item_source_node` | Generates product flow from the YAML scenario |
| Singulator | `singulator_node` | Converts mixed infeed into single-file flow |
| DWS / OVH scanner | `dws_scanner_node` | Simulates barcode, weight, dimensions and sortability |
| WMS route planner | `wms_route_planner_node` | Assigns route, tote and sorting technology |
| NBS / 3D sorter | `nbs_sorter_node` | Simulates Narrow-Belt Sorter, 3D sorter, overflow and jam-hold |
| Box motion | `box_motion_node` | Moves Ozon-style boxes through the conveyor network |
| Conveyor | `conveyor_node` | Publishes state of the conveyor network |
| Metrics | `metrics_node` | Publishes throughput, overflow, jam and tote metrics |

## Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/sorter/items/infeed` | `std_msgs/String` | Incoming product JSON |
| `/sorter/items/singulated` | `std_msgs/String` | Item after singulator |
| `/sorter/items/scanned` | `std_msgs/String` | Item after DWS/OVH scan |
| `/sorter/items/route_plan` | `std_msgs/String` | WMS/WCS route and tote decision |
| `/sorter/items/routed` | `std_msgs/String` | Final sorter routing decision |
| `/sorter/conveyor/state` | `std_msgs/String` | State of all conveyor lines |
| `/sorter/visual/boxes` | `std_msgs/String` | Moving Ozon-style box positions |
| `/sorter/metrics` | `std_msgs/String` | Simulation metrics |

`/sorter/conveyor/state` publishes `lines[]`: receiving conveyors, merge, trunk, singulator, DWS/OVH, NBS matrix, 3D branch, outbound lanes, manual and overflow.

## Commands

Regenerate modular Gazebo world and preview from the scenario layout:

```bash
python /workspace/scripts/generate_sorter_world.py
python /workspace/scripts/render_scene_preview.py
```

```bash
source /opt/ros/jazzy/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=false
```

Headless Gazebo with moving boxes:

```bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=true
```

Interactive Gazebo GUI:

```bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=false
```

On Windows PowerShell, start an X server first and enter the container with:

```powershell
.\scripts\ros2_gui_shell_windows.ps1
```

Or use Docker noVNC and open Gazebo in your browser:

```powershell
.\scripts\ros2_launch_gazebo_vnc.ps1
```

Without X forwarding, use headless mode:

```powershell
.\scripts\ros2_launch_gazebo_headless.ps1
```

Useful topic checks:

```bash
ros2 topic echo /sorter/items/routed
ros2 topic echo /sorter/visual/boxes
ros2 topic echo /sorter/metrics
```
