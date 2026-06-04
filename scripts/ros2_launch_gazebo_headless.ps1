$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
docker compose -f "$Root\docker\compose.yaml" run --rm ros2 bash -lc "source /opt/ros/jazzy/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install && source install/setup.bash && ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=true"

