$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
$UseGazebo = if ($args.Count -gt 0) { $args[0] } else { "false" }
$GazeboHeadless = if ($args.Count -gt 1) { $args[1] } else { "true" }

docker compose -f "$Root\docker\compose.yaml" run --rm ros2 bash -lc "source /opt/ros/jazzy/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install && source install/setup.bash && ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=$UseGazebo gazebo_headless:=$GazeboHeadless"

