$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot

Write-Host "Starting ROS 2 container for Windows GUI forwarding..."
Write-Host "Before using this, start an X server on Windows, for example VcXsrv or X410."
Write-Host "VcXsrv settings: Multiple windows, Display 0, Disable access control."
Write-Host ""
Write-Host "Inside the container run:"
Write-Host "  source /opt/ros/jazzy/setup.bash"
Write-Host "  cd /workspace/ros2_ws"
Write-Host "  colcon build --symlink-install"
Write-Host "  source install/setup.bash"
Write-Host "  ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=false"
Write-Host ""

docker compose -f "$Root\docker\compose.yaml" -f "$Root\docker\compose.gui-windows.yaml" run --rm ros2

