$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
$OutputDir = Join-Path $Root "simulation\results"
$OutputPath = Join-Path $OutputDir "gazebo_vnc_screenshot.png"

New-Item -ItemType Directory -Force -Path $OutputDir | Out-Null

$containerId = docker compose -f "$Root\docker\compose.yaml" -f "$Root\docker\compose.vnc.yaml" ps -q ros2
if (-not $containerId) {
    throw "ROS2/noVNC container is not running. Start it with .\scripts\ros2_launch_gazebo_vnc.ps1"
}

docker exec $containerId bash -lc "DISPLAY=:1 scrot /workspace/simulation/results/gazebo_vnc_screenshot.png"

Write-Host "Saved screenshot:"
Write-Host "  $OutputPath"
