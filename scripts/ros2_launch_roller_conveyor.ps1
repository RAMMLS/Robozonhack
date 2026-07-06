param(
  [switch]$NoRviz
)

$ErrorActionPreference = "Stop"
$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$ws = Join-Path $repo "ros2_ws"
$setup = Join-Path $ws "install\setup.ps1"

if (-not (Test-Path -LiteralPath $setup)) {
  throw "ROS 2 workspace is not built. Run scripts/ros2_build.ps1 first."
}

. $setup
$rvizValue = if ($NoRviz) { "false" } else { "true" }
ros2 launch robozon_conveyor_sim roller_conveyor.launch.py rviz:=$rvizValue
