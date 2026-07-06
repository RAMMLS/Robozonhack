param(
  [string]$Workspace = "ros2_ws"
)

$ErrorActionPreference = "Stop"
$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$ws = Join-Path $repo $Workspace

if (-not (Get-Command colcon -ErrorAction SilentlyContinue)) {
  Write-Output "colcon is not available in this PowerShell."
  Write-Output "Run scripts\ros2_env_check.ps1 to see whether ROS 2 is installed but not sourced."
  throw "Source your ROS 2 environment before running this script."
}

Push-Location $ws
try {
  colcon build --symlink-install --packages-select robozon_conveyor_sim
}
finally {
  Pop-Location
}
