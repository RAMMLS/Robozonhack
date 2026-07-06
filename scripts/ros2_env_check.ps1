$ErrorActionPreference = "Stop"

Write-Output "Checking ROS 2 commands in PATH..."
$commands = @("ros2", "colcon", "rviz2", "xacro")
foreach ($command in $commands) {
  $found = Get-Command $command -ErrorAction SilentlyContinue
  if ($found) {
    Write-Output ("OK  {0,-8} {1}" -f $command, $found.Source)
  } else {
    Write-Output ("MISS {0,-8} not found in PATH" -f $command)
  }
}

Write-Output ""
Write-Output "Searching common Windows ROS 2 setup locations..."
$patterns = @(
  "C:\dev\ros2*\local_setup.ps1",
  "C:\opt\ros\*\local_setup.ps1",
  "C:\ros2*\local_setup.ps1",
  "C:\Program Files\ros2*\local_setup.ps1",
  "$env:USERPROFILE\ros2*\local_setup.ps1"
)

$candidates = @()
foreach ($pattern in $patterns) {
  $candidates += Get-ChildItem -Path $pattern -ErrorAction SilentlyContinue
}

if ($candidates.Count -gt 0) {
  Write-Output "Found possible ROS 2 setup scripts:"
  foreach ($candidate in $candidates) {
    Write-Output ("  . `"{0}`"" -f $candidate.FullName)
  }
  Write-Output ""
  Write-Output "Run one of the setup commands above, then run:"
  Write-Output "  .\scripts\ros2_build.ps1"
  Write-Output "  .\scripts\ros2_launch_roller_conveyor.ps1"
} else {
  Write-Output "No local ROS 2 setup script was found in common locations."
  Write-Output "Install ROS 2 with RViz and colcon, or run the project inside a ROS 2 environment."
}

Write-Output ""
Write-Output "Checking WSL Ubuntu ROS 2..."
$wsl = Get-Command wsl -ErrorAction SilentlyContinue
if ($wsl) {
  wsl -d Ubuntu -- bash -lc "set +u; if [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash; echo ROS2_WSL_OK; command -v ros2; command -v colcon; command -v rviz2; else echo ROS2_WSL_MISSING; fi" 2>$null
  Write-Output ""
  Write-Output "If ROS2_WSL_OK is shown, use:"
  Write-Output "  .\scripts\wsl_ros2_build.ps1"
  Write-Output "  .\scripts\wsl_ros2_launch_roller_conveyor.ps1"
} else {
  Write-Output "WSL command is not available."
}
