$ErrorActionPreference = "Stop"

$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$ws = Join-Path $repo "ros2_ws"
$resolved = (Resolve-Path -LiteralPath $ws).Path
if ($resolved -notmatch '^([A-Za-z]):\\(.+)$') {
  throw "Cannot convert path to WSL form: $resolved"
}
$drive = $Matches[1].ToLowerInvariant()
$tail = $Matches[2] -replace '\\', '/'
$wslWs = "/mnt/$drive/$tail"

wsl -d Ubuntu -- bash -lc "set +u; source /opt/ros/jazzy/setup.bash; cd '$wslWs'; colcon build --symlink-install --packages-select robozon_conveyor_sim"
