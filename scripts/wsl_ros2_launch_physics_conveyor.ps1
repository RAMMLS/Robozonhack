param(
  [switch]$Headless
)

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
$guiValue = if ($Headless) { "false" } else { "true" }

$command = 'set +u; source /opt/ros/jazzy/setup.bash; source "{0}/install/setup.bash"; export DISPLAY="${{DISPLAY:-:0}}"; export WAYLAND_DISPLAY="${{WAYLAND_DISPLAY:-wayland-0}}"; export XDG_RUNTIME_DIR="${{XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}}"; ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py gui:={1}' -f $wslWs, $guiValue

wsl -d Ubuntu -- bash -lc $command
