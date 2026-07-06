param(
  [switch]$NoRviz,
  [switch]$UseMeshMarkers,
  [double]$BeltSpeed = 0.45,
  [double]$SpawnRate = 24.0,
  [double]$FilterAngle = 45.0,
  [double]$SafetyGap = 0.08,
  [double]$StageClearance = 0.12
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
$rvizValue = if ($NoRviz) { "false" } else { "true" }
$meshValue = if ($UseMeshMarkers) { "true" } else { "false" }
$culture = [System.Globalization.CultureInfo]::InvariantCulture
$beltSpeedText = $BeltSpeed.ToString($culture)
$spawnRateText = $SpawnRate.ToString($culture)
$filterAngleText = $FilterAngle.ToString($culture)
$safetyGapText = $SafetyGap.ToString($culture)
$stageClearanceText = $StageClearance.ToString($culture)

$command = 'set +u; source /opt/ros/jazzy/setup.bash; source "{0}/install/setup.bash"; export DISPLAY="${{DISPLAY:-:0}}"; export WAYLAND_DISPLAY="${{WAYLAND_DISPLAY:-wayland-0}}"; export XDG_RUNTIME_DIR="${{XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}}"; ros2 launch robozon_conveyor_sim roller_conveyor.launch.py rviz:={1} belt_speed_mps:={2} spawn_rate_per_min:={3} filter_angle_deg:={4} use_mesh_markers:={5} safety_gap_m:={6} stage_clearance_m:={7}' -f $wslWs, $rvizValue, $beltSpeedText, $spawnRateText, $filterAngleText, $meshValue, $safetyGapText, $stageClearanceText

wsl -d Ubuntu -- bash -lc $command
