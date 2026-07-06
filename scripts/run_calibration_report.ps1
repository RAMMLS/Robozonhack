param(
  [Parameter(Mandatory = $true)]
  [string]$RealCsv,
  [Parameter(Mandatory = $true)]
  [string]$SimCsv,
  [switch]$RequireCalibrated
)

$ErrorActionPreference = "Stop"

$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$package = Join-Path $repo "ros2_ws\src\robozon_conveyor_sim"
$config = Join-Path $package "config\physical_calibration.yaml"
$env:PYTHONPATH = $package

$args = @(
  "-m", "robozon_conveyor_sim.calibration",
  "--config", $config,
  "--real", (Resolve-Path -LiteralPath $RealCsv).Path,
  "--sim", (Resolve-Path -LiteralPath $SimCsv).Path
)
if ($RequireCalibrated) {
  $args += "--require-calibrated"
}

python @args
