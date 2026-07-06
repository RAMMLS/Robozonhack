param(
  [string]$Python = "python"
)

$ErrorActionPreference = "Stop"
$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$pkg = Join-Path $repo "ros2_ws\src\robozon_conveyor_sim"

Push-Location $pkg
try {
  & $Python -m pytest -q
}
finally {
  Pop-Location
}
