$ErrorActionPreference = "Stop"

$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$script = Join-Path $repo "scripts\wsl_install_ros2_jazzy.sh"
$resolved = (Resolve-Path -LiteralPath $script).Path
if ($resolved -notmatch '^([A-Za-z]):\\(.+)$') {
  throw "Cannot convert path to WSL form: $resolved"
}
$drive = $Matches[1].ToLowerInvariant()
$tail = $Matches[2] -replace '\\', '/'
$wslScript = "/mnt/$drive/$tail"

wsl -d Ubuntu -- bash "$wslScript"
