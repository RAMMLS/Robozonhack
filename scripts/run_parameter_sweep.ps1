param(
  [string]$Python = "python",
  [string]$Speeds = "0.35,0.45,0.55",
  [string]$Rates = "18,24,36,48",
  [double]$Duration = 60.0
)

$ErrorActionPreference = "Stop"
$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$script = Join-Path $repo "scripts\run_parameter_sweep.py"

& $Python $script --speeds $Speeds --rates $Rates --duration $Duration
