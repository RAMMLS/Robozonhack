param(
  [string]$ZipPath = "C:\Users\hypelike5\Downloads\doc-1782987733.zip"
)

$ErrorActionPreference = "Stop"
$repo = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
$target = Join-Path $repo "ros2_ws\src\robozon_conveyor_sim\models\test_objects"

if (-not (Test-Path -LiteralPath $ZipPath)) {
  throw "STL archive not found: $ZipPath"
}

New-Item -ItemType Directory -Force -Path $target | Out-Null
Expand-Archive -LiteralPath $ZipPath -DestinationPath $target -Force
Write-Output "Imported STL assets to $target"
