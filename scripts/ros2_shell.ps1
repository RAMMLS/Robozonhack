$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
docker compose -f "$Root\docker\compose.yaml" run --rm ros2

