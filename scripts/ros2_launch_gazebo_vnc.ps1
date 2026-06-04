$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot

Write-Host "Starting Gazebo GUI through Docker noVNC..."
Write-Host "Open this URL after the container starts:"
Write-Host "  http://localhost:6080/vnc.html?autoconnect=true&resize=scale"
Write-Host ""
Write-Host "Stop with Ctrl+C in this terminal."
Write-Host ""

docker compose -f "$Root\docker\compose.yaml" -f "$Root\docker\compose.vnc.yaml" up --build ros2

