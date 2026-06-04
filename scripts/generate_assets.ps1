$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
Push-Location $Root
try {
  python scripts/generate_sorter_world.py
  python scripts/render_scene_preview.py
} finally {
  Pop-Location
}

