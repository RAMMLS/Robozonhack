#!/usr/bin/env bash
set -euo pipefail

set +u
source /opt/ros/jazzy/setup.bash
set -u

cleanup() {
  pkill -f "websockify" >/dev/null 2>&1 || true
  pkill -f "novnc_proxy" >/dev/null 2>&1 || true
  pkill -f "x11vnc" >/dev/null 2>&1 || true
  pkill -f "fluxbox" >/dev/null 2>&1 || true
  pkill -f "Xvfb" >/dev/null 2>&1 || true
}
trap cleanup EXIT

cd /workspace
export PYTHONPATH="/workspace/ros2_ws/src/robozon_conveyor_sim:${PYTHONPATH:-}"
python3 -m robozon_conveyor_sim.physics_world \
  --output ros2_ws/src/robozon_conveyor_sim/worlds/roller_conveyor_physics.sdf

cd /workspace/ros2_ws
colcon build --symlink-install --packages-select robozon_conveyor_sim
set +u
source install/setup.bash
set -u

if [[ "${ROBOZON_GUI:-true}" == "true" ]]; then
  export DISPLAY="${DISPLAY:-:1}"
  export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
  export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"

  echo "[vnc] Starting virtual display on ${DISPLAY}"
  Xvfb "${DISPLAY}" -screen 0 1600x1000x24 -ac +extension GLX +render -noreset >/tmp/xvfb.log 2>&1 &
  sleep 2

  echo "[vnc] Starting fluxbox"
  fluxbox >/tmp/fluxbox.log 2>&1 &

  echo "[vnc] Starting x11vnc on port 5900"
  x11vnc -display "${DISPLAY}" -forever -shared -nopw -listen 0.0.0.0 -rfbport 5900 >/tmp/x11vnc.log 2>&1 &

  if [[ -d /usr/share/novnc ]]; then
    cat >/usr/share/novnc/index.html <<'HTML'
<!doctype html>
<html lang="en">
  <head>
    <meta charset="utf-8">
    <meta http-equiv="refresh" content="0; url=/vnc.html?autoconnect=true&resize=scale">
    <title>Robozonhack Gazebo</title>
  </head>
  <body>
    <a href="/vnc.html?autoconnect=true&resize=scale">Open Gazebo simulation</a>
  </body>
</html>
HTML
  fi

  echo "[vnc] Starting noVNC on http://localhost:8080"
  if [[ -x /usr/share/novnc/utils/novnc_proxy ]]; then
    /usr/share/novnc/utils/novnc_proxy --listen 0.0.0.0:6080 --vnc localhost:5900 >/tmp/novnc.log 2>&1 &
  else
    websockify --web=/usr/share/novnc 0.0.0.0:6080 localhost:5900 >/tmp/novnc.log 2>&1 &
  fi

  echo ""
  echo "============================================================"
  echo "Gazebo GUI:"
  echo "  http://localhost:8080/"
  echo "  http://localhost:8080/vnc.html?autoconnect=true&resize=scale"
  echo "============================================================"
  echo ""
fi

exec ros2 launch robozon_conveyor_sim roller_conveyor_physics.launch.py \
  gui:="${ROBOZON_GUI:-false}" \
  demo_diverters:="${ROBOZON_DEMO_DIVERTERS:-true}"
