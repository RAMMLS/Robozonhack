#!/usr/bin/env bash
set -e

export DISPLAY="${DISPLAY:-:1}"
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"

cleanup() {
  pkill -f "websockify" >/dev/null 2>&1 || true
  pkill -f "x11vnc" >/dev/null 2>&1 || true
  pkill -f "fluxbox" >/dev/null 2>&1 || true
  pkill -f "Xvfb" >/dev/null 2>&1 || true
}
trap cleanup EXIT

echo "[vnc] Starting virtual display on ${DISPLAY}"
Xvfb "${DISPLAY}" -screen 0 1600x1000x24 -ac +extension GLX +render -noreset >/tmp/xvfb.log 2>&1 &
sleep 2

echo "[vnc] Starting lightweight window manager"
fluxbox >/tmp/fluxbox.log 2>&1 &

echo "[vnc] Starting x11vnc on port 5900"
x11vnc -display "${DISPLAY}" -forever -shared -nopw -listen 0.0.0.0 -rfbport 5900 >/tmp/x11vnc.log 2>&1 &

echo "[vnc] Starting noVNC on http://localhost:6080"
if [[ -x /usr/share/novnc/utils/novnc_proxy ]]; then
  /usr/share/novnc/utils/novnc_proxy --listen 0.0.0.0:6080 --vnc localhost:5900 >/tmp/novnc.log 2>&1 &
else
  websockify --web=/usr/share/novnc 0.0.0.0:6080 localhost:5900 >/tmp/novnc.log 2>&1 &
fi

echo "[ros] Preparing workspace"
source /opt/ros/jazzy/setup.bash
cd /workspace
python3 scripts/generate_sorter_world.py
python3 scripts/render_scene_preview.py
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash

if [[ "${ENABLE_STATS_OVERLAY:-1}" != "0" ]] && command -v xterm >/dev/null 2>&1; then
  echo "[vnc] Starting Gazebo FPS/statistics overlay"
  (
    sleep 10
    xterm \
      -title "Sorter FPS / Gazebo Stats" \
      -geometry 74x10+12+720 \
      -bg "#101418" \
      -fg "#7CFF9B" \
      -e /bin/bash -lc "bash /workspace/scripts/gazebo_stats_overlay.sh"
  ) >/tmp/gazebo_stats_overlay.log 2>&1 &
fi

echo ""
echo "============================================================"
echo "Gazebo GUI is available in your Windows browser:"
echo "  http://localhost:6080/vnc.html?autoconnect=true&resize=scale"
echo "If that URL does not open, try:"
echo "  http://localhost:6080"
echo "============================================================"
echo ""

ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true gazebo_headless:=false
