#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
set -u
cd /workspace

WORLD="ros2_ws/src/robozon_sorter_sim/worlds/sorter_center.sdf"
BOX_MODEL="/workspace/ros2_ws/src/robozon_sorter_sim/models/ozon_box/model.sdf"
WORLD_NAME="robozon_sorter_center"
BOX_NAME="ozon_box_smoke"

cleanup() {
  if [[ -n "${GZ_PID:-}" ]]; then
    kill "$GZ_PID" >/dev/null 2>&1 || true
    wait "$GZ_PID" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

gz sim -s --headless-rendering -r "$WORLD" >/tmp/gz_box_smoke.log 2>&1 &
GZ_PID=$!
sleep 8

CREATE_REQ=$(cat <<EOF
name: "$BOX_NAME"
sdf_filename: "$BOX_MODEL"
pose { position { x: -9.0 y: 0.0 z: 0.85 } orientation { w: 1.0 } }
EOF
)

SET_POSE_REQ=$(cat <<EOF
name: "$BOX_NAME"
position { x: -4.0 y: 0.0 z: 0.85 }
orientation { w: 1.0 }
EOF
)

gz service \
  -s "/world/$WORLD_NAME/create" \
  --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean \
  --timeout 5000 \
  --req "$CREATE_REQ"

gz service \
  -s "/world/$WORLD_NAME/set_pose" \
  --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean \
  --timeout 5000 \
  --req "$SET_POSE_REQ"

timeout 6s gz topic -e -t "/world/$WORLD_NAME/pose/info" | grep -A8 -m1 "$BOX_NAME"
