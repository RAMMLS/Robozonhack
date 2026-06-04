#!/usr/bin/env bash
set +e

source /opt/ros/jazzy/setup.bash

while true; do
  clear
  sample="$(timeout 0.7 gz topic -e -t /stats 2>/dev/null)"
  rtf="$(printf '%s\n' "$sample" | awk '/real_time_factor:/ { value=$2 } END { print value }')"
  step_nsec="$(printf '%s\n' "$sample" | awk '/step_size/ { getline; value=$2 } END { print value }')"
  iterations="$(printf '%s\n' "$sample" | awk '/iterations:/ { value=$2 } END { print value }')"
  sim_sec="$(printf '%s\n' "$sample" | awk '/sim_time/ { getline; value=$2 } END { print value }')"

  if [[ -n "$rtf" && -n "$step_nsec" && "$step_nsec" != "0" ]]; then
    fps="$(awk -v rtf="$rtf" -v step="$step_nsec" 'BEGIN { printf "%.1f", rtf * 1000000000 / step }')"
  else
    fps="waiting"
    rtf="waiting"
  fi

  echo "Robozon Sorter - Gazebo performance"
  echo "------------------------------------"
  echo "Physics FPS:       $fps"
  echo "Real-time factor:  $rtf"
  echo "Iterations:        ${iterations:-waiting}"
  echo "Sim time, sec:     ${sim_sec:-waiting}"
  echo ""
  echo "ROS topics:"
  echo "  /sorter/performance"
  echo "  /sorter/metrics"
  echo "  /sorter/conveyor/state"
  sleep 1
done
