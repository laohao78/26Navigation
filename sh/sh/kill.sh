#!/bin/bash
set -u

# Stop the 4 bringup groups started by your run scripts:
# 1) decision_run.sh  -> rm_behavior_tree.launch.py
# 2) real_nav.sh      -> bringup_real.launch.py
# 3) serial_bringup.sh-> rm_serial_driver.launch.py
# 4) autoaim_run.sh   -> WHUTRM2026

declare -a TARGETS=(
  "Decision:rm_behavior_tree.launch.py"
  "Navigation:bringup_real.launch.py"
  "Serial:rm_serial_driver.launch.py"
  "AutoAim:WHUTRM2026"
)

kill_group() {
  local name="$1"
  local pattern="$2"

  mapfile -t pids < <(pgrep -f "$pattern" || true)
  if [ ${#pids[@]} -eq 0 ]; then
    echo "[$name] no process matched: $pattern"
    return
  fi

  echo "[$name] stopping (SIGINT): ${pids[*]}"
  kill -INT "${pids[@]}" 2>/dev/null || true

  sleep 2

  mapfile -t left < <(pgrep -f "$pattern" || true)
  if [ ${#left[@]} -gt 0 ]; then
    echo "[$name] forcing stop (SIGKILL): ${left[*]}"
    kill -KILL "${left[@]}" 2>/dev/null || true
  else
    echo "[$name] stopped gracefully"
  fi
}

echo "=== kill.sh start ==="
for item in "${TARGETS[@]}"; do
  name="${item%%:*}"
  pattern="${item#*:}"
  kill_group "$name" "$pattern"
done

echo "=== remaining related processes ==="
ps -a | grep -E "ros2|rm_behavior_tre|rm_serial_drive|WHUTRM2026|fastlio|slam_toolbox|livox" | grep -v grep || true

pkill -9 -f ros2
pkill -9 -f nav2
pkill -9 -f fastlio
pkill -9 -f livox
pkill -9 -f slam
pkill -9 -f pointcloud_to_laserscan
pkill -9 -f robot_state_publisher
pkill -9 -f ground_segmentation
pkill -9 -f static_transform_publisher

pkill -f rm_behavior_tree

ps -a
echo "=== kill.sh done ==="

