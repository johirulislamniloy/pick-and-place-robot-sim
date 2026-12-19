#!/usr/bin/env bash
# Phase-2 world smoke test: load a generated world in Gazebo, verify the
# robot/controllers come up, SLAM produces map->base_footprint TF, and
# /scan + /odom + /gps/fix are alive.  Headless, self-cleaning.
#
#   bash tools/world_smoke.sh random_world_seed42.world
#
set +u
cd /home/ubuntu/rus2_ws2
source tools/gps_local_env.sh

WORLD=${1:-random_world_seed42.world}
TOOLS=/home/ubuntu/rus2_ws2/tools
LOG=${GPS_LOG_DIR:-/tmp/opencode/phase2_logs}
mkdir -p "$LOG"
: > "$LOG/smoke_summary.txt"
PIDS=()

mkdir -p /tmp/opencode
exec 9>/tmp/opencode/phase2_smoke.lock
if ! flock -n 9; then
  echo "another world_smoke.sh is still running; refusing to overlap" >&2
  exit 1
fi

pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true
pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
pkill -9 -f 'spawn_entity' 2>/dev/null || true
pkill -9 -f 'slam_toolbox' 2>/dev/null || true
sleep 2
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

cleanup() {
  echo "cleanup: stopping processes" | tee -a "$LOG/smoke_summary.txt"
  for p in "${PIDS[@]:-}"; do
    [ -n "$p" ] && kill -INT "$p" 2>/dev/null || true
  done
  sleep 3
  pkill -9 -f 'slam_toolbox' 2>/dev/null || true
  pkill -9 -f 'spawn_entity' 2>/dev/null || true
  pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -x gzclient 2>/dev/null || true
  pkill -9 -f 'ros2 launch' 2>/dev/null || true
  sleep 2
}
trap cleanup EXIT INT TERM

gz_ok=0
for attempt in 1 2 3; do
  echo "=== gazebo attempt $attempt ($WORLD) ===" | tee -a "$LOG/smoke_summary.txt"
  ros2 launch rus2_description gazebo.launch.py \
    world:="$WORLD" gui:=false > "$LOG/gazebo_$attempt.log" 2>&1 &
  GZ=$!
  PIDS+=("$GZ")
  if python3 "$TOOLS/wait_graph.py" controllers 60 | grep -qx OK; then
    sleep 2
    if grep -q 'process has died' "$LOG/gazebo_$attempt.log" 2>/dev/null; then
      echo "gazebo launch process died on attempt $attempt" | tee -a "$LOG/smoke_summary.txt"
    else
      echo "controller_manager UP on attempt $attempt" | tee -a "$LOG/smoke_summary.txt"
      gz_ok=1
      break
    fi
  else
    echo "controller_manager FAILED on attempt $attempt" | tee -a "$LOG/smoke_summary.txt"
  fi
  kill -INT "$GZ" 2>/dev/null || true
  sleep 2
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -f 'spawn_entity' 2>/dev/null || true
  pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  sleep 2
done
if [ "$gz_ok" -ne 1 ]; then
  echo "WORLD_SMOKE: FAIL (gazebo did not load $WORLD)" | tee -a "$LOG/smoke_summary.txt"
  exit 1
fi

python3 "$TOOLS/wait_graph.py" state 30 | tee -a "$LOG/smoke_summary.txt"
python3 "$TOOLS/wait_graph.py" fix 30 | tee -a "$LOG/smoke_summary.txt"

echo "=== starting SLAM ===" | tee -a "$LOG/smoke_summary.txt"
ros2 launch rus2_description slam.launch.py > "$LOG/slam.log" 2>&1 &
PIDS+=("$!")
TF_RESULT=$(python3 "$TOOLS/wait_graph.py" tf 120)
echo "map->base_footprint TF: $TF_RESULT" | tee -a "$LOG/smoke_summary.txt"

echo "=== graph health (scan/odom/fix) ===" | tee -a "$LOG/smoke_summary.txt"
python3 "$TOOLS/graph_report.py" 2>&1 | tee -a "$LOG/smoke_summary.txt"

if [ "$TF_RESULT" = OK ]; then
  echo "WORLD_SMOKE: PASS" | tee -a "$LOG/smoke_summary.txt"
  exit 0
fi
echo "WORLD_SMOKE: FAIL" | tee -a "$LOG/smoke_summary.txt"
exit 1
