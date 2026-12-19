#!/usr/bin/env bash
# Phase-1 GPS calibration + SLAM health check (headless, self-cleaning).
#
#   bash tools/gps_verify.sh
#
# Steps:
#   1. Start Gazebo on gps_test_world.world, gating on controller_manager
#      (retries to dodge a pre-existing intermittent gazebo_ros2_control race).
#   2. Start SLAM; verify map->base_footprint TF and scan/odom/fix rates.
#   3. Start navsat_transform_node + map_odom_bridge.
#   4. Run tools/gps_calib.py: compares world pose, /gps/fix and /fromLL.
# Exit code 0 only if every measured error <= 0.05 m and TF is OK.
set +u
cd /home/ubuntu/rus2_ws2
source tools/gps_local_env.sh

TOOLS=/home/ubuntu/rus2_ws2/tools
LOG=${GPS_LOG_DIR:-/tmp/opencode/phase1_logs}
mkdir -p "$LOG"
: > "$LOG/summary.txt"
PIDS=()

# Pre-run cleanup: remove stale nodes and Fast DDS shared memory.
pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true
pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
pkill -9 -f 'spawn_entity' 2>/dev/null || true
pkill -9 -f 'slam_toolbox' 2>/dev/null || true
pkill -9 -f 'navsat_transform' 2>/dev/null || true
pkill -9 -f 'map_odom_bridge' 2>/dev/null || true
sleep 2
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

cleanup() {
  echo "cleanup: stopping processes" | tee -a "$LOG/summary.txt"
  for p in "${PIDS[@]:-}"; do
    [ -n "$p" ] && kill -INT "$p" 2>/dev/null || true
  done
  sleep 3
  for p in "${PIDS[@]:-}"; do
    [ -n "$p" ] && kill -TERM "$p" 2>/dev/null || true
  done
  pkill -9 -f 'navsat_transform_node' 2>/dev/null || true
  pkill -9 -f 'map_odom_bridge' 2>/dev/null || true
  pkill -9 -f 'slam_toolbox' 2>/dev/null || true
  pkill -9 -f 'spawn_entity' 2>/dev/null || true
  pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -x gzclient 2>/dev/null || true
  pkill -9 -f 'ros2 launch' 2>/dev/null || true
  sleep 2
}
trap cleanup EXIT INT TERM

# ---- Gazebo, gated on controller_manager, with retries ------------------
gz_ok=0
for attempt in 1 2 3 4; do
  echo "=== gazebo attempt $attempt (gps_test_world) ===" | tee -a "$LOG/summary.txt"
  ros2 launch rus2_description gazebo.launch.py \
    world:=gps_test_world.world gui:=false \
    > "$LOG/gazebo_$attempt.log" 2>&1 &
  GZ=$!
  PIDS+=("$GZ")
  if python3 "$TOOLS/wait_graph.py" controllers 60 | grep -qx OK; then
    echo "controller_manager UP on attempt $attempt" | tee -a "$LOG/summary.txt"
    gz_ok=1
    break
  fi
  echo "controller_manager FAILED on attempt $attempt; restarting" \
    | tee -a "$LOG/summary.txt"
  grep -nE 'parser error|Received urdf|Loading controller_manager' \
    "$LOG/gazebo_$attempt.log" | head -5 | tee -a "$LOG/summary.txt"
  kill -INT "$GZ" 2>/dev/null || true
  sleep 3
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -f 'spawn_entity' 2>/dev/null || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  sleep 2
done
if [ "$gz_ok" -ne 1 ]; then
  echo "FATAL: controller_manager never loaded after retries" \
    | tee -a "$LOG/summary.txt"
  exit 1
fi

python3 "$TOOLS/wait_graph.py" state 30 | tee -a "$LOG/summary.txt"
echo "state services:" | tee -a "$LOG/summary.txt"
ros2 service list 2>/dev/null | grep -E 'entity_state' | tee -a "$LOG/summary.txt"
python3 "$TOOLS/wait_graph.py" fix 30 | tee -a "$LOG/summary.txt"

# ---- SLAM (one relaunch if map->odom does not come up) ------------------
TF_RESULT=FAIL
for slam_try in 1 2; do
  echo "=== starting SLAM (attempt $slam_try) ===" | tee -a "$LOG/summary.txt"
  ros2 launch rus2_description slam.launch.py > "$LOG/slam_$slam_try.log" 2>&1 &
  SLAM_PID=$!
  PIDS+=("$SLAM_PID")
  TF_RESULT=$(python3 "$TOOLS/wait_graph.py" tf 120)
  echo "map->base_footprint TF (slam attempt $slam_try): $TF_RESULT" \
    | tee -a "$LOG/summary.txt"
  [ "$TF_RESULT" = OK ] && break
  kill -INT "$SLAM_PID" 2>/dev/null || true
  sleep 3
  pkill -9 -f 'slam_toolbox' 2>/dev/null || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  sleep 2
done

echo "=== graph health (SLAM/Nav2 inputs) ===" | tee -a "$LOG/summary.txt"
python3 "$TOOLS/graph_report.py" 2>&1 | tee -a "$LOG/summary.txt"

# ---- navsat + bridge ----------------------------------------------------
echo "=== starting navsat + map_odom_bridge ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_gps navsat.launch.py > "$LOG/navsat.log" 2>&1 &
PIDS+=("$!")

echo "=== running calibration ===" | tee -a "$LOG/summary.txt"
python3 "$TOOLS/gps_calib.py" 2>&1 | tee -a "$LOG/summary.txt"
RC=${PIPESTATUS[0]}
echo "=== calibration exit code: $RC ===" | tee -a "$LOG/summary.txt"

echo "=== slam log tail ===" | tee -a "$LOG/summary.txt"
grep -nE 'queue is full|Registering sensor|AddNode|ERROR|Failed init_port' \
  "$LOG"/slam_*.log 2>/dev/null | tail -8 | tee -a "$LOG/summary.txt"

if [ "$TF_RESULT" = OK ] && [ "$RC" -eq 0 ]; then
  echo "GPS_VERIFY: PASS" | tee -a "$LOG/summary.txt"
  exit 0
fi
echo "GPS_VERIFY: FAIL" | tee -a "$LOG/summary.txt"
exit 1
