#!/usr/bin/env bash
# Phase-1 regression: prove the GPS addition does not break SLAM, Nav2,
# perception or manipulation.
#
#   bash tools/gps_regression.sh
#
# Runs the real mission for ONE object (red -> right bucket) in the
# georeferenced world, with navsat_transform_node + map_odom_bridge running
# alongside.  Gates on all ros2_control controllers being ACTIVE before
# starting Nav2 (avoids an unrelated spawner/CPU-contention race).
set +u
cd /home/ubuntu/rus2_ws2
source tools/gps_local_env.sh

# Single-instance lock: an orphaned previous run must never pkill this run.
mkdir -p /tmp/opencode
exec 9>/tmp/opencode/phase1_regression.lock
if ! flock -n 9; then
  echo "another gps_regression.sh is still running; refusing to overlap" >&2
  exit 1
fi

TOOLS=/home/ubuntu/rus2_ws2/tools
LOG=${GPS_LOG_DIR:-/tmp/opencode/phase1_logs}/regression
mkdir -p "$LOG"
: > "$LOG/summary.txt"
PIDS=()

pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true
pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
pkill -9 -f 'spawn_entity' 2>/dev/null || true
pkill -9 -f 'slam_toolbox' 2>/dev/null || true
pkill -9 -f 'navsat_transform' 2>/dev/null || true
pkill -9 -f 'map_odom_bridge' 2>/dev/null || true
pkill -9 -f 'nav2' 2>/dev/null || true
pkill -9 -f 'color_detector' 2>/dev/null || true
pkill -9 -f 'mission_node' 2>/dev/null || true
sleep 2
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

cleanup() {
  echo "cleanup: stopping processes" | tee -a "$LOG/summary.txt"
  for p in "${PIDS[@]:-}"; do
    [ -n "$p" ] && kill -INT "$p" 2>/dev/null || true
  done
  sleep 3
  pkill -9 -f 'mission_node' 2>/dev/null || true
  pkill -9 -f 'color_detector' 2>/dev/null || true
  pkill -9 -f 'nav2' 2>/dev/null || true
  pkill -9 -f 'slam_toolbox' 2>/dev/null || true
  pkill -9 -f 'navsat_transform' 2>/dev/null || true
  pkill -9 -f 'map_odom_bridge' 2>/dev/null || true
  pkill -9 -f 'spawn_entity' 2>/dev/null || true
  pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -x gzclient 2>/dev/null || true
  pkill -9 -f 'ros2 launch' 2>/dev/null || true
  sleep 2
}
trap cleanup EXIT INT TERM

controllers_active() {
  local out
  out=$(ros2 control list_controllers 2>/dev/null)
  echo "$out" | grep -q 'joint_state_broadcaster.*active' &&
    echo "$out" | grep -q 'arm_controller.*active' &&
    echo "$out" | grep -q 'gripper_controller.*active'
}

# ---- Gazebo: wait until ALL controllers are active BEFORE Nav2 ----------
gz_ok=0
for attempt in 1 2 3; do
  echo "=== gazebo + controllers attempt $attempt ===" | tee -a "$LOG/summary.txt"
  ros2 launch rus2_description gazebo.launch.py \
    world:=gps_test_world.world gui:=false > "$LOG/gazebo_$attempt.log" 2>&1 &
  GZ=$!
  PIDS+=("$GZ")
  python3 "$TOOLS/wait_graph.py" controllers 60 >/dev/null
  act=0
  for i in $(seq 1 75); do
    if controllers_active; then act=1; break; fi
    sleep 1
  done
  if [ "$act" -ne 1 ]; then
    echo "controllers not all active; attempting recovery" | tee -a "$LOG/summary.txt"
    for c in joint_state_broadcaster arm_controller gripper_controller; do
      ros2 control set_controller_state "$c" active >/dev/null 2>&1 || true
    done
    sleep 3
    if controllers_active; then act=1; fi
  fi
  if [ "$act" -eq 1 ]; then
    echo "all controllers ACTIVE" | tee -a "$LOG/summary.txt"
    ros2 control list_controllers 2>/dev/null | tee -a "$LOG/summary.txt"
    gz_ok=1
    break
  fi
  echo "controller activation failed on attempt $attempt; restarting" \
    | tee -a "$LOG/summary.txt"
  kill -INT "$GZ" 2>/dev/null || true
  sleep 3
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -f 'spawn_entity' 2>/dev/null || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  sleep 2
done
[ "$gz_ok" -eq 1 ] || { echo "FATAL: controllers never active" | tee -a "$LOG/summary.txt"; exit 1; }

python3 "$TOOLS/wait_graph.py" state 30 | tee -a "$LOG/summary.txt"
python3 "$TOOLS/wait_graph.py" fix 30 | tee -a "$LOG/summary.txt"

# ---- SLAM + Nav2 and navsat (started only after controllers are active) --
echo "=== starting SLAM + Nav2 ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_description navigation.launch.py > "$LOG/nav.log" 2>&1 &
PIDS+=("$!")
echo "=== starting navsat + bridge (coexistence) ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_gps navsat.launch.py > "$LOG/navsat.log" 2>&1 &
PIDS+=("$!")

python3 "$TOOLS/wait_graph.py" tf 150 | tee -a "$LOG/summary.txt"

nav2_ok=0
for i in $(seq 1 90); do
  if grep -q 'Managed nodes are active' "$LOG/nav.log" 2>/dev/null; then
    nav2_ok=1; break
  fi
  if grep -q 'process has died' "$LOG/nav.log" 2>/dev/null; then break; fi
  sleep 1
done
echo "Nav2 managed nodes active: $nav2_ok" | tee -a "$LOG/summary.txt"
ros2 action list 2>/dev/null | grep -E 'navigate_to_pose|follow_joint_trajectory' \
  | tee -a "$LOG/summary.txt"

# ---- Perception ---------------------------------------------------------
echo "=== starting perception ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_perception perception.launch.py > "$LOG/perception.log" 2>&1 &
PIDS+=("$!")
sleep 5

# ---- Mission (single object: red -> right bucket) -----------------------
echo "=== running mission (order=red) ===" | tee -a "$LOG/summary.txt"
PYTHONUNBUFFERED=1 ros2 run rus2_mission mission_node --ros-args \
  -p use_sim_time:=true -p order:=red -p staging_dist:=0.75 \
  -p grasp_dist:=0.44 -p grasp_bias:=0.013 -p verify:=true \
  > "$LOG/mission.log" 2>&1 &
MISSION=$!
PIDS+=("$MISSION")

for i in $(seq 1 600); do
  if grep -q 'MISSION DONE' "$LOG/mission.log" 2>/dev/null; then break; fi
  if ! kill -0 "$MISSION" 2>/dev/null; then break; fi
  sleep 1
done

echo "=== mission progress ===" | tee -a "$LOG/summary.txt"
grep -nE 'TARGET|STAGING|SCAN:|ALIGN|GRASP|CARRY|VERIFY|MISSION DONE|not detected|not visible|could not|IK unreachable|rejected|REJECTED|error' \
  "$LOG/mission.log" 2>/dev/null | tail -70 | tee -a "$LOG/summary.txt"
echo "=== mission tail ===" | tee -a "$LOG/summary.txt"
tail -8 "$LOG/mission.log" 2>/dev/null | tee -a "$LOG/summary.txt"

# ---- GPS still works after the whole run --------------------------------
echo "=== GPS roundtrip after mission ===" | tee -a "$LOG/summary.txt"
timeout 60 ros2 run rus2_gps gps_roundtrip \
  --lat 23.8103000 --lon 90.4125000 --expect-x 0 --expect-y 0 \
  2>&1 | tee -a "$LOG/summary.txt"

if grep -q 'MISSION DONE' "$LOG/mission.log" 2>/dev/null; then
  echo "REGRESSION: PASS (MISSION DONE)" | tee -a "$LOG/summary.txt"
  exit 0
fi
echo "REGRESSION: INCOMPLETE" | tee -a "$LOG/summary.txt"
exit 1
