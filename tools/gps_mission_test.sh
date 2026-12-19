#!/usr/bin/env bash
# Full-stack GPS mission test (Phase 3 baseline + Phase 4 randomized seeds).
#
#   bash tools/gps_mission_test.sh
#   SEED=99 bash tools/gps_mission_test.sh
#
# Loads/generates a 20x20 m world for SEED (default 42), validates it,
# derives the two GPS search targets from its manifest unless explicitly
# overridden, and displays them for the manual-input workflow.  Then starts
# SLAM + Nav2, navsat_transform_node + map bridge, and perception, and runs
# gps_mission_node with the two targets fed on stdin.  It verifies two full
# 360-degree scans, sorting of red and blue, bucket placement, /fromLL
# health, and records RTF/CPU samples.  Headless, self-cleaning, single-run.
set +u
cd /home/ubuntu/rus2_ws2
source tools/gps_local_env.sh

TOOLS=/home/ubuntu/rus2_ws2/tools
LOG=${GPS_LOG_DIR:-/tmp/opencode/phase4_logs}
mkdir -p /tmp/opencode "$LOG"
: > "$LOG/summary.txt"

exec 9>/tmp/opencode/gps_mission.lock
if ! flock -n 9; then
  echo "another gps_mission_test.sh is still running; refusing to overlap" >&2
  exit 1
fi

SEED=${SEED:-42}
WORLD_DIR=/home/ubuntu/rus2_ws2/src/rus2_description/worlds
WORLD=${WORLD:-random_world_seed${SEED}.world}
MANIFEST=${MANIFEST:-$WORLD_DIR/${WORLD%.world}.manifest.json}
MISSION_TIMEOUT=${MISSION_TIMEOUT:-5400}

# Generate the requested seed's world if it is not already present (or if
# REGENERATE_WORLD=1) and validate it geometrically before launching Gazebo.
if [ "${REGENERATE_WORLD:-0}" = "1" ] || [ ! -f "$WORLD_DIR/$WORLD" ]; then
  echo "=== generating random world seed $SEED ===" | tee -a "$LOG/summary.txt"
  python3 "$TOOLS/worldgen.py" generate --seed "$SEED" \
    > "$LOG/worldgen.log" 2>&1 || {
      echo "FATAL: world generation failed; see $LOG/worldgen.log" \
        | tee -a "$LOG/summary.txt"
      exit 1
    }
  cat "$LOG/worldgen.log" | tee -a "$LOG/summary.txt"
else
  echo "=== using existing world $WORLD (seed $SEED) ===" \
    | tee -a "$LOG/summary.txt"
fi

if [ ! -f "$WORLD_DIR/$WORLD" ] || [ ! -f "$MANIFEST" ]; then
  echo "FATAL: missing world or manifest ($WORLD / $MANIFEST)" \
    | tee -a "$LOG/summary.txt"
  exit 1
fi

echo "=== validating $WORLD ===" | tee -a "$LOG/summary.txt"
python3 "$TOOLS/worldgen.py" validate --world "$WORLD_DIR/$WORLD" \
  --manifest "$MANIFEST" > "$LOG/validation.log" 2>&1 || {
    echo "FATAL: geometric validation failed; see $LOG/validation.log" \
      | tee -a "$LOG/summary.txt"
    exit 1
  }
grep -E '^(PHASE|seed|world|size|obstacles|red|blue|gps_target|VALIDATION|  )' \
  "$LOG/validation.log" | head -35 | tee -a "$LOG/summary.txt"

# Fill any unspecified target coordinates from the manifest so the manual
# workflow always matches the generated world.  Explicit env vars still win.
if [ -z "${TARGET1_LAT:-}" ] || [ -z "${TARGET1_LON:-}" ] \
   || [ -z "${TARGET2_LAT:-}" ] || [ -z "${TARGET2_LON:-}" ]; then
  vals=$(python3 - "$MANIFEST" <<'PY'
import json, sys
m = json.load(open(sys.argv[1], encoding='utf-8'))
by_color = {t['color']: t for t in m['targets']}
print(f"{by_color['red']['lat']:.9f} {by_color['red']['lon']:.9f} "
      f"{by_color['blue']['lat']:.9f} {by_color['blue']['lon']:.9f}")
PY
) || {
    echo "FATAL: could not read targets from $MANIFEST" \
      | tee -a "$LOG/summary.txt"
    exit 1
  }
  read -r m_t1lat m_t1lon m_t2lat m_t2lon <<< "$vals"
  TARGET1_LAT=${TARGET1_LAT:-$m_t1lat}
  TARGET1_LON=${TARGET1_LON:-$m_t1lon}
  TARGET2_LAT=${TARGET2_LAT:-$m_t2lat}
  TARGET2_LON=${TARGET2_LON:-$m_t2lon}
fi

echo "=== generated GPS search targets ===" | tee -a "$LOG/summary.txt"
echo "SEED=$SEED" | tee -a "$LOG/summary.txt"
echo "RED TARGET : lat=$TARGET1_LAT lon=$TARGET1_LON" \
  | tee -a "$LOG/summary.txt"
echo "BLUE TARGET: lat=$TARGET2_LAT lon=$TARGET2_LON" \
  | tee -a "$LOG/summary.txt"

# Make a newly generated world visible to ros2 launch.  Symlink-install does
# not automatically add symlinks for files created after the last build.
if [ ! -e "/home/ubuntu/rus2_ws2/install/rus2_description/share/rus2_description/worlds/$WORLD" ]; then
  echo "=== rebuilding rus2_description for new world ===" \
    | tee -a "$LOG/summary.txt"
  colcon build --packages-select rus2_description --symlink-install \
    > "$LOG/build_description.log" 2>&1 || {
      echo "FATAL: rus2_description build failed" | tee -a "$LOG/summary.txt"
      exit 1
    }
fi

PIDS=()
PERF_PID=""
PERF_LOG="$LOG/perf.log"
: > "$PERF_LOG"

# Stop the ROS CLI daemon before clearing Fast DDS shared-memory files:
# deleting shm while a daemon holds the same port IDs causes SHM port
# collisions (open_and_lock_file failed) for newly started processes.
ros2 daemon stop >/dev/null 2>&1 || true
sleep 1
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
  if [ -n "${PERF_PID:-}" ]; then
    kill "$PERF_PID" 2>/dev/null || true
    wait "$PERF_PID" 2>/dev/null || true
  fi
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
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 2
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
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
  echo "=== gazebo + controllers attempt $attempt ($WORLD) ===" \
    | tee -a "$LOG/summary.txt"
  ros2 launch rus2_description gazebo.launch.py \
    world:="$WORLD" gui:=false > "$LOG/gazebo_$attempt.log" 2>&1 &
  GZ=$!
  PIDS+=("$GZ")
  python3 "$TOOLS/wait_graph.py" controllers 60 >/dev/null
  act=0
  for i in $(seq 1 75); do
    if controllers_active; then act=1; break; fi
    sleep 1
  done
  if [ "$act" -ne 1 ]; then
    echo "controllers not all active; attempting recovery" \
      | tee -a "$LOG/summary.txt"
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
  pkill -9 -f 'robot_state_publisher' 2>/dev/null || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  sleep 2
done
[ "$gz_ok" -eq 1 ] || {
  echo "FATAL: controllers never active" | tee -a "$LOG/summary.txt"
  exit 1
}

python3 "$TOOLS/wait_graph.py" state 30 | tee -a "$LOG/summary.txt"
python3 "$TOOLS/wait_graph.py" fix 30 | tee -a "$LOG/summary.txt"

# ---- SLAM + Nav2, GPS navsat/bridge, perception -------------------------
echo "=== starting SLAM + Nav2 ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_description navigation.launch.py > "$LOG/nav.log" 2>&1 &
PIDS+=("$!")
echo "=== starting navsat + bridge ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_gps navsat.launch.py > "$LOG/navsat.log" 2>&1 &
PIDS+=("$!")

tf_ok=$(python3 "$TOOLS/wait_graph.py" tf 240)
echo "map->base_footprint TF: $tf_ok" | tee -a "$LOG/summary.txt"
if [ "$tf_ok" != OK ]; then
  echo "FATAL: SLAM TF never became available" | tee -a "$LOG/summary.txt"
  exit 1
fi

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

echo "=== starting perception ===" | tee -a "$LOG/summary.txt"
ros2 launch rus2_perception perception.launch.py > "$LOG/perception.log" 2>&1 &
PIDS+=("$!")
sleep 5

# Lightweight performance sampler (RTF + top CPU processes) every 30 s.
perf_monitor() {
  while true; do
    ts=$(date +%s)
    rtf=$(timeout 3 gz stats -d 1 2>/dev/null | tail -1)
    cpu=$(ps -eo pcpu=,comm= --sort=-pcpu | awk 'NR<=5 {printf "%s=%s ",$2,$1}')
    echo "$ts RTF[$rtf] CPU[$cpu]" >> "$PERF_LOG"
    sleep 30
  done
}
perf_monitor &
PERF_PID=$!

# ---- manual GPS targets fed on stdin ------------------------------------
printf '%s %s\n%s %s\n' \
  "$TARGET1_LAT" "$TARGET1_LON" \
  "$TARGET2_LAT" "$TARGET2_LON" > "$LOG/targets.txt"
echo "=== running gps_mission_node ===" | tee -a "$LOG/summary.txt"
echo "targets:" | tee -a "$LOG/summary.txt"
cat "$LOG/targets.txt" | tee -a "$LOG/summary.txt"

PYTHONUNBUFFERED=1 ros2 run rus2_mission gps_mission_node --ros-args \
  -p use_sim_time:=true -p staging_dist:=0.75 \
  -p grasp_dist:=0.44 -p grasp_bias:=0.013 -p verify:=true \
  < "$LOG/targets.txt" > "$LOG/mission.log" 2>&1 &
MISSION=$!
PIDS+=("$MISSION")

t0=$(date +%s)
while true; do
  if grep -q 'MISSION DONE' "$LOG/mission.log" 2>/dev/null; then break; fi
  if ! kill -0 "$MISSION" 2>/dev/null; then break; fi
  if [ $(( $(date +%s) - t0 )) -ge "$MISSION_TIMEOUT" ]; then
    echo "mission wall timeout after ${MISSION_TIMEOUT}s" \
      | tee -a "$LOG/summary.txt"
    break
  fi
  sleep 2
done

echo "=== mission progress ===" | tee -a "$LOG/summary.txt"
grep -nE 'GPS MISSION|GPS target|GPS_SCAN|GPS TARGET|GPS_SORT|EXPLORE|exploring|NAV|nav result|nav goal|TARGET |ALIGN|GRASP|CARRY|VERIFY|MISSION DONE|failed|not detected|not visible|could not|IK unreachable|REJECTED|error' \
  "$LOG/mission.log" 2>/dev/null | tail -140 | tee -a "$LOG/summary.txt"
echo "=== mission tail ===" | tee -a "$LOG/summary.txt"
tail -12 "$LOG/mission.log" 2>/dev/null | tee -a "$LOG/summary.txt"

# ---- GPS still works after the whole run --------------------------------
echo "=== GPS roundtrip after mission ===" | tee -a "$LOG/summary.txt"
timeout 60 ros2 run rus2_gps gps_roundtrip \
  --lat 23.8103000 --lon 90.4125000 --expect-x 0 --expect-y 0 \
  2>&1 | tee -a "$LOG/summary.txt"

# ---- performance summary -------------------------------------------------
echo "=== performance summary ===" | tee -a "$LOG/summary.txt"
python3 - "$PERF_LOG" <<'PY' 2>&1 | tee -a "$LOG/summary.txt"
import re, statistics, sys
samples = []
for line in open(sys.argv[1], encoding='utf-8', errors='replace'):
    m = re.search(r'Factor\[([-+0-9.eE]+)\]', line)
    if m:
        samples.append(float(m.group(1)))
if not samples:
    print('no RTF samples collected')
else:
    print(f'RTF samples={len(samples)} min={min(samples):.3f} '
          f'median={statistics.median(samples):.3f} '
          f'mean={statistics.mean(samples):.3f} max={max(samples):.3f}')
PY
tail -3 "$PERF_LOG" 2>/dev/null | tee -a "$LOG/summary.txt"

# ---- pass/fail criteria --------------------------------------------------
pass=1
grep -q 'MISSION DONE' "$LOG/mission.log" 2>/dev/null || pass=0
grep -q "sorted: \['red', 'blue'\]\|sorted: \['blue', 'red'\]" \
  "$LOG/mission.log" 2>/dev/null || pass=0
for c in gps_target_1 gps_target_2; do
  grep -q "GPS_SCAN\[$c\]" "$LOG/mission.log" 2>/dev/null || pass=0
done
grep -q 'CARRY(red) side=-1' "$LOG/mission.log" 2>/dev/null || pass=0
grep -q 'CARRY(blue) side=+1' "$LOG/mission.log" 2>/dev/null || pass=0
grep -q 'VERIFY(red) placed.*flat=YES' "$LOG/mission.log" 2>/dev/null || pass=0
grep -q 'VERIFY(blue) placed.*flat=YES' "$LOG/mission.log" 2>/dev/null || pass=0

if [ "$pass" -eq 1 ]; then
  echo "GPS_MISSION_TEST: PASS" | tee -a "$LOG/summary.txt"
  exit 0
fi
echo "GPS_MISSION_TEST: FAIL" | tee -a "$LOG/summary.txt"
exit 1
