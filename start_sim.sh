#!/usr/bin/env bash
# =============================================================================
# start_sim.sh - one-command launcher for the GPS-guided sorting simulation
# =============================================================================
#
#   ~/rus2_ws2/start_sim.sh                 # new random ROOM world (default)
#   ~/rus2_ws2/start_sim.sh --world open    # original open-field random world
#   ~/rus2_ws2/start_sim.sh --seed 99       # reproducible world
#   ~/rus2_ws2/start_sim.sh --headless      # no Gazebo GUI
#   ~/rus2_ws2/start_sim.sh --demo          # keep Gazebo open after mission
#
# The script sources ROS 2 Humble, this workspace and the local GPS
# dependencies itself, so it works in a brand-new terminal after a reboot.
# It only ever stops processes that belong to this workspace (see
# tools/proc_guard.py); it never uses broad pkill patterns.
#
# RUNTIME ISOLATION CONTRACT (room mode and open mode alike):
#   The generator + offline A* validator know the full layout, but the robot
#   does not.  Only the two GPS lat/lon targets are handed to the mission node
#   (via stdin).  No precomputed path, obstacle map, manifest or object
#   coordinate is ever passed to SLAM, Nav2, perception or the arm.  The robot
#   discovers the world with its own LiDAR, builds the map with SLAM Toolbox,
#   plans with Nav2 costmaps and finds objects with the camera detector.
# =============================================================================
set -u -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Always run colcon from this workspace.  Without this, launching the script
# from ~ would make colcon use ~/build and ~/install instead of this workspace.
cd "$ROOT" || { echo "ERROR: cannot cd to $ROOT" >&2; exit 1; }
TOOLS="$ROOT/tools"
WORLD_DIR="${RUS2_WORLD_DIR:-$ROOT/src/rus2_description/worlds}"
INSTALL_WORLD_DIR="$ROOT/install/rus2_description/share/rus2_description/worlds"
STATE_DIR="$HOME/.cache/rus2_sim"
LOCK_FILE="$STATE_DIR/launch.lock"
STATE_FILE="$STATE_DIR/current.env"

SEED=""
WORLD_MODE="room"
HEADLESS=0
DRY_RUN=0
DEMO=0
ASSUME_YES=0
MISSION_TIMEOUT="${MISSION_TIMEOUT:-5400}"

usage() {
    cat <<'EOF'
Usage: start_sim.sh [options]

Options:
  --seed <n>       Reproduce a specific random world (default: new seed)
  --world <mode>   World type: "room" (default, walled rooms + GPS room
                   centres) or "open" (original open-field world)
  --headless       Start Gazebo without the GUI
  --dry-run        Generate + validate the world for the chosen --world mode
                   and exit before launching Gazebo / SLAM / Nav2 / mission
  --demo           Keep Gazebo/simulation open after the mission, then
                   wait for Enter before shutting down
  --timeout <s>    Mission wall-clock timeout in seconds (default 5400)
  --yes            Accept "coordinate differs from generated target"
                   warnings without asking (useful for automated tests)
  -h, --help       Show this help

Examples:
  ~/rus2_ws2/start_sim.sh
  ~/rus2_ws2/start_sim.sh --seed 99
  ~/rus2_ws2/start_sim.sh --world open --seed 42
  ~/rus2_ws2/start_sim.sh --dry-run --seed 42
  ~/rus2_ws2/start_sim.sh --demo
  ~/rus2_ws2/start_sim.sh --headless --seed 42
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --seed)
            [ $# -ge 2 ] || { echo "ERROR: --seed needs a value" >&2; exit 2; }
            SEED="$2"; shift 2 ;;
        --seed=*)
            SEED="${1#--seed=}"; shift ;;
        --world)
            [ $# -ge 2 ] || { echo "ERROR: --world needs a value" >&2; exit 2; }
            WORLD_MODE="$2"; shift 2 ;;
        --world=*)
            WORLD_MODE="${1#--world=}"; shift ;;
        --headless)
            HEADLESS=1; shift ;;
        --dry-run)
            DRY_RUN=1; shift ;;
        --demo)
            DEMO=1; shift ;;
        --timeout)
            [ $# -ge 2 ] || { echo "ERROR: --timeout needs a value" >&2; exit 2; }
            MISSION_TIMEOUT="$2"; shift 2 ;;
        --timeout=*)
            MISSION_TIMEOUT="${1#--timeout=}"; shift ;;
        --yes)
            ASSUME_YES=1; shift ;;
        -h|--help)
            usage; exit 0 ;;
        *)
            echo "ERROR: unknown option: $1" >&2
            usage >&2
            exit 2 ;;
    esac
done

if [ -n "$SEED" ] && ! [[ "$SEED" =~ ^[0-9]+$ ]]; then
    echo "ERROR: --seed must be a non-negative integer" >&2
    exit 2
fi
case "$WORLD_MODE" in
    room|open) ;;
    *)
        echo "ERROR: --world must be 'room' or 'open' (got: $WORLD_MODE)" >&2
        exit 2 ;;
esac
if ! [[ "$MISSION_TIMEOUT" =~ ^[0-9]+$ ]] || [ "$MISSION_TIMEOUT" -lt 60 ]; then
    echo "ERROR: --timeout must be an integer >= 60 seconds" >&2
    exit 2
fi

mkdir -p "$STATE_DIR"

# ---- single-instance lock ---------------------------------------------------
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
    echo "ERROR: another start_sim.sh is already running." >&2
    echo "       Use $ROOT/stop_sim.sh to stop it safely." >&2
    exit 1
fi

# ---- per-run log directory --------------------------------------------------
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="$ROOT/mission_logs/$STAMP"
n=2
while [ -e "$RUN_DIR" ]; do
    RUN_DIR="$ROOT/mission_logs/${STAMP}_$n"
    n=$((n + 1))
done
mkdir -p "$RUN_DIR"
: > "$RUN_DIR/summary.txt"
: > "$RUN_DIR/perf.log"
: > "$RUN_DIR/cleanup.log"

log() {
    printf '%s\n' "$*" | tee -a "$RUN_DIR/summary.txt"
}
log_file() {
    printf '%s\n' "$*" >> "$RUN_DIR/summary.txt"
}

log "================================================================================"
log "GPS SORTING SIMULATION - ONE-COMMAND LAUNCHER"
log "Started: $(date -Is)"
log "Workspace: $ROOT"
log "Logs: $RUN_DIR"
log "Mode: $([ "$HEADLESS" -eq 1 ] && echo headless || echo gui) $([ "$DEMO" -eq 1 ] && echo demo || echo normal) $([ "$DRY_RUN" -eq 1 ] && echo dry-run || true) world=$WORLD_MODE"
log "================================================================================"

PIDS=()
PGIDS=""
CLEANED=0
MISSION_PID=""
TAIL_PID=""
PERF_PID=""

save_state() {
    local tmp="$STATE_FILE.tmp.$$"
    {
        printf 'START_PID=%s\n' "$$"
        printf 'RUN_DIR=%s\n' "$RUN_DIR"
        printf 'SEED=%s\n' "${SEED:-}"
        printf 'WORLD_MODE=%s\n' "${WORLD_MODE:-}"
        printf 'WORLD=%s\n' "${WORLD:-}"
        printf 'PGIDS="%s"\n' "$PGIDS"
    } > "$tmp" && mv -f "$tmp" "$STATE_FILE"
}

fail() {
    log "ERROR: $*"
    log "See logs in: $RUN_DIR"
    cleanup
    exit 1
}

# ---- process helpers --------------------------------------------------------
start_bg() {
    local name="$1" logfile="$2"
    shift 2
    set -m
    "$@" >"$logfile" 2>&1 9>&- &
    local pid=$!
    set +m
    PIDS+=("$pid")
    PGIDS="$PGIDS $pid"
    save_state
    log "started $name (pid/pgid $pid) -> $logfile"
}

stop_group() {
    local pid="$1"
    kill -0 -- "-$pid" 2>/dev/null || return 0
    log "cleanup: SIGINT process group $pid"
    kill -INT -- "-$pid" 2>/dev/null || true
    local i
    for i in $(seq 1 40); do
        kill -0 -- "-$pid" 2>/dev/null || return 0
        sleep 0.25
    done
    log "cleanup: SIGTERM process group $pid"
    kill -TERM -- "-$pid" 2>/dev/null || true
    for i in $(seq 1 20); do
        kill -0 -- "-$pid" 2>/dev/null || return 0
        sleep 0.25
    done
    log "cleanup: SIGKILL process group $pid"
    kill -KILL -- "-$pid" 2>/dev/null || true
}

cleanup() {
    [ "$CLEANED" -eq 1 ] && return 0
    CLEANED=1
    trap '' INT TERM
    trap - EXIT
    log "================================================================================"
    log "CLEANUP: stopping simulation"
    log "================================================================================"

    if [ -n "${TAIL_PID:-}" ]; then
        kill "$TAIL_PID" 2>/dev/null || true
        wait "$TAIL_PID" 2>/dev/null || true
        TAIL_PID=""
    fi
    if [ -n "${PERF_PID:-}" ]; then
        kill "$PERF_PID" 2>/dev/null || true
        wait "$PERF_PID" 2>/dev/null || true
        PERF_PID=""
    fi

    local i
    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
        stop_group "${PIDS[$i]}"
    done

    # Catch any orphan that escaped its process group.  This is still
    # workspace-scoped and never touches unrelated ROS/Gazebo projects.
    python3 "$TOOLS/proc_guard.py" stop --grace 6 \
        > "$RUN_DIR/cleanup_guard.log" 2>&1 || true
    cat "$RUN_DIR/cleanup_guard.log" >> "$RUN_DIR/cleanup.log" 2>/dev/null || true

    ros2 daemon stop >/dev/null 2>&1 || true
    sleep 1

    local foreign
    foreign="$(python3 "$TOOLS/proc_guard.py" count-ros 2>/dev/null || echo 0)"
    if [ "${foreign:-0}" -eq 0 ]; then
        rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
        log "cleanup: Fast DDS shared memory cleared (no other ROS processes)"
    else
        log "cleanup: kept Fast DDS shared memory ($foreign other ROS process(es) running)"
    fi

    local remain
    remain="$(python3 "$TOOLS/proc_guard.py" list 2>&1 || true)"
    if printf '%s\n' "$remain" | grep -q 'NO PROJECT PROCESSES'; then
        log "CLEANUP: PASS - no project processes remain"
        printf 'CLEANUP: PASS\n' >> "$RUN_DIR/cleanup.log"
    else
        log "CLEANUP: FAIL - project processes remain:"
        printf '%s\n' "$remain" | tee -a "$RUN_DIR/cleanup.log" >> "$RUN_DIR/summary.txt"
        printf 'CLEANUP: FAIL\n' >> "$RUN_DIR/cleanup.log"
    fi

    if [ -f "$STATE_FILE" ] && grep -q "^START_PID=$$\$" "$STATE_FILE" 2>/dev/null; then
        rm -f "$STATE_FILE"
    fi
    log "Logs saved: $RUN_DIR"
}

on_signal() {
    echo
    log "Interrupt received; shutting down safely..."
    cleanup
    exit 130
}

trap cleanup EXIT
trap on_signal INT TERM
save_state

# ---- environment ------------------------------------------------------------
log "=== sourcing ROS 2 Humble, workspace and GPS local environment ==="
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash"
# shellcheck disable=SC1091
source "$TOOLS/gps_local_env.sh"
set -u

if [ -z "${ROS_DISTRO:-}" ] || [ "$ROS_DISTRO" != "humble" ]; then
    fail "ROS 2 Humble was not sourced (ROS_DISTRO=${ROS_DISTRO:-unset})"
fi
if ! ros2 pkg prefix rus2_mission >/dev/null 2>&1; then
    fail "workspace packages are not visible (run colcon build first)"
fi
log "ROS_DISTRO=$ROS_DISTRO"
log "AMENT_PREFIX_PATH includes workspace: $(printf '%s' "$AMENT_PREFIX_PATH" | grep -q "$ROOT/install" && echo yes || echo no)"

# ---- dependency checks ------------------------------------------------------
log "=== checking required commands and packages ==="
for cmd in ros2 gzserver gzclient xacro colcon python3 flock; do
    command -v "$cmd" >/dev/null 2>&1 || fail "missing command: $cmd"
done
for pkg in \
    rus2_description rus2_mission rus2_gps rus2_perception \
    gazebo_ros controller_manager robot_state_publisher \
    slam_toolbox nav2_bringup nav2_msgs robot_localization \
    geographic_msgs; do
    ros2 pkg prefix "$pkg" >/dev/null 2>&1 \
        || fail "missing ROS package: $pkg"
done
python3 - <<'PY' || fail "missing Python module (rclpy/tf2_ros/cv2/numpy/geographic_msgs)"
import cv2, numpy, rclpy, tf2_ros
import geographic_msgs.msg  # noqa: F401
PY
log "required commands/packages: OK"

if [ "$HEADLESS" -eq 0 ] && [ "$DRY_RUN" -eq 0 ]; then
    if [ -z "${DISPLAY:-}" ]; then
        fail "DISPLAY is not set. Run from a desktop terminal or use --headless."
    fi
    log "DISPLAY=$DISPLAY (Gazebo GUI enabled)"
else
    if [ "$DRY_RUN" -eq 1 ]; then
        log "dry-run: Gazebo will not be launched"
    else
        log "Gazebo GUI disabled (--headless)"
    fi
fi

# ---- world generation -------------------------------------------------------
if [ -z "$SEED" ]; then
    SEED=$(( (RANDOM << 15 | RANDOM) % 999983 + 1 ))
fi

# Both generators write a *distinct* filename prefix, so neither mode ever
# overwrites the other mode's existing worlds (or any older saved world).
if [ "$WORLD_MODE" = "room" ]; then
    GENERATOR="$TOOLS/room_worldgen.py"
    WORLD="room_random_world_seed${SEED}.world"
else
    GENERATOR="$TOOLS/worldgen.py"
    WORLD="random_world_seed${SEED}.world"
fi
MANIFEST="$WORLD_DIR/${WORLD%.world}.manifest.json"
save_state

# Runtime isolation guard: the robot must discover the world through its own
# sensors.  Fail loudly if any runtime package starts reading the offline
# world/manifest (which would be a preloaded map / object coordinates).
log "=== runtime isolation check (robot must not read offline world data) ==="
iso_hits="$(grep -rInE 'manifest\.json|room_random_world|random_world_seed' \
        "$ROOT/src/rus2_mission" "$ROOT/src/rus2_perception" \
        "$ROOT/src/rus2_gps" "$ROOT/src/rus2_description/launch" \
        2>/dev/null | grep -vE ':[0-9]+:[[:space:]]*#' || true)"
if [ -n "$iso_hits" ]; then
    printf '%s\n' "$iso_hits" | tee -a "$RUN_DIR/summary.txt"
    fail "runtime code references offline world data (manifest/path/objects); the robot must use LiDAR + SLAM + Nav2 + camera only"
fi
log "runtime isolation: PASS (no runtime package reads the offline manifest)"

log "=== generating $WORLD_MODE world (seed $SEED) ==="
if ! python3 "$GENERATOR" generate --seed "$SEED" --out-dir "$WORLD_DIR" \
        2>&1 | tee "$RUN_DIR/worldgen.log"; then
    fail "$WORLD_MODE world generation failed; see $RUN_DIR/worldgen.log"
fi
if [ ! -f "$WORLD_DIR/$WORLD" ] || [ ! -f "$MANIFEST" ]; then
    fail "world generation did not produce $WORLD / $MANIFEST"
fi

# Read targets from the manifest (single source of truth).
read -r RED_X RED_Y RED_LAT RED_LON BLUE_X BLUE_Y BLUE_LAT BLUE_LON \
    < <(python3 - "$MANIFEST" <<'PY'
import json, sys
m = json.load(open(sys.argv[1], encoding='utf-8'))
by_color = {t['color']: t for t in m['targets']}
r, b = by_color['red'], by_color['blue']
print(f"{r['x']} {r['y']} {r['lat']:.9f} {r['lon']:.9f} "
      f"{b['x']} {b['y']} {b['lat']:.9f} {b['lon']:.9f}")
PY
)
if [ -z "${RED_LAT:-}" ] || [ -z "${BLUE_LAT:-}" ]; then
    fail "could not read targets from $MANIFEST"
fi

log "=== validating generated $WORLD_MODE world ==="
if ! python3 "$GENERATOR" validate --world "$WORLD_DIR/$WORLD" \
        --manifest "$MANIFEST" > "$RUN_DIR/validation.log" 2>&1; then
    tail -30 "$RUN_DIR/validation.log" | tee -a "$RUN_DIR/summary.txt"
    fail "geometric validation failed; see $RUN_DIR/validation.log"
fi
grep -E 'VALIDATION:|world file|manifest file' "$RUN_DIR/validation.log" \
    | tee -a "$RUN_DIR/summary.txt"
grep -q 'VALIDATION: PASS' "$RUN_DIR/validation.log" \
    || fail "validation did not report PASS"

# Display the required GPS target block prominently.
log "================================================================================"
log "WORLD GENERATED SUCCESSFULLY"
log ""
log "Random Seed: $SEED"
log ""
log "RED TARGET:"
log "  Latitude:  $RED_LAT"
log "  Longitude: $RED_LON"
log "  Map (x, y): ($RED_X, $RED_Y)"
log ""
log "BLUE TARGET:"
log "  Latitude:  $BLUE_LAT"
log "  Longitude: $BLUE_LON"
log "  Map (x, y): ($BLUE_X, $BLUE_Y)"
log "================================================================================"

if [ "$DRY_RUN" -eq 1 ]; then
    log "DRY-RUN COMPLETE: $WORLD_MODE world generated + validated; not launching Gazebo."
    rm -f "$STATE_FILE"
    trap - EXIT
    exit 0
fi

# A new world file needs an install symlink before ros2 launch can see it.
if [ ! -e "$INSTALL_WORLD_DIR/$WORLD" ]; then
    log "=== new world not visible in install/; rebuilding rus2_description ==="
    if ! colcon build \
            --base-paths "$ROOT/src" \
            --build-base "$ROOT/build" \
            --install-base "$ROOT/install" \
            --packages-select rus2_description --symlink-install \
            > "$RUN_DIR/build_description.log" 2>&1; then
        tail -20 "$RUN_DIR/build_description.log" | tee -a "$RUN_DIR/summary.txt"
        fail "rus2_description build failed"
    fi
fi
# The ament symlink-install step normally creates this link.  If it did not
# (for example because an old build cache was reused), create it directly so
# Gazebo can always see the freshly generated world.
if [ ! -e "$INSTALL_WORLD_DIR/$WORLD" ]; then
    log "=== install symlink still missing; linking generated world directly ==="
    mkdir -p "$INSTALL_WORLD_DIR" || fail "cannot create $INSTALL_WORLD_DIR"
    ln -sfn "$WORLD_DIR/$WORLD" "$INSTALL_WORLD_DIR/$WORLD" \
        || fail "cannot link $WORLD into install/"
    [ -f "$MANIFEST" ] \
        && ln -sfn "$MANIFEST" "$INSTALL_WORLD_DIR/$(basename "$MANIFEST")"
fi
[ -e "$INSTALL_WORLD_DIR/$WORLD" ] \
    || fail "world is still not visible in install/: $INSTALL_WORLD_DIR/$WORLD"

# ---- safe stale-process handling -------------------------------------------
log "=== checking for stale project processes / conflicting Gazebo ==="
ros2 daemon stop >/dev/null 2>&1 || true
sleep 1

python3 "$TOOLS/proc_guard.py" stop --grace 6 \
    > "$RUN_DIR/stale_stop.log" 2>&1 || true
if ! grep -qE 'NO PROJECT PROCESSES|all project processes' \
        "$RUN_DIR/stale_stop.log"; then
    cat "$RUN_DIR/stale_stop.log" | tee -a "$RUN_DIR/summary.txt"
    fail "could not clear stale project processes"
fi
cat "$RUN_DIR/stale_stop.log" >> "$RUN_DIR/summary.txt"

python3 "$TOOLS/proc_guard.py" check-gazebo \
    > "$RUN_DIR/gazebo_check.log" 2>&1
gz_rc=$?
if [ "$gz_rc" -eq 4 ]; then
    cat "$RUN_DIR/gazebo_check.log" | tee -a "$RUN_DIR/summary.txt"
    fail "another Gazebo instance (not this project) is running. Close it first."
elif [ "$gz_rc" -eq 3 ]; then
    cat "$RUN_DIR/gazebo_check.log" | tee -a "$RUN_DIR/summary.txt"
    python3 "$TOOLS/proc_guard.py" stop --grace 6 \
        > "$RUN_DIR/stale_gazebo_stop.log" 2>&1 || true
    cat "$RUN_DIR/stale_gazebo_stop.log" >> "$RUN_DIR/summary.txt"
fi
log "stale process check: $(cat "$RUN_DIR/gazebo_check.log")"

foreign_ros="$(python3 "$TOOLS/proc_guard.py" count-ros 2>/dev/null || echo 0)"
if [ "${foreign_ros:-0}" -eq 0 ]; then
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
    log "Fast DDS shared memory: clean"
else
    log "Fast DDS shared memory: left alone ($foreign_ros other ROS process(es) running)"
fi

# ---- launch Gazebo + controllers -------------------------------------------
log "=== starting Gazebo Classic ($([ "$HEADLESS" -eq 1 ] && echo headless || echo GUI)) ==="
start_bg "gazebo" "$RUN_DIR/gazebo.log" \
    ros2 launch rus2_description gazebo.launch.py \
    world:="$WORLD" gui:="$([ "$HEADLESS" -eq 1 ] && echo false || echo true)"

python3 "$TOOLS/wait_graph.py" controllers 90 >/dev/null 2>&1 || true
controllers_active() {
    local out
    out="$(ros2 control list_controllers 2>/dev/null)" || return 1
    printf '%s\n' "$out" | grep -q 'joint_state_broadcaster.*active' &&
        printf '%s\n' "$out" | grep -q 'arm_controller.*active' &&
        printf '%s\n' "$out" | grep -q 'gripper_controller.*active'
}
log "=== waiting for controllers to become ACTIVE ==="
ctrl_ok=0
for i in $(seq 1 120); do
    if controllers_active; then ctrl_ok=1; break; fi
    sleep 1
done
if [ "$ctrl_ok" -ne 1 ]; then
    log "controllers not all active; attempting recovery"
    for c in joint_state_broadcaster arm_controller gripper_controller; do
        ros2 control set_controller_state "$c" active >/dev/null 2>&1 || true
    done
    sleep 3
    controllers_active && ctrl_ok=1
fi
[ "$ctrl_ok" -eq 1 ] || fail "controllers never became active (see $RUN_DIR/gazebo.log)"
ros2 control list_controllers 2>/dev/null | tee -a "$RUN_DIR/summary.txt"
log "controllers: ACTIVE"

python3 "$TOOLS/wait_graph.py" state 60 >/dev/null 2>&1 \
    || fail "Gazebo entity services did not appear"
log "Gazebo entity services: READY"
python3 "$TOOLS/wait_graph.py" fix 60 >/dev/null 2>&1 \
    || fail "/gps/fix did not publish"
log "Gazebo GPS (/gps/fix): READY"

# ---- SLAM + Nav2 + GPS integration ----------------------------------------
log "=== starting SLAM Toolbox + Nav2 ==="
start_bg "nav2" "$RUN_DIR/nav.log" \
    ros2 launch rus2_description navigation.launch.py
log "=== starting navsat_transform_node + map bridge ==="
start_bg "navsat" "$RUN_DIR/navsat.log" \
    ros2 launch rus2_gps navsat.launch.py

log "=== waiting for map -> base_footprint TF ==="
tf_ok="$(python3 "$TOOLS/wait_graph.py" tf 300 2>/dev/null || true)"
log "map -> base_footprint: $tf_ok"
[ "$tf_ok" = "OK" ] || fail "SLAM TF never became available (see $RUN_DIR/nav.log)"

log "=== waiting for Nav2 managed nodes ==="
nav2_ok=0
for i in $(seq 1 180); do
    if grep -q 'Managed nodes are active' "$RUN_DIR/nav.log" 2>/dev/null; then
        nav2_ok=1; break
    fi
    if grep -q 'process has died' "$RUN_DIR/nav.log" 2>/dev/null; then
        break
    fi
    sleep 1
done
[ "$nav2_ok" -eq 1 ] || fail "Nav2 did not become active (see $RUN_DIR/nav.log)"
log "Nav2: ACTIVE"

# ---- perception -------------------------------------------------------------
log "=== starting camera perception / OpenCV detector ==="
start_bg "perception" "$RUN_DIR/perception.log" \
    ros2 launch rus2_perception perception.launch.py

topic_ready() {
    ros2 topic list 2>/dev/null | grep -qx "$1"
}
log "=== waiting for perception topics ==="
topics_ok=0
for i in $(seq 1 90); do
    if topic_ready /camera/image_raw \
        && topic_ready /detected_objects/red \
        && topic_ready /detected_objects/blue; then
        topics_ok=1
        break
    fi
    sleep 1
done
[ "$topics_ok" -eq 1 ] || fail "perception topics did not appear (see $RUN_DIR/perception.log)"
log "perception: READY"

log "=== waiting for mission actions and /fromLL service ==="
actions_ok=0
fromll_ok=0
for i in $(seq 1 120); do
    action_list="$(ros2 action list 2>/dev/null || true)"
    if printf '%s\n' "$action_list" | grep -q '/navigate_to_pose' \
        && printf '%s\n' "$action_list" | grep -q 'follow_joint_trajectory'; then
        actions_ok=1
    fi
    service_list="$(ros2 service list 2>/dev/null || true)"
    if printf '%s\n' "$service_list" | grep -q 'fromLL'; then
        fromll_ok=1
    fi
    [ "$actions_ok" -eq 1 ] && [ "$fromll_ok" -eq 1 ] && break
    sleep 1
done
[ "$actions_ok" -eq 1 ] || fail "Nav2/arm action servers did not appear"
[ "$fromll_ok" -eq 1 ] || fail "/fromLL service did not appear (is navsat running?)"
log "actions: READY"
log "/fromLL: READY"

log "================================================================================"
log "ALL SYSTEMS READY"
log "World mode: $WORLD_MODE ($WORLD); offline validation only."
log "Robot runtime input: GPS lat/lon targets only (no manifest/map/path/object data)."
log "Gazebo, controllers, SLAM, Nav2, GPS integration and perception are running."
log "================================================================================"

# ---- interactive GPS input + validation ------------------------------------
ask_number() {
    local prompt="$1" min="$2" max="$3" value
    while :; do
        read -r -p "$prompt" value || return 1
        value="${value//[[:space:]]/}"
        if ! [[ "$value" =~ ^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$ ]]; then
            echo "  Invalid number. Please enter a decimal value." >&2
            continue
        fi
        if ! python3 -c 'import sys; v=float(sys.argv[1]); sys.exit(0 if float(sys.argv[2]) <= v <= float(sys.argv[3]) else 1)' \
                "$value" "$min" "$max"; then
            echo "  Out of range ($min .. $max). Please re-enter." >&2
            continue
        fi
        ASK_VALUE="$value"
        return 0
    done
}

prompt_pair() {
    local color="$1" exp_lat="$2" exp_lon="$3" exp_x="$4" exp_y="$5"
    local lat lon out rc x y dist answer
    while :; do
        ask_number "$color Target Latitude: " -90 90 || return 1
        lat="$ASK_VALUE"
        ask_number "$color Target Longitude: " -180 180 || return 1
        lon="$ASK_VALUE"
        out="$(timeout 60 ros2 run rus2_gps gps_roundtrip \
            --lat "$lat" --lon "$lon" 2>&1)"
        rc=$?
        if [ "$rc" -ne 0 ]; then
            echo "  ERROR: GPS conversion failed (exit $rc)." >&2
            printf '%s\n' "$out" | tail -6 >&2
            echo "  Please re-enter the $color target." >&2
            continue
        fi
        x="$(printf '%s\n' "$out" | sed -n 's/.*x=\([-+0-9.eE]*\).*/\1/p' | head -1)"
        y="$(printf '%s\n' "$out" | sed -n 's/.*y=\([-+0-9.eE]*\).*/\1/p' | head -1)"
        if [ -z "$x" ] || [ -z "$y" ]; then
            echo "  ERROR: could not parse the /fromLL response." >&2
            printf '%s\n' "$out" | tail -6 >&2
            echo "  Please re-enter the $color target." >&2
            continue
        fi
        if ! python3 -c 'import sys; x=float(sys.argv[1]); y=float(sys.argv[2]); sys.exit(0 if abs(x) <= 9.5 and abs(y) <= 9.5 else 1)' \
                "$x" "$y"; then
            echo "  ERROR: this maps outside the 20x20 m world at ($x, $y)." >&2
            echo "  Please re-enter the $color target." >&2
            continue
        fi
        dist="$(python3 -c 'import math,sys; print(f"{math.hypot(float(sys.argv[1])-float(sys.argv[3]), float(sys.argv[2])-float(sys.argv[4])):.3f}")' \
            "$x" "$y" "$exp_x" "$exp_y")"
        echo "  -> map (x=$x, y=$y); $dist m from the generated $color target"
        if python3 -c 'import sys; sys.exit(0 if float(sys.argv[1]) > 2.0 else 1)' "$dist"; then
            echo "  WARNING: this is more than 2 m from the generated target."
            echo "           Generated $color target: lat=$exp_lat lon=$exp_lon (map $exp_x, $exp_y)"
            if [ "$ASSUME_YES" -eq 1 ]; then
                echo "  --yes: accepting this coordinate."
            else
                read -r -p "  Use this coordinate anyway? [y/N] " answer || return 1
                case "$answer" in
                    y|Y|yes|YES) ;;
                    *) echo "  Please re-enter the $color target." >&2; continue ;;
                esac
            fi
        fi
        IN_LAT="$lat"
        IN_LON="$lon"
        IN_X="$x"
        IN_Y="$y"
        return 0
    done
}

log "=== manual GPS target entry ==="
log "Enter the Red target, then the Blue target, exactly as shown above."
log "Invalid values are rejected and asked again."

while :; do
    prompt_pair "Red" "$RED_LAT" "$RED_LON" "$RED_X" "$RED_Y" \
        || fail "GPS input closed"
    RED_LAT_IN="$IN_LAT"; RED_LON_IN="$IN_LON"
    RED_X_IN="$IN_X"; RED_Y_IN="$IN_Y"

    prompt_pair "Blue" "$BLUE_LAT" "$BLUE_LON" "$BLUE_X" "$BLUE_Y" \
        || fail "GPS input closed"
    BLUE_LAT_IN="$IN_LAT"; BLUE_LON_IN="$IN_LON"
    BLUE_X_IN="$IN_X"; BLUE_Y_IN="$IN_Y"
    break
done

log "input accepted:"
log "  RED  lat=$RED_LAT_IN lon=$RED_LON_IN -> map ($RED_X_IN, $RED_Y_IN)"
log "  BLUE lat=$BLUE_LAT_IN lon=$BLUE_LON_IN -> map ($BLUE_X_IN, $BLUE_Y_IN)"
printf '%s %s\n%s %s\n' \
    "$RED_LAT_IN" "$RED_LON_IN" "$BLUE_LAT_IN" "$BLUE_LON_IN" \
    > "$RUN_DIR/targets.txt"
{
    printf 'seed=%s\nworld_mode=%s\nworld=%s\n' "$SEED" "$WORLD_MODE" "$WORLD"
    printf 'red_lat=%s\nred_lon=%s\n' "$RED_LAT_IN" "$RED_LON_IN"
    printf 'blue_lat=%s\nblue_lon=%s\n' "$BLUE_LAT_IN" "$BLUE_LON_IN"
    printf 'red_map=%s,%s\n' "$RED_X_IN" "$RED_Y_IN"
    printf 'blue_map=%s,%s\n' "$BLUE_X_IN" "$BLUE_Y_IN"
} > "$RUN_DIR/run_info.txt"

# ---- performance sampler ----------------------------------------------------
perf_monitor() {
    # Do not let this long-lived helper (or its sleep child) inherit the
    # launcher lock, otherwise the next run can see a false "already running".
    exec 9>&-
    while :; do
        local ts rtf cpu
        ts="$(date +%s)"
        rtf="$(timeout 3 gz stats -d 1 2>/dev/null | tail -1)"
        cpu="$(ps -eo pcpu=,comm= --sort=-pcpu | awk 'NR<=5 {printf "%s=%s ",$2,$1}')"
        printf '%s RTF[%s] CPU[%s]\n' "$ts" "$rtf" "$cpu" >> "$RUN_DIR/perf.log"
        sleep 30
    done
}
perf_monitor &
PERF_PID=$!

# ---- mission ----------------------------------------------------------------
log "=== starting autonomous GPS mission ==="
log "targets (the only world information given to the robot):"
cat "$RUN_DIR/targets.txt" | tee -a "$RUN_DIR/summary.txt"

set -m
ros2 run rus2_mission gps_mission_node --ros-args \
    -p use_sim_time:=true \
    -p staging_dist:=0.75 \
    -p grasp_dist:=0.44 \
    -p grasp_bias:=0.013 \
    -p verify:=true \
    < "$RUN_DIR/targets.txt" > "$RUN_DIR/mission.log" 2>&1 9>&- &
MISSION_PID=$!
set +m
PIDS+=("$MISSION_PID")
PGIDS="$PGIDS $MISSION_PID"
save_state
log "mission node pid/pgid: $MISSION_PID"

# Mirror mission output to this terminal while also keeping mission.log.
tail -n +1 -F --pid="$MISSION_PID" "$RUN_DIR/mission.log" 2>/dev/null 9>&- &
TAIL_PID=$!

mission_start=$SECONDS
mission_timed_out=0
while kill -0 "$MISSION_PID" 2>/dev/null; do
    if grep -q 'MISSION DONE' "$RUN_DIR/mission.log" 2>/dev/null; then
        for i in $(seq 1 60); do
            kill -0 "$MISSION_PID" 2>/dev/null || break
            sleep 0.5
        done
        break
    fi
    if [ $((SECONDS - mission_start)) -ge "$MISSION_TIMEOUT" ]; then
        mission_timed_out=1
        break
    fi
    sleep 2
done

if kill -0 "$MISSION_PID" 2>/dev/null; then
    if [ "$mission_timed_out" -eq 1 ]; then
        log "mission wall-clock timeout after ${MISSION_TIMEOUT}s; stopping mission"
    else
        log "mission still running after MISSION DONE; stopping it"
    fi
    stop_group "$MISSION_PID"
fi
wait "$MISSION_PID" 2>/dev/null
mission_rc=$?
if [ -n "${TAIL_PID:-}" ]; then
    kill "$TAIL_PID" 2>/dev/null || true
    wait "$TAIL_PID" 2>/dev/null || true
    TAIL_PID=""
fi
log "mission node exit code: $mission_rc"
[ "$mission_timed_out" -eq 0 ] || log "MISSION RESULT: TIMEOUT"

# ---- evidence / final verification -----------------------------------------
log "=== mission progress (key lines) ==="
grep -nE 'GPS MISSION|GPS target|GPS_SCAN|GPS TARGET|GPS_NAV|nav result|TARGET |ALIGN|GRASP|CARRY|VERIFY|MISSION DONE|failed|not detected|not visible|could not|IK unreachable|REJECTED|error' \
    "$RUN_DIR/mission.log" 2>/dev/null | tail -180 | tee -a "$RUN_DIR/summary.txt"
log "=== mission tail ==="
tail -12 "$RUN_DIR/mission.log" 2>/dev/null | tee -a "$RUN_DIR/summary.txt"

log "=== GPS roundtrip after mission ==="
gps_after_rc=1
for gps_try in 1 2; do
    : > "$RUN_DIR/gps_after.log"
    timeout 75 ros2 run rus2_gps gps_roundtrip \
        --lat 23.8103000 --lon 90.4125000 --expect-x 0 --expect-y 0 \
        > "$RUN_DIR/gps_after.log" 2>&1
    gps_after_rc=$?
    if [ "$gps_after_rc" -eq 0 ] \
            && grep -q 'RESULT: PASS' "$RUN_DIR/gps_after.log"; then
        break
    fi
    log "GPS roundtrip attempt $gps_try failed (exit $gps_after_rc); retrying..."
    sleep 3
done
cat "$RUN_DIR/gps_after.log" | tee -a "$RUN_DIR/summary.txt"

log "=== performance summary ==="
python3 - "$RUN_DIR/perf.log" <<'PY' 2>&1 | tee -a "$RUN_DIR/summary.txt"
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
tail -3 "$RUN_DIR/perf.log" 2>/dev/null | tee -a "$RUN_DIR/summary.txt"

pass=1
grep -q 'MISSION DONE' "$RUN_DIR/mission.log" 2>/dev/null || pass=0
grep -q "sorted: \['red', 'blue'\]\|sorted: \['blue', 'red'\]" \
    "$RUN_DIR/mission.log" 2>/dev/null || pass=0
for c in gps_target_1 gps_target_2; do
    grep -q "GPS_SCAN\[$c\]" "$RUN_DIR/mission.log" 2>/dev/null || pass=0
done
grep -q 'CARRY(red) side=-1' "$RUN_DIR/mission.log" 2>/dev/null || pass=0
grep -q 'CARRY(blue) side=+1' "$RUN_DIR/mission.log" 2>/dev/null || pass=0
grep -q 'VERIFY(red) placed.*flat=YES' "$RUN_DIR/mission.log" 2>/dev/null || pass=0
grep -q 'VERIFY(blue) placed.*flat=YES' "$RUN_DIR/mission.log" 2>/dev/null || pass=0
grep -q 'RESULT: PASS' "$RUN_DIR/gps_after.log" 2>/dev/null || pass=0
[ "$mission_timed_out" -eq 0 ] || pass=0

log "================================================================================"
if [ "$pass" -eq 1 ]; then
    log "MISSION COMPLETE"
    log "Red box:  LIFTED, carried right, placed flat=YES"
    log "Blue box: LIFTED, carried left, placed flat=YES"
    log "GPS /fromLL after mission: PASS"
    log "RESULT: PASS"
    printf 'PASS\n' > "$RUN_DIR/RESULT.txt"
else
    log "MISSION FAILED"
    log "RESULT: FAIL"
    printf 'FAIL\n' > "$RUN_DIR/RESULT.txt"
fi
log "Logs: $RUN_DIR"
log "================================================================================"

# ---- demo hold / normal shutdown -------------------------------------------
if [ "$DEMO" -eq 1 ]; then
    log "DEMO MODE: Gazebo and the simulation are still running."
    log "Inspect the final bucket contents, then press Enter to shut down."
    if [ -t 0 ]; then
        read -r -p "Press Enter to shut down safely... " _ || true
    elif [ -n "${DEMO_HOLD_SECONDS:-}" ]; then
        log "stdin is not a terminal; holding for ${DEMO_HOLD_SECONDS}s (DEMO_HOLD_SECONDS)"
        sleep "$DEMO_HOLD_SECONDS"
    else
        log "stdin is not a terminal; press Ctrl+C to shut down (or set DEMO_HOLD_SECONDS)."
        while :; do sleep 60; done
    fi
fi

cleanup
if [ "$pass" -eq 1 ]; then
    exit 0
fi
exit 1
