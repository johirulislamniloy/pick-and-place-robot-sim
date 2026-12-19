#!/usr/bin/env bash
# =============================================================================
# stop_sim.sh - safely stop the rus2 simulation started by start_sim.sh
# =============================================================================
#
#   ~/rus2_ws2/stop_sim.sh          # ask the running launcher to clean up
#   ~/rus2_ws2/stop_sim.sh --force  # also stop stale project processes when
#                                   # no launcher is running
#
# Only workspace-owned processes are touched (see tools/proc_guard.py).
# Unrelated ROS/Gazebo projects and OpenCode are never signalled.
# =============================================================================
set -u -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOOLS="$ROOT/tools"
STATE_DIR="$HOME/.cache/rus2_sim"
STATE_FILE="$STATE_DIR/current.env"
FORCE=0

while [ $# -gt 0 ]; do
    case "$1" in
        --force) FORCE=1; shift ;;
        -h|--help)
            sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'
            exit 0 ;;
        *)
            echo "ERROR: unknown option: $1" >&2
            exit 2 ;;
    esac
done

START_PID=""
RUN_DIR=""
if [ -f "$STATE_FILE" ]; then
    # shellcheck disable=SC1090
    source "$STATE_FILE"
fi

# 1) If the launcher is alive, let its own trap perform the graceful cleanup
#    (it owns the process groups and writes the cleanup log).
if [ -n "${START_PID:-}" ] && kill -0 "$START_PID" 2>/dev/null; then
    echo "Stopping start_sim.sh (PID $START_PID, logs ${RUN_DIR:-unknown})..."
    kill -INT "$START_PID" 2>/dev/null || true
    for i in $(seq 1 120); do
        kill -0 "$START_PID" 2>/dev/null || break
        sleep 0.5
    done
    if kill -0 "$START_PID" 2>/dev/null; then
        echo "Launcher still alive after SIGINT; sending SIGTERM..."
        kill -TERM "$START_PID" 2>/dev/null || true
        for i in $(seq 1 40); do
            kill -0 "$START_PID" 2>/dev/null || break
            sleep 0.5
        done
    fi
    if kill -0 "$START_PID" 2>/dev/null; then
        echo "Launcher still alive after SIGTERM; sending SIGKILL..."
        kill -KILL "$START_PID" 2>/dev/null || true
        sleep 1
    fi
else
    if [ -f "$STATE_FILE" ]; then
        echo "Stored launcher PID is no longer running; checking for stale project processes."
        rm -f "$STATE_FILE"
    else
        echo "No active start_sim.sh state file found."
    fi

    stale="$(python3 "$TOOLS/proc_guard.py" list 2>/dev/null || true)"
    if printf '%s\n' "$stale" | grep -q 'NO PROJECT PROCESSES'; then
        echo "No project processes are running."
    elif [ "$FORCE" -eq 1 ]; then
        python3 "$TOOLS/proc_guard.py" stop --grace 8
    else
        echo "Stale project-owned process(es) found:"
        printf '%s\n' "$stale"
        echo "Run '$ROOT/stop_sim.sh --force' to stop only these workspace processes."
        exit 1
    fi
fi

# 2) Final guard pass for any orphaned project process.
python3 "$TOOLS/proc_guard.py" stop --grace 8 >/dev/null 2>&1 || true
remaining="$(python3 "$TOOLS/proc_guard.py" list 2>/dev/null || true)"
echo
if printf '%s\n' "$remaining" | grep -q 'NO PROJECT PROCESSES'; then
    echo "CLEANUP: PASS - no project processes remain."
    if [ -n "${RUN_DIR:-}" ] && [ -d "$RUN_DIR" ]; then
        echo "Logs: $RUN_DIR"
    fi
    exit 0
else
    echo "CLEANUP: WARNING - project processes still present:"
    printf '%s\n' "$remaining"
    exit 1
fi
