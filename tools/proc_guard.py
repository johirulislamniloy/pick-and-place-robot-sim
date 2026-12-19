#!/usr/bin/env python3
"""Project-scoped process guard for the rus2 GPS simulation.

This helper deliberately never uses broad ``pkill`` patterns.  It identifies
processes that belong to THIS workspace (``/home/ubuntu/rus2_ws2``) by their
command line, executable name and working directory, and only ever signals
those PIDs (plus their descendants).  Unrelated ROS/Gazebo projects are left
alone.

Commands
--------
list            Show project-owned processes.  Exit 0 if none, 3 if any.
stop            Gracefully stop project-owned processes (SIGINT -> SIGTERM
                -> SIGKILL) and verify they are gone.
check-gazebo    Exit 0 when no Gazebo runs, 3 when only stale project Gazebo
                runs, 4 when a foreign Gazebo (another project) is running.
count-ros       Print the number of non-project ROS processes still alive.
"""
import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path

WORKSPACE = str(Path(__file__).resolve().parents[1])

# Executables that belong to the simulation stack.  Linux truncates comm to
# 15 characters, so both the long and truncated forms are listed.
ROS_COMMS = {
    'ros2', 'python', 'python3', 'ruby',
    'robot_state_pub', 'spawn_entity',
    'async_slam_tool', 'slam_toolbox',
    'navsat_transfor', 'map_odom_bridge',
    'controller_serv', 'controller_mana', 'ros2_control_node',
    'planner_server', 'bt_navigator', 'smoother_server',
    'behavior_server', 'waypoint_follow', 'lifecycle_manag',
    'velocity_smooth', 'nav2_controller', 'nav2_planner',
    'nav2_bt_navigator', 'nav2_behaviors', 'nav2_smoother',
    'nav2_waypoint_fol', 'nav2_lifecycle_man',
    'color_detector', 'gps_mission_nod', 'mission_node',
    'gps_roundtrip', 'wait_graph',
}
GAZEBO_COMMS = {'gzserver', 'gzclient'}
PROJECT_TOKENS = (
    'rus2_mission', 'rus2_gps', 'rus2_perception', 'rus2_description',
    'gps_mission_node', 'map_odom_bridge', 'color_detector',
    'gps_roundtrip', 'wait_graph.py',
)
PROJECT_SCRIPTS = (
    'gps_mission_node.py', 'mission_node.py', 'map_odom_bridge.py',
    'color_detector.py', 'gps_roundtrip.py', 'wait_graph.py',
    'robot_state_publisher', 'spawn_entity.py',
)
WORLD_TOKENS = ('random_world_seed', 'room_random_world', 'room_world',
                'gps_test_world', 'test_world')
# Never treat shells, editors, pagers or log followers as project processes.
IGNORE_COMMS = {
    'bash', 'sh', 'dash', 'zsh', 'fish', 'sudo', 'su',
    'grep', 'rg', 'ag', 'sed', 'awk', 'less', 'more', 'head', 'tail',
    'vim', 'vi', 'nano', 'emacs', 'code', 'codium',
    'opencode', 'ai.opencode', 'node', 'npm', 'python3.10-config',
}


def _read_text(path):
    try:
        with open(path, 'rb') as fh:
            return fh.read().decode('utf-8', 'replace')
    except OSError:
        return ''


def read_proc(pid):
    base = f'/proc/{pid}'
    stat = _read_text(base + '/stat')
    if not stat:
        return None
    # comm may contain spaces/parentheses: split after the last ')'.
    try:
        rest = stat[stat.rindex(')') + 2:].split()
        state, ppid, pgrp, session = rest[0], int(rest[1]), int(rest[2]), int(rest[3])
    except (ValueError, IndexError):
        return None
    comm = stat[stat.index('(') + 1:stat.rindex(')')]
    cmdline = [p for p in _read_text(base + '/cmdline').split('\0') if p]
    try:
        cwd = os.readlink(base + '/cwd')
    except OSError:
        cwd = ''
    return {
        'pid': int(pid),
        'ppid': ppid,
        'pgrp': pgrp,
        'session': session,
        'state': state,
        'comm': comm,
        'cmdline': cmdline,
        'text': ' '.join(cmdline),
        'cwd': cwd,
    }


def all_procs():
    procs = {}
    for name in os.listdir('/proc'):
        if name.isdigit():
            info = read_proc(int(name))
            if info is not None:
                procs[info['pid']] = info
    return procs


def ancestors(pid, procs):
    out = set()
    while pid and pid in procs and pid not in out:
        out.add(pid)
        pid = procs[pid]['ppid']
    return out


def _under_workspace(path):
    return bool(path) and (path == WORKSPACE or path.startswith(WORKSPACE + os.sep))


def is_project(info, self_pid, protected):
    pid = info['pid']
    if pid <= 1 or pid == self_pid or pid in protected:
        return False
    comm = info['comm']
    text = info['text']
    if comm in IGNORE_COMMS:
        return False
    if 'proc_guard.py' in text:
        return False
    if 'opencode' in text.lower() or 'opencode' in comm.lower():
        return False

    # Gazebo: only ours when it references this workspace or one of our worlds.
    if comm in GAZEBO_COMMS:
        return (WORKSPACE in text
                or _under_workspace(info['cwd'])
                or any(tok in text for tok in WORLD_TOKENS))

    # ROS nodes / launch processes / Python nodes.
    if comm in ROS_COMMS:
        if WORKSPACE in text:
            return True
        if any(tok in text for tok in PROJECT_TOKENS):
            return True
        if comm in ('python', 'python3') and any(s in text for s in PROJECT_SCRIPTS):
            return True
        if comm not in ('ros2', 'python', 'python3', 'ruby'):
            # nav2/slam/controller nodes launched from this workspace.
            if _under_workspace(info['cwd']):
                return True
        return False
    return False


def project_processes(procs=None, self_pid=None):
    procs = procs or all_procs()
    self_pid = self_pid or os.getpid()
    protected = ancestors(self_pid, procs)
    direct = {pid for pid, info in procs.items()
              if is_project(info, self_pid, protected)}
    if not direct:
        return {}
    # Include descendants of matched processes (e.g. nav2 children).
    children = {}
    for info in procs.values():
        children.setdefault(info['ppid'], []).append(info['pid'])
    out = set(direct)
    stack = list(direct)
    while stack:
        pid = stack.pop()
        for child in children.get(pid, []):
            if child in protected or child in out:
                continue
            out.add(child)
            stack.append(child)
    return {pid: procs[pid] for pid in sorted(out)}


def gazebo_processes(procs=None):
    procs = procs or all_procs()
    return {pid: info for pid, info in procs.items()
            if info['comm'] in GAZEBO_COMMS}


def count_foreign_ros(procs=None, self_pid=None):
    procs = procs or all_procs()
    self_pid = self_pid or os.getpid()
    protected = ancestors(self_pid, procs)
    ours = set(project_processes(procs, self_pid))
    n = 0
    for pid, info in procs.items():
        if pid in ours or pid in protected or pid <= 1:
            continue
        if info['comm'] in IGNORE_COMMS:
            continue
        if 'proc_guard.py' in info['text']:
            continue
        if (info['comm'] in ROS_COMMS or info['comm'] in GAZEBO_COMMS
                or '/opt/ros/humble' in info['text']
                or '/home/ubuntu/ros_gps_local' in info['text']):
            n += 1
    return n


def print_table(rows):
    if not rows:
        print('NO PROJECT PROCESSES')
        return
    print(f'{"PID":>8}  {"PPID":>8}  {"PGID":>8}  COMMAND')
    for info in rows:
        cmd = ' '.join(info['cmdline']) or f'[{info["comm"]}]'
        if len(cmd) > 160:
            cmd = cmd[:157] + '...'
        print(f'{info["pid"]:8d}  {info["ppid"]:8d}  '
              f'{info["pgrp"]:8d}  {cmd}')


def cmd_list(args):
    procs = project_processes()
    rows = list(procs.values())
    if args.json:
        print(json.dumps([{k: v for k, v in info.items() if k != 'text'}
                          for info in rows], indent=2))
    else:
        print_table(rows)
    return 3 if rows else 0


def _alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _signal_many(pids, sig):
    sent = []
    for pid in pids:
        if pid <= 1 or pid == os.getpid():
            continue
        try:
            os.kill(pid, sig)
            sent.append(pid)
        except OSError:
            pass
    return sent


def cmd_stop(args):
    procs = project_processes()
    if not procs:
        print('NO PROJECT PROCESSES')
        return 0
    rows = list(procs.values())
    # Children first, so parents cannot respawn them.
    pids = [info['pid'] for info in sorted(
        rows, key=lambda i: (-i['ppid'], i['pid']))]
    print_table(rows)
    print(f'stopping {len(pids)} project process(es) with SIGINT')
    _signal_many(pids, signal.SIGINT)
    deadline = time.time() + args.grace
    while time.time() < deadline:
        if not project_processes():
            print('all project processes exited after SIGINT')
            return 0
        time.sleep(0.2)
    remaining = project_processes()
    if remaining:
        print('SIGTERM for remaining project processes')
        _signal_many([i['pid'] for i in remaining.values()], signal.SIGTERM)
        deadline = time.time() + args.term_grace
        while time.time() < deadline:
            if not project_processes():
                print('all project processes exited after SIGTERM')
                return 0
            time.sleep(0.2)
    remaining = project_processes()
    if remaining:
        print('SIGKILL for remaining project processes')
        _signal_many([i['pid'] for i in remaining.values()], signal.SIGKILL)
        time.sleep(0.5)
    remaining = project_processes()
    if remaining:
        print('WARNING: project processes still present:')
        print_table(list(remaining.values()))
        return 1
    print('all project processes stopped')
    return 0


def cmd_check_gazebo(args):
    procs = all_procs()
    gz = gazebo_processes(procs)
    if not gz:
        print('NO GAZEBO PROCESSES')
        return 0
    self_pid = os.getpid()
    protected = ancestors(self_pid, procs)
    stale = {pid: info for pid, info in gz.items()
             if is_project(info, self_pid, protected)}
    foreign = {pid: info for pid, info in gz.items() if pid not in stale}
    if stale:
        print('STALE PROJECT GAZEBO:')
        print_table(list(stale.values()))
    if foreign:
        print('FOREIGN GAZEBO (another project):')
        print_table(list(foreign.values()))
        return 4
    return 3


def cmd_count_ros(args):
    print(count_foreign_ros())
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    ls = sub.add_parser('list')
    ls.add_argument('--json', action='store_true')
    ls.set_defaults(func=cmd_list)

    st = sub.add_parser('stop')
    st.add_argument('--grace', type=float, default=8.0)
    st.add_argument('--term-grace', type=float, default=4.0)
    st.set_defaults(func=cmd_stop)

    cg = sub.add_parser('check-gazebo')
    cg.set_defaults(func=cmd_check_gazebo)

    cr = sub.add_parser('count-ros')
    cr.set_defaults(func=cmd_count_ros)

    args = p.parse_args()
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
