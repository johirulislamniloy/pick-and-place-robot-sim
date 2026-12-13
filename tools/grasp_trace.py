#!/usr/bin/env python3
"""High-rate grasp tracer.

Polls /get_entity_state (gazebo_msgs) at ~25 Hz while running a full
hover -> approach -> close -> lift sequence, so short slips are visible.
(Note: /model_states and /link_states only publish at 1 Hz.)

Usage:
    python3 tools/grasp_trace.py <box> <close_target> [out_csv]
"""
import csv
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.srv import GetEntityState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']

HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT1 = [0.0, 1.085, 1.045, 1.01]
LIFT2 = [0.0, 0.93, 1.05, 1.16]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Tracer(Node):
    def __init__(self, box):
        super().__init__('grasp_trace')
        self.box = box
        self.rows = []
        self.j = {}
        self.cli = self.create_client(GetEntityState, '/get_entity_state')
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.t0 = time.time()

    def on_js(self, m):
        d = {n: (p, e) for n, p, e in zip(m.name, m.position, m.effort)}
        if 'left_finger_joint' in d:
            self.j['lp'], self.j['le'] = d['left_finger_joint']
            self.j['rp'], self.j['re'] = d['right_finger_joint']

    def box_pose(self):
        req = GetEntityState.Request()
        req.name = self.box
        req.reference_frame = 'world'
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=0.3)
        res = fut.result()
        if res is None or not res.success:
            return None
        return res.state.pose

    def sample(self, label):
        p = self.box_pose()
        if p is None:
            return
        self.rows.append((
            time.time() - self.t0, label,
            p.position.x, p.position.y, p.position.z,
            math.degrees(yaw_of(p.orientation)),
            self.j.get('lp', float('nan')),
            self.j.get('rp', float('nan')),
            self.j.get('le', float('nan')),
            self.j.get('re', float('nan')),
        ))


class Arms:
    def __init__(self, node):
        self.node = node
        self.arm = ActionClient(node, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(node, FollowJointTrajectory,
                                 '/gripper_controller/follow_joint_trajectory')

    def send(self, client, names, pos, secs):
        client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in pos]
        pt.time_from_start.sec = int(secs)
        pt.time_from_start.nanosec = int((secs % 1.0) * 1e9)
        goal.trajectory.points = [pt]
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, fut)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print('  goal REJECTED')
            return
        res = gh.get_result_async()
        last = 0.0
        while not res.done():
            rclpy.spin_once(self.node, timeout_sec=0.002)
            if time.time() - last >= 0.04:
                last = time.time()
                self.node.sample('motion')
        if res.result() is not None:
            print('  arm result code:', res.result().result.error_code)


def main():
    box = sys.argv[1] if len(sys.argv) > 1 else 'red_box'
    close = float(sys.argv[2]) if len(sys.argv) > 2 else 0.022
    out = sys.argv[3] if len(sys.argv) > 3 else f'/tmp/opencode/rus2_test/trace_{box}_{close}.csv'

    rclpy.init()
    n = Tracer(box)
    a = Arms(n)
    n.cli.wait_for_service(timeout_sec=5.0)
    for _ in range(30):
        rclpy.spin_once(n, timeout_sec=0.02)

    import subprocess
    def settle(sec=1.0):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.01)

    print(f'[trace] box={box} close={close}')
    print('[1] hover'); a.send(a.arm, ARM, HOVER, 6); settle(2)
    print('[2] open'); a.send(a.grip, GRIP, [0.0, 0.0], 2); settle(1)
    print('[3] place'); subprocess.run(['python3', 'tools/box_tool.py', 'place', box], check=False); settle(2)
    print('[4] approach'); a.send(a.arm, ARM, GRASP, 6); settle(2)
    n.sample('approach'); settle(1); n.sample('approach')

    print('[5] close'); a.send(a.grip, GRIP, [close, close], 2); settle(1)
    for _ in range(5):
        n.sample('hold'); settle(0.4)

    print('[6] lift1'); a.send(a.arm, ARM, LIFT1, 8); settle(1)
    n.sample('lift1'); settle(0.5); n.sample('lift1')
    print('[7] lift2'); a.send(a.arm, ARM, LIFT2, 8); settle(1)
    n.sample('lift2'); settle(0.5); n.sample('lift2')
    print('[8] hold high'); settle(2)
    for _ in range(3):
        n.sample('final'); settle(0.4)

    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'phase', 'bx', 'by', 'bz', 'byaw', 'lp', 'rp', 'le', 're'])
        w.writerows(n.rows)

    print(f'[trace] {len(n.rows)} samples -> {out}')
    # per-phase summary
    phases = {}
    for r in n.rows:
        phases.setdefault(r[1], []).append(r)
    for ph, rs in phases.items():
        zs = [r[4] for r in rs]
        print(f'  {ph:9s} n={len(rs):3d} z[min={min(zs):.4f} max={max(zs):.4f} '
              f'end={zs[-1]:.4f}] lp[min={min(r[6] for r in rs):.4f} '
              f'max={max(r[6] for r in rs):.4f}]')
    zs = [r[4] for r in n.rows]
    print(f'[summary] box z overall min={min(zs):.4f} max={max(zs):.4f}')
    print(f'[summary] finger effort max |L|={max(abs(r[8]) for r in n.rows):.3f} '
          f'|R|={max(abs(r[9]) for r in n.rows):.3f}')

    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
