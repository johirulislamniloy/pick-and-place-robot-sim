#!/usr/bin/env python3
"""Instrumented grasp/lift probe.

Runs a full hover -> approach -> close -> lift sequence while recording
box pose (x, y, z, yaw), finger positions and finger efforts. Designed as
diagnostic evidence for Method A (real contact-physics) grasping.

Usage:
    python3 tools/grasp_probe.py <box_name> <close_target> [out_csv]

Example:
    python3 tools/grasp_probe.py red_box 0.022
"""
import csv
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint',
              'elbow_joint', 'wrist_joint']
GRIP_JOINTS = ['left_finger_joint', 'right_finger_joint']

HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT1 = [0.0, 1.085, 1.045, 1.01]
LIFT2 = [0.0, 0.93, 1.05, 1.16]


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Probe(Node):
    def __init__(self, box):
        super().__init__('grasp_probe')
        self.box = box
        self.t0 = time.time()
        self.rows = []
        self._last = {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.create_subscription(ModelStates, '/model_states', self.on_ms, 50)

    def on_js(self, msg):
        d = {n: (p, e) for n, p, e in zip(msg.name, msg.position, msg.effort)}
        if 'left_finger_joint' in d and 'right_finger_joint' in d:
            self._last['lp'], self._last['le'] = d['left_finger_joint']
            self._last['rp'], self._last['re'] = d['right_finger_joint']

    def on_ms(self, msg):
        if self.box not in msg.name:
            return
        i = msg.name.index(self.box)
        p = msg.pose[i]
        self._last['bx'], self._last['by'] = p.position.x, p.position.y
        self._last['bz'] = p.position.z
        self._last['byaw'] = yaw(p.orientation)
        if 'bz' in self._last and 'lp' in self._last:
            self.rows.append((
                time.time() - self.t0,
                self._last.get('bx', float('nan')),
                self._last.get('by', float('nan')),
                self._last.get('bz', float('nan')),
                math.degrees(self._last.get('byaw', 0.0)),
                self._last.get('lp', float('nan')),
                self._last.get('rp', float('nan')),
                self._last.get('le', float('nan')),
                self._last.get('re', float('nan')),
            ))


class Arms:
    def __init__(self, node):
        self.node = node
        self.arm = ActionClient(node, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(node, FollowJointTrajectory,
                                 '/gripper_controller/follow_joint_trajectory')

    def _send(self, client, names, positions, secs):
        client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in positions]
        pt.time_from_start.sec = int(secs)
        pt.time_from_start.nanosec = int((secs % 1.0) * 1e9)
        goal.trajectory.points = [pt]
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send)
        gh = send.result()
        if gh is None or not gh.accepted:
            return 'REJECTED'
        res = gh.get_result_async()
        rclpy.spin_until_future_complete(self.node, res, timeout_sec=secs + 15)
        if res.done() and res.result() is not None:
            return int(res.result().result.error_code)
        return 'TIMEOUT'

    def arm_to(self, pos, secs):
        return self._send(self.arm, ARM_JOINTS, pos, secs)

    def grip_to(self, q, secs=2):
        return self._send(self.grip, GRIP_JOINTS, [q, q], secs)


def spin(node, secs):
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def main():
    box = sys.argv[1] if len(sys.argv) > 1 else 'red_box'
    close = float(sys.argv[2]) if len(sys.argv) > 2 else 0.022
    out = sys.argv[3] if len(sys.argv) > 3 else f'/tmp/opencode/rus2_test/probe_{box}_{close}.csv'

    rclpy.init()
    node = Probe(box)
    arms = Arms(node)
    # allow subscriptions to populate
    spin(node, 1.0)

    print(f'[probe] box={box} close_target={close}')

    print('[1] hover      ->', arms.arm_to(HOVER, 6)); spin(node, 2)
    print('[2] open       ->', arms.grip_to(0.0, 2)); spin(node, 1)

    # place box under the TCP footprint using the shared tool logic
    import subprocess
    subprocess.run(['python3', '/home/ubuntu/rus2_ws2/tools/box_tool.py',
                    'place', box], check=False)
    spin(node, 2)

    print('[3] approach   ->', arms.arm_to(GRASP, 6)); spin(node, 2)

    base = [r for r in node.rows]
    b0 = base[-1] if base else None
    print('[4] box at grasp:', 'n/a' if b0 is None else
          f'x={b0[1]:.4f} y={b0[2]:.4f} z={b0[3]:.4f} yaw={b0[4]:.2f}')

    print('[5] close      ->', arms.grip_to(close, 2)); spin(node, 3)
    # snapshot squeeze force
    squeeze = node.rows[-1] if node.rows else None
    if squeeze:
        print('[6] squeeze: posL=%.4f posR=%.4f effL=%+.3f effR=%+.3f' %
              (squeeze[5], squeeze[6], squeeze[7], squeeze[8]))

    print('[7] lift-1     ->', arms.arm_to(LIFT1, 8)); spin(node, 1)
    print('[8] lift-2     ->', arms.arm_to(LIFT2, 8)); spin(node, 1)

    # let it settle, still gripping
    spin(node, 3)

    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'bx', 'by', 'bz', 'byaw_deg', 'lp', 'rp', 'le', 're'])
        w.writerows(node.rows)

    rows = node.rows
    print(f'[probe] wrote {len(rows)} samples -> {out}')
    if rows:
        lift_t = rows[-1][0]
        pre = [r for r in rows if r[0] <= rows[-1][0]]
        zs = [r[3] for r in rows]
        print('[summary] start_z=%.4f max_z=%.4f end_z=%.4f  delta=%.4f' %
              (rows[0][3], max(zs), rows[-1][3], rows[-1][3] - rows[0][3]))
        xs = [r[1] for r in rows]
        ys = [r[2] for r in rows]
        print('[summary] horizontal travel dx=%.4f dy=%.4f' %
              (max(xs) - min(xs), max(ys) - min(ys)))
        print('[summary] finger pos range L=[%.4f,%.4f] R=[%.4f,%.4f]' %
              (min(r[5] for r in rows), max(r[5] for r in rows),
               min(r[6] for r in rows), max(r[6] for r in rows)))
        print('[summary] finger effort max |L|=%.3f |R|=%.3f' %
              (max(abs(r[7]) for r in rows), max(abs(r[8]) for r in rows)))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
