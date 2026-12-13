#!/usr/bin/env python3
"""Full grasp+lift test with exact placement and finger tracking.

Places the box at the measured finger midpoint (no TF drift), closes the
fingers to <close_target>, then runs a grasp -> lift1 -> lift2 sequence
while sampling box z (from /model_states) and finger-link z (from
/link_states) continuously.

The box is "held" only if its z tracks the finger-link z after the lift.

Usage: python3 tools/lift_test.py [close_target] [box]
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import LinkStates, ModelStates
from gazebo_msgs.srv import GetEntityState, SetEntityState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT1 = [0.0, 1.085, 1.045, 1.01]
LIFT2 = [0.0, 0.93, 1.05, 1.16]


class T(Node):
    def __init__(self, box):
        super().__init__('lift_test')
        self.box = box
        self.j = {}
        self.links = {}
        self.bz = float('nan')
        self.samples = []
        self.t0 = time.time()
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.create_subscription(LinkStates, '/link_states', self.on_ls, 50)
        self.create_subscription(ModelStates, '/model_states', self.on_ms, 20)
        self.get = self.create_client(GetEntityState, '/get_entity_state')
        self.set = self.create_client(SetEntityState, '/set_entity_state')

    def on_ls(self, m):
        for nm in ('rus2_robot::left_finger_link', 'rus2_robot::right_finger_link'):
            if nm in m.name:
                p = m.pose[m.name.index(nm)].position
                self.links[nm.split('::')[-1]] = (p.x, p.y, p.z)

    def on_ms(self, m):
        if self.box in m.name:
            self.bz = m.pose[m.name.index(self.box)].position.z

    def on_js(self, m):
        d = {n: (p, e) for n, p, e in zip(m.name, m.position, m.effort)}
        if 'left_finger_joint' in d:
            self.j = {'lp': d['left_finger_joint'][0], 'rp': d['right_finger_joint'][0],
                      'le': d['left_finger_joint'][1], 're': d['right_finger_joint'][1]}


def spin_for(ex, n, secs, sample=False):
    end = time.time() + secs
    while time.time() < end:
        ex.spin_once(timeout_sec=0.02)
        if sample:
            record(n)


def wait_future(ex, fut, timeout=25.0):
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        ex.spin_once(timeout_sec=0.02)
    return fut.done()


def record(n):
    lz = n.links.get('left_finger_link', (0, 0, float('nan')))[2]
    n.samples.append((time.time() - n.t0, n.bz, lz, n.j.get('lp', float('nan')),
                      n.j.get('le', float('nan'))))


def send(ex, n, client, names, pos, secs, sample=False):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs); g.trajectory.points = [pt]
    send_f = client.send_goal_async(g)
    wait_future(ex, send_f)
    gh = send_f.result()
    if gh is None or not gh.accepted:
        print('  goal REJECTED'); return
    res = gh.get_result_async()
    end = time.time() + secs + 20
    nxt = 0.0
    while not res.done() and time.time() < end:
        ex.spin_once(timeout_sec=0.02)
        if sample and time.time() - nxt > 0.04:
            nxt = time.time(); record(n)


def main():
    close = float(sys.argv[1]) if len(sys.argv) > 1 else 0.022
    box = sys.argv[2] if len(sys.argv) > 2 else 'red_box'
    rclpy.init()
    n = T(box)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    n.get.wait_for_service(timeout_sec=5); n.set.wait_for_service(timeout_sec=5)

    send(ex, n, arm, ARM, HOVER, 6); spin_for(ex, n, 1)
    send(ex, n, grip, GRIP, [0.0, 0.0], 2); spin_for(ex, n, 1)
    send(ex, n, arm, ARM, GRASP, 6); spin_for(ex, n, 1)

    l = n.links['left_finger_link']; r = n.links['right_finger_link']
    mx = (l[0] + r[0]) / 2.0; my = (l[1] + r[1]) / 2.0
    req = SetEntityState.Request(); req.state.name = box
    req.state.reference_frame = 'world'
    req.state.pose.position.x = mx; req.state.pose.position.y = my
    req.state.pose.position.z = 0.05; req.state.pose.orientation.w = 1.0
    sf = n.set.call_async(req); wait_future(ex, sf)
    spin_for(ex, n, 1.2)
    print(f'placed @ ({mx:.3f},{my:.3f}) box z={n.bz:.4f}')

    send(ex, n, grip, GRIP, [close, close], 2); spin_for(ex, n, 1.5)
    print(f'close={close}: box z={n.bz:.4f} fingerL z='
          f'{n.links["left_finger_link"][2]:.4f} '
          f'eff L={n.j.get("le"):+.3f} R={n.j.get("re"):+.3f}')

    fz0 = n.links['left_finger_link'][2]; bz0 = n.bz
    print('lift1...'); send(ex, n, arm, ARM, LIFT1, 7, sample=True); spin_for(ex, n, 0.8)
    print('lift2...'); send(ex, n, arm, ARM, LIFT2, 7, sample=True); spin_for(ex, n, 0.8)

    # 10 s hold to check for slow slip
    spin_for(ex, n, 1.5)
    bz_h0 = n.bz; fz_h0 = n.links['left_finger_link'][2]
    print('holding 10 s...')
    spin_for(ex, n, 10.0, sample=True)
    bz_h1 = n.bz; fz_h1 = n.links['left_finger_link'][2]

    fz1 = n.links['left_finger_link'][2]; bz1 = n.bz
    zs = [s[1] for s in n.samples if not math.isnan(s[1])]
    print(f'\n[RESULT] fingerrise={fz1 - fz0:+.4f}  boxrise={bz1 - bz0:+.4f}  '
          f'box_max_z={max(zs):.4f}  box_final_z={bz1:.4f}')
    print(f'[HOLD10s] finger drift={fz_h1 - fz_h0:+.4f}  box drift={bz_h1 - bz_h0:+.4f}  '
          f'(box slip during hold)')
    ratio = (bz1 - bz0) / (fz1 - fz0) if abs(fz1 - fz0) > 1e-6 else 0.0
    print(f'[RESULT] tracking_ratio={ratio:.2f} (1.0 perfectly held, ~0 slipped)')
    print(f'[RESULT] VERDICT: {"HELD" if ratio > 0.8 else "SLIPPED"}')

    ex.shutdown()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
