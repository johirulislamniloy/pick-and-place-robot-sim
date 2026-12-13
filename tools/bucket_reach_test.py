#!/usr/bin/env python3
"""Verify the arm can reach the onboard buckets without collision.

Solves IK for a gripper-down pose directly above each bucket opening,
commands the arm, then reports: reached joint angles vs target, actual
TCP (via FK on the measured joints) vs the bucket-opening position, and
any finger contact (collision proxy) during the motion.

No TF listener (it made rclpy flaky); everything is done in the
base_footprint frame from measured joint angles.

Usage: python3 tools/bucket_reach_test.py
"""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import ContactsState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
HOVER = [0.0, 0.93, 1.05, 1.16]

A_X = 0.05
P_Z = 0.24
LA, LB, LW = 0.22, 0.20, 0.115
LIM = dict(lift=(-1.0, 2.2), elbow=(-2.9, 2.9), wrist=(-2.2, 2.2), yaw=(-3.14, 3.14))
# bucket opening centers at rim height 0.24, rel base_footprint
BUCKETS = {'blue_left': (-0.10, +0.11, 0.24), 'red_right': (-0.10, -0.11, 0.24)}


def ik(bx, by, tcp_z):
    r = math.hypot(bx - A_X, by)
    th0 = math.atan2(by, bx - A_X)
    Wr, Wz = r, (tcp_z - P_Z) + LW
    D2 = Wr * Wr + Wz * Wz
    c2 = (D2 - LA * LA - LB * LB) / (2 * LA * LB)
    if c2 > 1 or c2 < -1:
        return None
    for a2 in (math.acos(c2), -math.acos(c2)):
        k1 = LA + LB * math.cos(a2); k2 = LB * math.sin(a2)
        a1 = math.atan2(Wr, Wz) - math.atan2(k2, k1)
        a3 = math.pi - a1 - a2
        if (LIM['lift'][0] <= a1 <= LIM['lift'][1] and LIM['elbow'][0] <= a2 <= LIM['elbow'][1]
                and LIM['wrist'][0] <= a3 <= LIM['wrist'][1]):
            return (th0, a1, a2, a3)
    return None


def fk(yaw, a1, a2, a3):
    phi = a1 + a2 + a3
    r = LA * math.sin(a1) + LB * math.sin(a1 + a2) + LW * math.sin(phi)
    z = P_Z + LA * math.cos(a1) + LB * math.cos(a1 + a2) + LW * math.cos(phi)
    return (A_X + r * math.cos(yaw), r * math.sin(yaw), z)


class T(Node):
    def __init__(self):
        super().__init__('bucket_reach')
        self.j = {}
        self.lmax = 0.0; self.rmax = 0.0
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.create_subscription(ContactsState, '/finger_left/bumper_states', self.on_lc, 20)
        self.create_subscription(ContactsState, '/finger_right/bumper_states', self.on_rc, 20)

    def on_js(self, m):
        d = {n: p for n, p in zip(m.name, m.position)}
        if 'shoulder_pan_joint' in d:
            self.j = d

    def _maxf(self, m):
        mx = 0.0
        for st in m.states:
            for w in st.wrenches:
                mx = max(mx, math.sqrt(w.force.x ** 2 + w.force.y ** 2 + w.force.z ** 2))
        return mx

    def on_lc(self, m): self.lmax = max(self.lmax, self._maxf(m))
    def on_rc(self, m): self.rmax = max(self.rmax, self._maxf(m))


def spin_for(ex, secs):
    end = time.time() + secs
    while time.time() < end:
        ex.spin_once(timeout_sec=0.02)


def wait_future(ex, fut, timeout=25.0):
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        ex.spin_once(timeout_sec=0.02)
    return fut.done()


def send(ex, n, client, names, pos, secs):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs); g.trajectory.points = [pt]
    f = client.send_goal_async(g); wait_future(ex, f)
    gh = f.result()
    if gh is None or not gh.accepted:
        return False
    r = gh.get_result_async(); wait_future(ex, r, secs + 20)
    return True


def main():
    import sys
    only = sys.argv[1] if len(sys.argv) > 1 else None
    zs = [float(sys.argv[2])] if len(sys.argv) > 2 else [0.32, 0.34, 0.42]
    rclpy.init()
    n = T()
    ex = SingleThreadedExecutor(); ex.add_node(n)
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')

    send(ex, n, arm, ARM, HOVER, 6); spin_for(ex, 1.5)
    send(ex, n, grip, GRIP, [0.0, 0.0], 2); spin_for(ex, 1)

    for name, (bx, by, bz) in BUCKETS.items():
        if only and only not in name:
            continue
        print(f'\n=== {name} opening @ ({bx:+.3f},{by:+.3f},{bz:.3f}) ===')
        for tcp_z in zs:
            sol = ik(bx, by, tcp_z)
            if sol is None:
                print(f'  TCP_z={tcp_z}: NO IK'); continue
            yaw, a1, a2, a3 = sol
            n.lmax = n.rmax = 0.0
            # Reach via the SAFE folded path used by place_test: fold high,
            # rotate while folded, then extend over the opening at z=0.40.
            send(ex, n, arm, ARM, [0.0, -0.424, 1.445, 2.121], 6); spin_for(ex, 0.8)
            send(ex, n, arm, ARM, [yaw, -0.424, 1.445, 2.121], 8); spin_for(ex, 0.8)
            over = ik(bx, by, 0.40)
            ok = send(ex, n, arm, ARM, over, 8); spin_for(ex, 4.0)
            if not ok:
                print('  goal rejected'); continue
            got = [n.j.get(k, float('nan')) for k in ARM]
            tcp = fk(*got)
            print(f'  over-opening (z=0.40): tgt(yaw={over[0]:+.2f} lift={over[1]:+.2f} '
                  f'elb={over[2]:+.2f} wri={over[3]:+.2f}) '
                  f'err=({got[0]-over[0]:+.3f},{got[1]-over[1]:+.3f},{got[2]-over[2]:+.3f},{got[3]-over[3]:+.3f})')
            print(f'      FK TCP=({tcp[0]:+.3f},{tcp[1]:+.3f},{tcp[2]:.3f}) dxy=%.3f dz=%+.3f '
                  f'| fingerContactL=%.2f R=%.2f' % (
                      math.hypot(tcp[0] - bx, tcp[1] - by), tcp[2] - bz, n.lmax, n.rmax))
            send(ex, n, arm, ARM, HOVER, 5); spin_for(ex, 0.8)

    ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
