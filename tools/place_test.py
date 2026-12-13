#!/usr/bin/env python3
"""Full pick -> lift -> carry -> centre -> place-into-onboard-bucket test.

Method A only: the box is grasped by real finger contact physics (same
verified sequence as lift_test.py). It is folded up above the shoulder,
swung to the chosen bucket (red=right, blue=left), extended over the
opening, lowered close to the cavity floor, nudged to dead-centre, then
released.

Verification uses /get_entity_state. The bucket opening (base frame) is
fixed at (-0.10, +-0.11) with rim z 0.24; the box is converted into the
base frame to measure centring and final resting height.

Usage: python3 tools/place_test.py [blue|red] [close_target]
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.srv import GetEntityState, SetEntityState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']

A_X = 0.05
P_Z = 0.24
LA, LB, LW = 0.22, 0.20, 0.115
LIM = dict(lift=(-1.0, 2.2), elbow=(-2.9, 2.9), wrist=(-2.2, 2.2), yaw=(-3.14, 3.14))

# Front poses (verified grasp)
HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT2 = [0.0, 0.93, 1.05, 1.16]
FOLD_HIGH = [0.0, -0.424, 1.445, 2.121]           # TCP ~ (0.13, 0, 0.43)

PLACE_Z = 0.26   # lowered release height: small drop, fingers still inside 0.17 cavity
OVER_Z = 0.40


def ik(x, y, z):
    r = math.hypot(x - A_X, y); yaw = math.atan2(y, x - A_X)
    Wr, Wz = r, (z - P_Z) + LW
    D2 = Wr * Wr + Wz * Wz
    c2 = (D2 - LA * LA - LB * LB) / (2 * LA * LB)
    if c2 > 1 or c2 < -1:
        return None
    for a2 in (math.acos(c2), -math.acos(c2)):
        k1 = LA + LB * math.cos(a2); k2 = LB * math.sin(a2)
        a1 = math.atan2(Wr, Wz) - math.atan2(k2, k1)
        a3 = math.pi - a1 - a2
        if (LIM['lift'][0] <= a1 <= LIM['lift'][1] and LIM['elbow'][0] <= a2 <= LIM['elbow'][1]
                and LIM['wrist'][0] <= a3 <= LIM['wrist'][1] and LIM['yaw'][0] <= yaw <= LIM['yaw'][1]):
            return [round(yaw, 3), round(a1, 3), round(a2, 3), round(a3, 3)]
    return None


def fk(yaw, a1, a2, a3):
    phi = a1 + a2 + a3
    r = LA * math.sin(a1) + LB * math.sin(a1 + a2) + LW * math.sin(phi)
    z = P_Z + LA * math.cos(a1) + LB * math.cos(a1 + a2) + LW * math.cos(phi)
    return (A_X + r * math.cos(yaw), r * math.sin(yaw), z)


POSES = {
    'blue': {'box': 'blue_box', 'side': +1},
    'red': {'box': 'red_box', 'side': -1},
}


class T(Node):
    def __init__(self):
        super().__init__('place_test')
        self.j = {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.get = self.create_client(GetEntityState, '/get_entity_state')
        self.set = self.create_client(SetEntityState, '/set_entity_state')

    def on_js(self, m):
        d = {n: p for n, p in zip(m.name, m.position)}
        if 'shoulder_pan_joint' in d:
            self.j = d


def spin_for(ex, secs):
    end = time.time() + secs
    while time.time() < end:
        ex.spin_once(timeout_sec=0.02)


def wait_future(ex, fut, timeout=12.0):
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        ex.spin_once(timeout_sec=0.02)
    return fut.done()


def send(ex, client, names, pos, secs):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs); g.trajectory.points = [pt]
    f = client.send_goal_async(g); wait_future(ex, f)
    gh = f.result()
    if gh is None or not gh.accepted:
        print('  goal REJECTED'); return
    r = gh.get_result_async(); wait_future(ex, r, secs + 8)


def get_pose(ex, n, name):
    r = GetEntityState.Request(); r.name = name; r.reference_frame = 'world'
    f = n.get.call_async(r); wait_future(ex, f, 3)
    res = f.result()
    if res is None or not res.success:
        return None
    p = res.state.pose.position; q = res.state.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (p.x, p.y, p.z, yaw)


def to_base(pt, base, side):
    """world point -> base_footprint xy."""
    dx, dy = pt[0] - base[0], pt[1] - base[1]
    c, s = math.cos(-base[3]), math.sin(-base[3])
    return (dx * c - dy * s, dx * s + dy * c)


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else 'red'
    close = float(sys.argv[2]) if len(sys.argv) > 2 else 0.022
    cfg = POSES[which]; box = cfg['box']; side = cfg['side']
    carry_high = [side * 2.509, -0.424, 1.445, 2.121]
    over_high = ik(-0.10, side * 0.11, OVER_Z)
    place = ik(-0.10, side * 0.11, PLACE_Z)
    print(f'[{which}] over_high={over_high} place={place}')

    rclpy.init()
    n = T()
    ex = SingleThreadedExecutor(); ex.add_node(n)
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    n.get.wait_for_service(timeout_sec=5); n.set.wait_for_service(timeout_sec=5)

    send(ex, arm, ARM, HOVER, 5); spin_for(ex, 0.6)
    send(ex, grip, GRIP, [0.0, 0.0], 2); spin_for(ex, 0.6)
    send(ex, arm, ARM, GRASP, 5); spin_for(ex, 0.6)

    bp = get_pose(ex, n, 'rus2_robot::base_footprint')
    lf = get_pose(ex, n, 'rus2_robot::left_finger_link')
    rf = get_pose(ex, n, 'rus2_robot::right_finger_link')
    if lf and rf:
        mx = (lf[0] + rf[0]) / 2.0; my = (lf[1] + rf[1]) / 2.0
    elif bp:
        mx, my = bp[0] + 0.40, bp[1]
    else:
        mx, my = 0.0, 0.0
    req = SetEntityState.Request(); req.state.name = box
    req.state.reference_frame = 'world'
    req.state.pose.position.x = mx; req.state.pose.position.y = my
    req.state.pose.position.z = 0.05; req.state.pose.orientation.w = 1.0
    sf = n.set.call_async(req); wait_future(ex, sf); spin_for(ex, 0.8)
    b = get_pose(ex, n, box)
    print(f'[{which}] placed @ finger-mid ({mx:.3f},{my:.3f}); box z={b[2]:.4f}')

    send(ex, grip, GRIP, [close, close], 2); spin_for(ex, 1.0)

    print('lift2...'); send(ex, arm, ARM, LIFT2, 4); spin_for(ex, 0.3)
    b = get_pose(ex, n, box); print(f'   box z after lift2 = {b[2]:.4f}')
    print('fold high...'); send(ex, arm, ARM, FOLD_HIGH, 4); spin_for(ex, 0.3)
    b = get_pose(ex, n, box); print(f'   box z after fold  = {b[2]:.4f}')
    print('swing to bucket (folded)...'); send(ex, arm, ARM, carry_high, 5); spin_for(ex, 0.3)
    b = get_pose(ex, n, box); print(f'   box pos after swing = ({b[0]:.3f},{b[1]:.3f},{b[2]:.3f})')
    print('extend over bucket...'); send(ex, arm, ARM, over_high, 4); spin_for(ex, 0.3)
    print('lower close to cavity...'); send(ex, arm, ARM, place, 4); spin_for(ex, 0.6)

    # ---- centre the box over the opening before releasing ----
    base = get_pose(ex, n, 'rus2_robot::base_footprint')
    b = get_pose(ex, n, box)
    if base and b and n.j:
        tcp = fk(*(n.j[a] for a in ARM))
        bx, by = to_base(b, base, side)
        dx, dy = (-0.10 - bx), (side * 0.11 - by)
        d = math.hypot(dx, dy)
        print(f'[{which}] centring: box(base)=({bx:+.3f},{by:+.3f}) delta=({dx:+.3f},{dy:+.3f}) |{d:.3f}|')
        if 0.005 < d < 0.05:
            tgt = ik(tcp[0] + dx, tcp[1] + dy, tcp[2])
            if tgt:
                print(f'   nudge -> {tgt}')
                send(ex, arm, ARM, tgt, 2); spin_for(ex, 0.6)
                b = get_pose(ex, n, box)
                base = get_pose(ex, n, 'rus2_robot::base_footprint')
                bx, by = to_base(b, base, side)
                print(f'   after nudge box(base)=({bx:+.3f},{by:+.3f})')

    b = get_pose(ex, n, box)
    base = get_pose(ex, n, 'rus2_robot::base_footprint')
    bx, by = to_base(b, base, side)
    dxy_pre = math.hypot(by - side * 0.11, bx - (-0.10))
    print(f'[{which}] before release: box world=({b[0]:.3f},{b[1]:.3f},{b[2]:.3f}) '
          f'base-relative dxy={dxy_pre:.3f}')

    print('release (open gripper)...')
    send(ex, grip, GRIP, [0.0, 0.0], 2); spin_for(ex, 2.0)
    print('retract up...'); send(ex, arm, ARM, over_high, 4); spin_for(ex, 2.0)

    b = get_pose(ex, n, box)
    base = get_pose(ex, n, 'rus2_robot::base_footprint')
    bx, by = to_base(b, base, side)
    dxy = math.hypot(bx - (-0.10), by - side * 0.11)
    # resting on cavity floor: world z = base_z + 0.15 + 0.01 + 0.05 ~= base_z + 0.21
    z_floor = base[2] + 0.21
    tilt_ok = abs(b[2] - z_floor) < 0.02
    print(f'\n[{which}] after release: box world=({b[0]:.3f},{b[1]:.3f},{b[2]:.3f}) '
          f'base-rel dxy={dxy:.3f}')
    print(f'[{which}] flat-rest z should be ~{z_floor:.3f}; measured {b[2]:.3f} '
          f'-> {"FLAT" if tilt_ok else "tilted/high"}')
    inside = dxy < 0.07 and (z_floor - 0.05) <= b[2] <= (z_floor + 0.09)
    print(f'[{which}] VERDICT: {"INSIDE BUCKET" if inside else "MISSED"}')

    send(ex, arm, ARM, HOVER, 5); spin_for(ex, 0.5)
    ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
