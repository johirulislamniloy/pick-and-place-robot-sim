#!/usr/bin/env python3
"""Direct, alignment-controlled friction probe.

1. Move arm to the grasp pose with fingers open.
2. Teleport the box to the measured midpoint of the two finger links
   (z=0.05 on the ground). This removes any placement/TF error, so the
   grip is guaranteed centred.
3. Close the fingers to <close_target>.
4. Apply an upward wrench of <force_N> to the box link and watch its z.

If the box rises while the fingers hold, the contact friction is too weak
(slip). If it stays, the grip genuinely holds and the lift failure is
elsewhere.

Usage: python3 tools/friction_test.py [close_target] [force_N] [box]
"""
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import LinkStates
from gazebo_msgs.srv import ApplyLinkWrench, GetEntityState, SetEntityState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]


class T(Node):
    def __init__(self, box):
        super().__init__('friction_test')
        self.box = box
        self.j = {}
        self.links = {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.create_subscription(LinkStates, '/link_states', self.on_ls, 50)
        self.get = self.create_client(GetEntityState, '/get_entity_state')
        self.set = self.create_client(SetEntityState, '/set_entity_state')
        self.wr = self.create_client(ApplyLinkWrench, '/apply_link_wrench')

    def on_ls(self, m):
        for n in ('rus2_robot::left_finger_link', 'rus2_robot::right_finger_link'):
            if n in m.name:
                p = m.pose[m.name.index(n)].position
                self.links[n.split('::')[-1]] = (p.x, p.y, p.z)

    def on_js(self, m):
        d = {n: (p, e) for n, p, e in zip(m.name, m.position, m.effort)}
        if 'left_finger_joint' in d:
            self.j = {'lp': d['left_finger_joint'][0], 'rp': d['right_finger_joint'][0],
                      'le': d['left_finger_joint'][1], 're': d['right_finger_joint'][1]}

    def pose(self):
        req = GetEntityState.Request(); req.name = self.box; req.reference_frame = 'world'
        f = self.get.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=0.3)
        r = f.result()
        return None if r is None or not r.success else r.state.pose

    def place_between_fingers(self):
        l = self.links.get('left_finger_link'); r = self.links.get('right_finger_link')
        if not l or not r:
            raise RuntimeError('finger link poses not received')
        mx = (l[0] + r[0]) / 2.0
        my = (l[1] + r[1]) / 2.0
        req = SetEntityState.Request()
        req.state.name = self.box
        req.state.reference_frame = 'world'
        req.state.pose.position.x = mx
        req.state.pose.position.y = my
        req.state.pose.position.z = 0.05
        req.state.pose.orientation.w = 1.0
        f = self.set.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=3)
        return mx, my


def send(n, client, names, pos, secs):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs)
    g.trajectory.points = [pt]
    f = client.send_goal_async(g); rclpy.spin_until_future_complete(n, f)
    gh = f.result()
    r = gh.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=secs + 15)


def settle(n, s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def main():
    close = float(sys.argv[1]) if len(sys.argv) > 1 else 0.022
    force = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    box = sys.argv[3] if len(sys.argv) > 3 else 'red_box'
    rclpy.init()
    n = T(box)
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    for c in (n.get, n.set, n.wr):
        c.wait_for_service(timeout_sec=5)

    send(n, arm, ARM, HOVER, 6); settle(n, 2)
    send(n, grip, GRIP, [0.0, 0.0], 2); settle(n, 1)
    send(n, arm, ARM, GRASP, 6); settle(n, 2)

    l = n.links.get('left_finger_link'); r = n.links.get('right_finger_link')
    print('open at grasp: L=%s R=%s' % (l, r))
    mx, my = n.place_between_fingers(); settle(n, 1)
    p = n.pose()
    print('box placed @ (%.4f, %.4f, %.4f); open gap=%.4f '
          'zspan=[%.4f,%.4f]' % (mx, my, p.position.z, (l[1] - r[1]),
                                 l[2] - 0.07, l[2]))

    send(n, grip, GRIP, [close, close], 2); settle(n, 2)
    print('closed: L=%.4f R=%.4f effL=%+.3f effR=%+.3f z=%.4f' % (
        n.j['lp'], n.j['rp'], n.j['le'], n.j['re'], n.pose().position.z))

    req = ApplyLinkWrench.Request()
    req.link_name = box + '::link'; req.reference_frame = 'world'
    req.reference_point.z = 0.0; req.wrench.force.z = force; req.duration.sec = 2
    f = n.wr.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=3)
    print('wrench applied:', f.result().success if f.result() else None)

    t0 = time.time(); nxt = 0.0
    while time.time() - t0 < 2.5:
        rclpy.spin_once(n, timeout_sec=0.01)
        t = time.time() - t0
        if t >= nxt:
            nxt += 0.25
            print('  t=%.2f z=%.4f lp=%.4f effL=%+.3f' % (
                t, n.pose().position.z, n.j['lp'], n.j['le']))
    settle(n, 1.5)
    print('final z=%.4f lp=%.4f' % (n.pose().position.z, n.j['lp']))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
