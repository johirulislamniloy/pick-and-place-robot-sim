#!/usr/bin/env python3
"""Contact-force diagnostic for the finger/box grasp.

Places the box at the exact finger midpoint, closes to a chosen target,
then reads the real contact wrenches from the finger contact sensors.
This separates the contact normal force from the tangential (friction)
force, so we can compute the effective friction coefficient.

Usage: python3 tools/contact_probe.py [close_target]
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import ContactsState, LinkStates
from gazebo_msgs.srv import GetEntityState, SetEntityState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT1 = [0.0, 1.085, 1.045, 1.01]


class Probe(Node):
    def __init__(self, box):
        super().__init__('contact_probe')
        self.box = box
        self.j = {}
        self.links = {}
        self.left = None
        self.right = None
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.create_subscription(LinkStates, '/link_states', self.on_ls, 50)
        self.create_subscription(ContactsState, '/finger_left/bumper_states',
                                 lambda m: setattr(self, 'left', m), 20)
        self.create_subscription(ContactsState, '/finger_right/bumper_states',
                                 lambda m: setattr(self, 'right', m), 20)
        self.get = self.create_client(GetEntityState, '/get_entity_state')
        self.set = self.create_client(SetEntityState, '/set_entity_state')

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

    def box_pose(self):
        r = GetEntityState.Request(); r.name = self.box; r.reference_frame = 'world'
        f = self.get.call_async(r); rclpy.spin_until_future_complete(self, f, timeout_sec=0.3)
        res = f.result()
        return None if res is None or not res.success else res.state.pose

    def place_between(self):
        l = self.links['left_finger_link']; r = self.links['right_finger_link']
        mx = (l[0] + r[0]) / 2.0; my = (l[1] + r[1]) / 2.0
        req = SetEntityState.Request(); req.state.name = self.box
        req.state.reference_frame = 'world'
        req.state.pose.position.x = mx; req.state.pose.position.y = my
        req.state.pose.position.z = 0.05; req.state.pose.orientation.w = 1.0
        f = self.set.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=3)
        return mx, my


def send(n, client, names, pos, secs):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs); g.trajectory.points = [pt]
    f = client.send_goal_async(g); rclpy.spin_until_future_complete(n, f)
    gh = f.result(); r = gh.get_result_async()
    rclpy.spin_until_future_complete(n, r, timeout_sec=secs + 15)


def settle(n, s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def summarize(n, tag):
    bl = n.box_pose()
    print(f'  [{tag}] box z={bl.position.z:.4f} '
          f'fingers L={n.j.get("lp"):.4f} R={n.j.get("rp"):.4f} '
          f'eff L={n.j.get("le"):+.3f} R={n.j.get("re"):+.3f}')
    for side in ('left', 'right'):
        cs = getattr(n, side)
        if cs is None or not cs.states:
            print(f'    {side}: NO contact')
            continue
        for st in cs.states:
            tf = st.total_wrench.force
            print(f'    {side}: {st.collision1_name.split("::")[-1]} vs '
                  f'{st.collision2_name.split("::")[-1]}  npts={len(st.wrenches)}  '
                  f'Ftotal=({tf.x:+.3f},{tf.y:+.3f},{tf.z:+.3f})  '
                  f'mag=({math.sqrt(tf.x**2+tf.y**2+tf.z**2):.3f})')
            for w, nr, dp in zip(st.wrenches, st.contact_normals, st.depths):
                fx, fy, fz = w.force.x, w.force.y, w.force.z
                nx, ny, nz = nr.x, nr.y, nr.z
                fn = fx * nx + fy * ny + fz * nz
                ft = math.sqrt(max(0.0, fx * fx + fy * fy + fz * fz - fn * fn))
                print(f'       pt F=({fx:+.3f},{fy:+.3f},{fz:+.3f}) '
                      f'n=({nx:+.2f},{ny:+.2f},{nz:+.2f}) depth={dp:.5f} '
                      f'| Fn={fn:+.3f} Ft={ft:+.3f}')


def main():
    close = float(sys.argv[1]) if len(sys.argv) > 1 else 0.022
    rclpy.init()
    n = Probe('red_box')
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    n.get.wait_for_service(timeout_sec=5); n.set.wait_for_service(timeout_sec=5)

    send(n, arm, ARM, HOVER, 6); settle(n, 2)
    send(n, grip, GRIP, [0.0, 0.0], 2); settle(n, 2)
    send(n, arm, ARM, GRASP, 6); settle(n, 2)
    mx, my = n.place_between(); settle(n, 1.5)
    p = n.box_pose()
    print(f'placed box at finger-mid ({mx:.4f},{my:.4f}) -> box '
          f'x={p.position.x:.4f} y={p.position.y:.4f} z={p.position.z:.4f}')
    summarize(n, 'rest-open')

    send(n, grip, GRIP, [close, close], 2); settle(n, 2.5)
    print(f'--- GRIP close={close} ---')
    summarize(n, 'grip')

    print('--- LIFT1 (slow) ---')
    send(n, arm, ARM, LIFT1, 8); settle(n, 1)
    summarize(n, 'lift1')
    settle(n, 2.5)
    summarize(n, 'lift1-settled')

    rclpy.shutdown()


if __name__ == '__main__':
    main()
