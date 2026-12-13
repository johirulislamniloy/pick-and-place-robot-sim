#!/usr/bin/env python3
"""Capture a camera frame while the box is physically lifted.

Uses the same exact-placement + executor flow as lift_test, then saves a
PNG after the lift so the held box is visible.

Usage: python3 tools/lift_capture.py [close_target]
"""
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

import cv2
import numpy as np
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import LinkStates, ModelStates
from gazebo_msgs.srv import SetEntityState
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT2 = [0.0, 0.93, 1.05, 1.16]


class T(Node):
    def __init__(self, box):
        super().__init__('lift_capture')
        self.box = box
        self.links = {}
        self.bz = float('nan')
        self.img = None
        self.create_subscription(LinkStates, '/link_states', self.on_ls, 50)
        self.create_subscription(ModelStates, '/model_states', self.on_ms, 20)
        self.create_subscription(Image, '/camera/image_raw', self.on_img, 5)
        self.set = self.create_client(SetEntityState, '/set_entity_state')

    def on_ls(self, m):
        for nm in ('rus2_robot::left_finger_link', 'rus2_robot::right_finger_link'):
            if nm in m.name:
                p = m.pose[m.name.index(nm)].position
                self.links[nm.split('::')[-1]] = (p.x, p.y, p.z)

    def on_ms(self, m):
        if self.box in m.name:
            self.bz = m.pose[m.name.index(self.box)].position.z

    def on_img(self, m):
        self.img = (m.height, m.width, m.encoding, bytes(m.data))


def spin_for(ex, secs):
    end = time.time() + secs
    while time.time() < end:
        ex.spin_once(timeout_sec=0.02)


def wait_future(ex, fut, timeout=25.0):
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        ex.spin_once(timeout_sec=0.02)


def send(ex, n, client, names, pos, secs):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs); g.trajectory.points = [pt]
    f = client.send_goal_async(g); wait_future(ex, f)
    gh = f.result()
    r = gh.get_result_async(); wait_future(ex, r, secs + 20)


def save(n, name):
    for _ in range(50):
        if n.img is not None:
            break
        time.sleep(0.02)
    if n.img is None:
        print('  no image'); return
    h, w, enc, data = n.img
    arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)
    if enc == 'rgb8':
        arr = arr[:, :, ::-1]
    out = f'/tmp/opencode/rus2_test/shots/{name}.png'
    cv2.imwrite(out, arr)
    print(f'  saved {out}  box_z={n.bz:.4f}')


def main():
    close = float(sys.argv[1]) if len(sys.argv) > 1 else 0.022
    os.makedirs('/tmp/opencode/rus2_test/shots', exist_ok=True)
    rclpy.init()
    n = T('red_box')
    ex = SingleThreadedExecutor(); ex.add_node(n)
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    n.set.wait_for_service(timeout_sec=5)

    send(ex, n, arm, ARM, HOVER, 6); spin_for(ex, 1)
    send(ex, n, grip, GRIP, [0.0, 0.0], 2); spin_for(ex, 1)
    send(ex, n, arm, ARM, GRASP, 6); spin_for(ex, 1)
    l = n.links['left_finger_link']; r = n.links['right_finger_link']
    req = SetEntityState.Request(); req.state.name = 'red_box'
    req.state.reference_frame = 'world'
    req.state.pose.position.x = (l[0] + r[0]) / 2.0
    req.state.pose.position.y = (l[1] + r[1]) / 2.0
    req.state.pose.position.z = 0.05; req.state.pose.orientation.w = 1.0
    f = n.set.call_async(req); wait_future(ex, f); spin_for(ex, 1.2)
    send(ex, n, grip, GRIP, [close, close], 2); spin_for(ex, 1.5)
    print(f'close={close} box z={n.bz:.4f}')
    send(ex, n, arm, ARM, LIFT2, 7); spin_for(ex, 1.5)
    save(n, 'lifted')
    spin_for(ex, 1.0)
    save(n, 'lifted_settled')
    ex.shutdown(); n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
