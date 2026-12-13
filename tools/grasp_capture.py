#!/usr/bin/env python3
"""Capture camera frames through a grasp sequence for visual inspection.

Places the box between the measured fingers, then saves PNGs at:
approach, closed, lifted. Images go to /tmp/opencode/rus2_test/shots/.
"""
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

import cv2
import numpy as np
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.msg import LinkStates
from gazebo_msgs.srv import SetEntityState
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
HOVER = [0.0, 0.93, 1.05, 1.16]
GRASP = [0.0, 1.24, 1.04, 0.86]
LIFT1 = [0.0, 1.085, 1.045, 1.01]


class Cap(Node):
    def __init__(self, box):
        super().__init__('grasp_capture')
        self.box = box
        self.img = None
        self.links = {}
        self.j = {}
        self.create_subscription(Image, '/camera/image_raw', self.on_img, 5)
        self.create_subscription(LinkStates, '/link_states', self.on_ls, 50)
        self.create_subscription(JointState, '/joint_states', self.on_js, 200)
        self.set = self.create_client(SetEntityState, '/set_entity_state')

    def on_img(self, m):
        self.img = (m.height, m.width, m.encoding, bytes(m.data))

    def on_ls(self, m):
        for n in ('rus2_robot::left_finger_link', 'rus2_robot::right_finger_link'):
            if n in m.name:
                p = m.pose[m.name.index(n)].position
                self.links[n.split('::')[-1]] = (p.x, p.y, p.z)

    def on_js(self, m):
        d = {n: p for n, p in zip(m.name, m.position)}
        if 'left_finger_joint' in d:
            self.j = d

    def save(self, name):
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.img is not None:
                break
        if self.img is None:
            print('  no image'); return
        h, w, enc, data = self.img
        if enc in ('rgb8', 'bgr8'):
            arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)
            if enc == 'rgb8':
                arr = arr[:, :, ::-1]
        else:
            arr = np.frombuffer(data, dtype=np.uint8).reshape(h, w)  # mono
        out = f'/tmp/opencode/rus2_test/shots/{name}.png'
        cv2.imwrite(out, arr)
        print(f'  saved {out}')


def send(n, client, names, pos, secs):
    client.wait_for_server()
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(names)
    pt = JointTrajectoryPoint(); pt.positions = [float(x) for x in pos]
    pt.time_from_start.sec = int(secs)
    g.trajectory.points = [pt]
    f = client.send_goal_async(g); rclpy.spin_until_future_complete(n, f)
    gh = f.result(); r = gh.get_result_async()
    rclpy.spin_until_future_complete(n, r, timeout_sec=secs + 15)


def settle(n, s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


def main():
    close = float(sys.argv[1]) if len(sys.argv) > 1 else 0.022
    os.makedirs('/tmp/opencode/rus2_test/shots', exist_ok=True)
    rclpy.init()
    n = Cap('red_box')
    arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    n.set.wait_for_service(timeout_sec=5)

    send(n, arm, ARM, HOVER, 6); settle(n, 2)
    send(n, grip, GRIP, [0.0, 0.0], 2); settle(n, 1)
    send(n, arm, ARM, GRASP, 6); settle(n, 2)

    l = n.links['left_finger_link']; r = n.links['right_finger_link']
    req = SetEntityState.Request(); req.state.name = 'red_box'
    req.state.reference_frame = 'world'
    req.state.pose.position.x = (l[0] + r[0]) / 2.0
    req.state.pose.position.y = (l[1] + r[1]) / 2.0
    req.state.pose.position.z = 0.05
    req.state.pose.orientation.w = 1.0
    f = n.set.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=3)
    settle(n, 1.5)
    n.save('1_approach')

    send(n, grip, GRIP, [close, close], 2); settle(n, 2)
    print('  fingers after close:', n.j.get('left_finger_joint'), n.j.get('right_finger_joint'))
    n.save('2_closed')

    send(n, arm, ARM, LIFT1, 8); settle(n, 1)
    n.save('3_lift1')
    settle(n, 2)
    n.save('4_lift1_settled')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
