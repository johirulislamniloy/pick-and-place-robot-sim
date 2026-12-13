#!/usr/bin/env python3
import sys
import time

import rclpy
from rclpy.node import Node
from control_msgs.msg import JointTrajectoryControllerState


class Health(Node):
    def __init__(self):
        super().__init__('arm_health')
        self.names = None
        self.n = 0
        self.max_err = []
        self.max_vel = []
        self.sum_err = []
        self.t0 = None
        self.t1 = None
        self.create_subscription(
            JointTrajectoryControllerState, '/arm_controller/state',
            self.cb, 10)

    def cb(self, msg):
        if self.names is None:
            self.names = list(msg.joint_names)
            k = len(self.names)
            self.max_err = [0.0] * k
            self.max_vel = [0.0] * k
            self.sum_err = [0.0] * k
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        self.t1 = t
        for i, e in enumerate(msg.error.positions):
            self.max_err[i] = max(self.max_err[i], abs(e))
            self.sum_err[i] += e
        for i, v in enumerate(msg.error.velocities):
            self.max_vel[i] = max(self.max_vel[i], abs(v))
        self.n += 1


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    rclpy.init()
    node = Health()
    start = time.time()
    while time.time() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    wall = time.time() - start

    if node.n == 0:
        print('no messages received from /arm_controller/state')
    else:
        sim = node.t1 - node.t0
        print(f'samples: {node.n}   sim time: {sim:.1f} s   wall time: {wall:.1f} s')
        print(f'real time factor (sim s per wall s): {sim / wall:.2f}')
        print(f'{"joint":22s}{"mean err":>10s}{"max |err|":>12s}{"max |vel err|":>16s}')
        for i, name in enumerate(node.names):
            mean = node.sum_err[i] / node.n
            print(f'{name:22s}{mean:10.4f}{node.max_err[i]:12.4f}{node.max_vel[i]:16.4f}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
