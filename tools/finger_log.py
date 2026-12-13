#!/usr/bin/env python3
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Log(Node):
    def __init__(self):
        super().__init__('finger_log')
        self.rows = []
        self.create_subscription(JointState, '/joint_states', self.cb, 200)

    def cb(self, m):
        if 'left_finger_joint' not in m.name or len(m.effort) != len(m.name):
            return
        d = {n: (p, e) for n, p, e in zip(m.name, m.position, m.effort)}
        left = d['left_finger_joint']
        right = d['right_finger_joint']
        self.rows.append((time.time(), left[0], right[0], left[1], right[1]))


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    node = Log()
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.05)

    print(f'messages received: {len(node.rows)}')
    print(' t(s)   posL    posR   effL mean/max      effR mean/max     zeros L/R')
    win = 1.0
    k = 0
    while (k + 1) * win <= secs:
        a, b = t0 + k * win, t0 + (k + 1) * win
        w = [r for r in node.rows if a <= r[0] < b]
        if w:
            n = len(w)
            pl = sum(r[1] for r in w) / n
            pr = sum(r[2] for r in w) / n
            el = [r[3] for r in w]
            er = [r[4] for r in w]
            zl = sum(1 for x in el if abs(x) < 1e-6)
            zr = sum(1 for x in er if abs(x) < 1e-6)
            print(f'{k * win:5.1f} {pl:7.4f} {pr:7.4f} '
                  f'{sum(el) / n:+7.2f}/{max(el, key=abs):+7.2f}  '
                  f'{sum(er) / n:+7.2f}/{max(er, key=abs):+7.2f}   {zl}/{zr} of {n}')
        k += 1
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
