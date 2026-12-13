#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from gazebo_msgs.srv import GetEntityState, SetEntityState
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BoxTool(Node):
    def __init__(self):
        super().__init__('box_tool')
        self.get_cli = self.create_client(GetEntityState, '/get_entity_state')
        self.set_cli = self.create_client(SetEntityState, '/set_entity_state')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def get_pose(self, name):
        req = GetEntityState.Request()
        req.name = name
        req.reference_frame = 'world'
        fut = self.get_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError(f'get_entity_state failed for {name}')
        return res.state.pose

    def tcp_in_footprint(self):
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.tf_buffer.can_transform(
                    'base_footprint', 'gripper_tcp_link', Time()):
                break
        t = self.tf_buffer.lookup_transform(
            'base_footprint', 'gripper_tcp_link', Time())
        return t.transform.translation

    def fingers(self):
        found = {}

        def cb(msg):
            if 'left_finger_joint' in msg.name:
                for n, p in zip(msg.name, msg.position):
                    found[n] = p

        sub = self.create_subscription(JointState, '/joint_states', cb, 10)
        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.1)
            if found:
                break
        self.destroy_subscription(sub)
        return found.get('left_finger_joint'), found.get('right_finger_joint')

    def place(self, name):
        robot = self.get_pose('rus2_robot')
        yaw = yaw_of(robot.orientation)
        tcp = self.tcp_in_footprint()
        c, s = math.cos(yaw), math.sin(yaw)
        x = robot.position.x + c * tcp.x - s * tcp.y
        y = robot.position.y + s * tcp.x + c * tcp.y

        req = SetEntityState.Request()
        req.state.name = name
        req.state.reference_frame = 'world'
        req.state.pose.position.x = x
        req.state.pose.position.y = y
        req.state.pose.position.z = 0.05
        req.state.pose.orientation.z = math.sin(yaw / 2.0)
        req.state.pose.orientation.w = math.cos(yaw / 2.0)
        fut = self.set_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        print(f'{name} placed under gripper at world ({x:.3f}, {y:.3f})')

    def where(self, name):
        robot = self.get_pose('rus2_robot')
        box = self.get_pose(name)
        yaw = yaw_of(robot.orientation)
        tcp = self.tcp_in_footprint()
        c, s = math.cos(yaw), math.sin(yaw)

        dx = box.position.x - robot.position.x
        dy = box.position.y - robot.position.y
        rel_x = c * dx + s * dy
        rel_y = -s * dx + c * dy

        fwd = rel_x - tcp.x
        lat = rel_y - tcp.y
        dz = box.position.z - (robot.position.z + tcp.z)
        rot = math.degrees(yaw_of(box.orientation) - yaw)
        rot = (rot + 45.0) % 90.0 - 45.0
        left, right = self.fingers()

        print(f'robot world  : x={robot.position.x:.3f} y={robot.position.y:.3f} '
              f'yaw={math.degrees(yaw):.1f} deg')
        print(f'box world    : x={box.position.x:.3f} y={box.position.y:.3f} '
              f'z={box.position.z:.3f}')
        print(f'box - gripper: forward={fwd:+.3f}  lateral={lat:+.3f}  '
              f'height={dz:+.3f}  rot={rot:+.1f} deg')
        print(f'fingers      : left={left}  right={right}')

    def watch(self, name, seconds):
        latest = {}

        def cb(msg):
            if 'left_finger_joint' in msg.name:
                for n, v in zip(msg.name, msg.position):
                    latest[n] = v

        self.create_subscription(JointState, '/joint_states', cb, 10)
        print('  t(s)  box_z  forward lateral  height   left    right')
        t0 = time.time()
        next_t = 0.0
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
            t = time.time() - t0
            if t < next_t:
                continue
            next_t += 0.5
            robot = self.get_pose('rus2_robot')
            box = self.get_pose(name)
            yaw = yaw_of(robot.orientation)
            tcp = self.tcp_in_footprint()
            c, s_ = math.cos(yaw), math.sin(yaw)
            dx = box.position.x - robot.position.x
            dy = box.position.y - robot.position.y
            rel_x = c * dx + s_ * dy
            rel_y = -s_ * dx + c * dy
            fwd = rel_x - tcp.x
            lat = rel_y - tcp.y
            dz = box.position.z - (robot.position.z + tcp.z)
            left = latest.get('left_finger_joint', float('nan'))
            right = latest.get('right_finger_joint', float('nan'))
            print(f'{t:6.1f} {box.position.z:6.3f} {fwd:+8.3f} {lat:+7.3f} '
                  f'{dz:+8.3f} {left:7.4f} {right:7.4f}')


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'where'
    name = sys.argv[2] if len(sys.argv) > 2 else 'red_box'
    rclpy.init()
    node = BoxTool()
    try:
        if not (node.get_cli.wait_for_service(timeout_sec=5.0) and
                node.set_cli.wait_for_service(timeout_sec=5.0)):
            print('Gazebo entity state services not found')
            return
        if mode == 'place':
            node.place(name)
        elif mode == 'watch':
            secs = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
            node.watch(name, secs)
        else:
            node.where(name)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
