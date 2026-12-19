#!/usr/bin/env python3
"""Report live graph health: message rates + TF, to prove SLAM/Nav2 inputs work.

The Gazebo diff-drive, ray sensor and GPS plugins all advertise RELIABLE QoS,
so we subscribe with the default reliable profile to guarantee matching.
"""
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, NavSatFix
from tf2_ros import Buffer, TransformListener

WINDOW = 6.0

rclpy.init()
node = Node('graph_report')
counts = {'scan': 0, 'odom': 0, 'fix': 0}
node.create_subscription(
    LaserScan, '/scan',
    lambda m: counts.__setitem__('scan', counts['scan'] + 1), 10)
node.create_subscription(
    Odometry, '/odom',
    lambda m: counts.__setitem__('odom', counts['odom'] + 1), 10)
node.create_subscription(
    NavSatFix, '/gps/fix',
    lambda m: counts.__setitem__('fix', counts['fix'] + 1), 10)
buf = Buffer()
_ = TransformListener(buf, node)

end = time.time() + WINDOW
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)

print(f'scan : {counts["scan"] / WINDOW:6.1f} Hz')
print(f'odom : {counts["odom"] / WINDOW:6.1f} Hz')
print(f'fix  : {counts["fix"] / WINDOW:6.1f} Hz')
print('map->base_footprint TF: '
      f'{"OK" if buf.can_transform("map", "base_footprint", rclpy.time.Time()) else "MISSING"}')
node.destroy_node()
if rclpy.ok():
    rclpy.shutdown()
