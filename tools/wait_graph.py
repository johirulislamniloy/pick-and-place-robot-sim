#!/usr/bin/env python3
"""Wait for a specific ROS graph condition.

Usage: wait_graph.py <what> [timeout]

what:
  controllers : /controller_manager/list_controllers service exists
  state       : get/set_entity_state services exist
  fix         : at least one /gps/fix message received
  tf          : map -> base_footprint transform resolves

Prints OK or FAIL and exits 0/1.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from tf2_ros import Buffer, TransformListener

what = sys.argv[1] if len(sys.argv) > 1 else 'tf'
timeout = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0

rclpy.init()
node = Node('wait_graph')
got_fix = {'v': False}
node.create_subscription(
    NavSatFix, '/gps/fix', lambda m: got_fix.__setitem__('v', True),
    qos_profile_sensor_data)
buf = Buffer()
_ = TransformListener(buf, node)

end = time.time() + timeout
ok = False
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
    names = [n for n, _t in node.get_service_names_and_types()]
    if what == 'controllers':
        ok = any(n.endswith('/list_controllers') and 'controller_manager' in n
                 for n in names)
    elif what == 'state':
        ok = (any(n.endswith('set_entity_state') for n in names)
              and any(n.endswith('get_entity_state') for n in names))
    elif what == 'fix':
        ok = got_fix['v']
    elif what == 'tf':
        ok = buf.can_transform('map', 'base_footprint', rclpy.time.Time())
    if ok:
        break

print('OK' if ok else 'FAIL')
node.destroy_node()
if rclpy.ok():
    rclpy.shutdown()
sys.exit(0 if ok else 1)
