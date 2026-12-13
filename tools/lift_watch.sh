#!/bin/bash
source ~/rus2_ws2/install/setup.bash
TOOL=~/rus2_ws2/tools/box_tool.py
BOX=${1:-red_box}

arm() {
  ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_joint], points: [{positions: [$1, $2, $3, $4], time_from_start: {sec: $5}}]}}" | tail -n 1
}

grip() {
  ros2 action send_goal /gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [left_finger_joint, right_finger_joint], points: [{positions: [$1, $1], time_from_start: {sec: 2}}]}}" | tail -n 1
}

echo "=== prepare: hover, open, place, descend, close ==="
arm 0.0 0.93 1.05 1.16 6; sleep 2
grip 0.0
python3 $TOOL place $BOX; sleep 2
arm 0.0 1.24 1.04 0.86 6; sleep 2
grip 0.04; sleep 3

echo "=== finger state while gripping ==="
python3 - <<'PY'
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

rclpy.init()
n = Node('finger_probe')
got = {}

def cb(m):
    if 'left_finger_joint' in m.name:
        got['m'] = m

n.create_subscription(JointState, '/joint_states', cb, 10)
for _ in range(50):
    rclpy.spin_once(n, timeout_sec=0.1)
    if got:
        break
m = got.get('m')
if not m:
    print('no finger joint_states message')
elif len(m.effort) == 0:
    print('effort list is empty')
else:
    for name, pos, eff in zip(m.name, m.position, m.effort):
        if 'finger' in name:
            print(f'{name}: position={pos:.4f}  effort={eff:.3f}')
rclpy.shutdown()
PY

echo "=== box before lift ==="
python3 $TOOL where $BOX | sed -n '2p'

echo "=== recording while lifting ==="
python3 $TOOL watch $BOX 24 &
WATCH=$!
sleep 2
arm 0.0 1.085 1.045 1.01 8; sleep 1
arm 0.0 0.93 1.05 1.16 8
wait $WATCH

echo "=== box after lift ==="
python3 $TOOL where $BOX | sed -n '2p'
echo "=== done ==="
