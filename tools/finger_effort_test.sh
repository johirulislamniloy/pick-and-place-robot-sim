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

echo "=== prepare: hover, open ==="
arm 0.0 0.93 1.05 1.16 6; sleep 2
grip 0.0

echo "=== logging for 36 s ==="
python3 ~/rus2_ws2/tools/finger_log.py 36 &
LOG=$!
sleep 2

echo "--- phase A: close in free air (target 0.04)"
grip 0.04; sleep 3
echo "--- open again"
grip 0.0; sleep 1

echo "--- phase B: place box, descend, close on box"
python3 $TOOL place $BOX; sleep 2
arm 0.0 1.24 1.04 0.86 6; sleep 2
grip 0.04
echo "--- holding on box for 6 s"
sleep 6
wait $LOG
echo "=== done ==="
