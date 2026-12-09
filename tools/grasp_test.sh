#!/bin/bash
source ~/rus2_ws2/install/setup.bash
TOOL=~/rus2_ws2/tools/box_tool.py
BOX=${1:-red_box}

arm() {
  ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_joint], points: [{positions: [$1, $2, $3, $4], time_from_start: {sec: $5}}]}}" | tail -n 2
}

grip() {
  ros2 action send_goal /gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [left_finger_joint, right_finger_joint], points: [{positions: [$1, $1], time_from_start: {sec: 2}}]}}" | tail -n 2
}

echo "=== 1. Hover ===";          arm 0.0 0.93 1.05 1.16 5
echo "=== 2. Gripper open ===";   grip 0.0
echo "=== 3. Place box ===";      python3 $TOOL place $BOX; sleep 2
echo "=== 4. Check ===";          python3 $TOOL where $BOX
echo "=== 5. Descend ===";        arm 0.0 1.24 1.04 0.86 5; sleep 1
echo "=== 6. Check ===";          python3 $TOOL where $BOX
echo "=== 7. Close gripper ===";  grip 0.04; sleep 2
echo "=== 8. Check ===";          python3 $TOOL where $BOX
echo "=== 9a. Lift to mid ===";   arm 0.0 1.085 1.045 1.01 6; sleep 1
echo "=== 9b. Check mid ===";     python3 $TOOL where $BOX
echo "=== 9c. Lift to hover ==="; arm 0.0 0.93 1.05 1.16 6; sleep 1
echo "=== 10. Final check ===";   python3 $TOOL where $BOX
