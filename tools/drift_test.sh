#!/bin/bash
source ~/rus2_ws2/install/setup.bash
TOOL=~/rus2_ws2/tools/box_tool.py

pose() { python3 $TOOL where red_box | head -1; }

arm() {
  ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_joint], points: [{positions: [$1, $2, $3, $4], time_from_start: {sec: $5}}]}}" | tail -n 1
}

echo "[0] start, arm stowed";          pose
sleep 30
echo "[1] after 30 s idle (stowed)";   pose
echo "[2] moving arm to hover...";     arm 0.0 0.93 1.05 1.16 6; sleep 2; pose
echo "[3] moving arm to grasp...";     arm 0.0 1.24 1.04 0.86 6; sleep 2; pose
echo "[4] moving arm to hover...";     arm 0.0 0.93 1.05 1.16 6; sleep 2; pose
sleep 30
echo "[5] after 30 s idle (hover)";    pose
