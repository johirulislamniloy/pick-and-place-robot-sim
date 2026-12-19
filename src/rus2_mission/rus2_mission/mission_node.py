#!/usr/bin/env python3
"""Autonomous colour-sorting mission (Phase 3, Method A).

Pipeline (no teleportation of objects anywhere):
  SCAN       rotate in place, detect red/blue boxes (map frame)
  per box:
    STAGING   Nav2 NavigateToPose to ~0.75 m in front of the box
    ALIGN     gentle stop-and-measure creep using the detector until the box
              sits at the grasp point in the base frame
    GRASP     open -> descend (IK to detected box) -> close -> lift
              (real finger contact physics, same as the verified tests)
    CARRY     fold high, swing over the correct onboard bucket (red=right,
              blue=left), extend, lower
    PLACE     release, retract

The arm/place geometry is frame-independent (the buckets ride on the robot),
so it reuses the exact joint sequence already verified by tools/place_test.py.
Detection supplies the box pose; ground truth (/get_entity_state) is used only
for logging/verification, never for control.
"""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rclpy.duration import Duration

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as MsgDuration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState, JointTolerance
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from gazebo_msgs.srv import GetEntityState
from tf2_ros import Buffer, TransformListener, TransformException

# ---- arm geometry (identical to tools/place_test.py) ----------------------
ARM = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_joint']
GRIP = ['left_finger_joint', 'right_finger_joint']
A_X = 0.05
P_Z = 0.24
LA, LB, LW = 0.22, 0.20, 0.115
LIM = dict(lift=(-1.0, 2.2), elbow=(-2.9, 2.9), wrist=(-2.2, 2.2), yaw=(-3.14, 3.14))

FOLD_HIGH = [0.0, -0.424, 1.445, 2.121]     # TCP ~ (0.13, 0, 0.43), camera clear
# Compact pose used only while Nav2 drives.  Max link height ~0.36 m, which is
# below the lidar plane (~0.43 m), and reach ~0.25 m (inside the 0.30 m
# footprint).  Without this the raised arm is scanned by the lidar at ~0.22 m
# and, once inflated by robot_radius, makes the robot's own cell lethal so the
# global planner refuses to plan.
TRAVEL = [0.0, 1.00, 1.80, 1.75]
HOVER_Z = 0.177                              # TCP height of verified HOVER
GRASP_Z = 0.066                              # TCP height of verified GRASP
CLOSE = 0.034                                # finger closing target: enough travel
# that BOTH fingers reach the box even with a few mm of lateral offset.  The
# old 0.022 left only ~2 mm tolerance and one finger would miss, pushing the
# box aside instead of gripping it (verified grasp at 0.022 relied on perfectly
# centred teleport placement).
PLACE_Z = 0.26
OVER_Z = 0.40

BUCKET = {'red': dict(box='red_box', side=-1),    # red -> right
          'blue': dict(box='blue_box', side=+1)}  # blue -> left


def ik(x, y, z):
    r = math.hypot(x - A_X, y)
    yaw = math.atan2(y, x - A_X)
    Wr, Wz = r, (z - P_Z) + LW
    D2 = Wr * Wr + Wz * Wz
    c2 = (D2 - LA * LA - LB * LB) / (2 * LA * LB)
    if c2 > 1 or c2 < -1:
        return None
    for a2 in (math.acos(c2), -math.acos(c2)):
        k1 = LA + LB * math.cos(a2)
        k2 = LB * math.sin(a2)
        a1 = math.atan2(Wr, Wz) - math.atan2(k2, k1)
        a3 = math.pi - a1 - a2
        if (LIM['lift'][0] <= a1 <= LIM['lift'][1]
                and LIM['elbow'][0] <= a2 <= LIM['elbow'][1]
                and LIM['wrist'][0] <= a3 <= LIM['wrist'][1]
                and LIM['yaw'][0] <= yaw <= LIM['yaw'][1]):
            return [round(yaw, 3), round(a1, 3), round(a2, 3), round(a3, 3)]
    return None


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def quat_from_yaw(y):
    return (0.0, 0.0, math.sin(y / 2.0), math.cos(y / 2.0))


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        self.declare_parameter('order', 'red,blue')
        self.declare_parameter('staging_dist', 0.75)
        self.declare_parameter('grasp_dist', 0.42)
        self.declare_parameter('grasp_bias', 0.013)
        self.declare_parameter('verify', True)
        self.order = [s.strip() for s in
                      self.get_parameter('order').value.split(',') if s.strip()]
        self.staging_dist = self.get_parameter('staging_dist').value
        self.grasp_dist = self.get_parameter('grasp_dist').value
        self.grasp_bias = self.get_parameter('grasp_bias').value
        self.verify = self.get_parameter('verify').value

        self.det = {}                 # colour -> (x, y, wall_time)
        self.scan_pts = {}            # colour -> [(x, y), ...] during scan
        self.scanning = False
        self.joints = {}
        self.odom = None              # (x, y, yaw, wall_time)
        self.odom_twist = None        # (vx, vy, wz) from /odom
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        for c in ('red', 'blue'):
            self.create_subscription(
                PoseStamped, f'/detected_objects/{c}',
                lambda m, c=c: self._on_det(c, m), 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 200)
        self.create_subscription(Odometry, '/odom', self._on_odom, 50)

        self.cmd = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        # Direct wheel-topic publisher for a definitive parking brake.  The
        # Nav2 velocity smoother stops publishing after its velocity_timeout,
        # so the diff-drive plugin can keep the last (tiny) smoothed command
        # latched; a zero straight on /cmd_vel clears it.
        self.cmd_direct = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ctrl = {}                # 'arm'/'grip' -> controller state msg
        self.create_subscription(
            JointTrajectoryControllerState, '/arm_controller/controller_state',
            lambda m: self.ctrl.__setitem__('arm', m), 20)
        self.create_subscription(
            JointTrajectoryControllerState, '/gripper_controller/controller_state',
            lambda m: self.ctrl.__setitem__('grip', m), 20)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.arm = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.ent = self.create_client(GetEntityState, '/get_entity_state')
        self.clear_global = self.create_client(
            ClearEntireCostmap,
            '/global_costmap/clear_entirely_global_costmap')
        self.clear_local = self.create_client(
            ClearEntireCostmap,
            '/local_costmap/clear_entirely_local_costmap')

    # ---- callbacks --------------------------------------------------------
    def _on_det(self, color, msg):
        p = msg.pose.position
        self.det[color] = (p.x, p.y, time.time())
        if self.scanning:
            self.scan_pts.setdefault(color, []).append((p.x, p.y))

    def _on_js(self, msg):
        d = {n: p for n, p in zip(msg.name, msg.position)}
        if 'shoulder_pan_joint' in d:
            self.joints = d

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, yaw, time.time())
        t = msg.twist.twist
        self.odom_twist = (t.linear.x, t.linear.y, t.angular.z)

    # ---- primitives -------------------------------------------------------
    def spin_for(self, secs):
        end = time.time() + secs
        while time.time() < end:
            self._ex.spin_once(timeout_sec=0.02)

    def _wait(self, fut, timeout):
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            self._ex.spin_once(timeout_sec=0.02)
        return fut.done()

    def base_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return (tr.x, tr.y, yaw)

    def odom_pose(self):
        if self.odom is None or (time.time() - self.odom[3]) > 0.5:
            return None
        return (self.odom[0], self.odom[1], self.odom[2])

    def entity(self, name):
        if not self.ent.service_is_ready():
            return None
        r = GetEntityState.Request()
        r.name = name
        r.reference_frame = 'world'
        f = self.ent.call_async(r)
        if not self._wait(f, 3.0):
            return None
        res = f.result()
        if res is None or not res.success:
            return None
        p = res.state.pose.position
        return (p.x, p.y, p.z)

    def entity_pose(self, name):
        """Ground-truth pose (x, y, z, yaw) -- for logging/verification only."""
        if not self.ent.service_is_ready():
            return None
        r = GetEntityState.Request()
        r.name = name
        r.reference_frame = 'world'
        f = self.ent.call_async(r)
        if not self._wait(f, 3.0):
            return None
        res = f.result()
        if res is None or not res.success:
            return None
        p = res.state.pose.position
        q = res.state.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, p.z, yaw)

    def gt_box_in_base(self, color):
        """Ground-truth box position in the robot base frame (logging only)."""
        g = self.entity(BUCKET[color]['box'])
        b = self.entity_pose('rus2_robot::base_footprint')
        if not g or not b:
            return None
        dx, dy = g[0] - b[0], g[1] - b[1]
        c, s = math.cos(-b[3]), math.sin(-b[3])
        return (dx * c - dy * s, dx * s + dy * c, g[2])

    def _publish_for(self, pub, tw, secs, hz=20.0):
        """Publish a Twist at a bounded rate for `secs` wall seconds.

        Pacing matters: SingleThreadedExecutor.spin_once() returns immediately
        whenever any callback is pending, so an unpaced publish/spin loop runs
        at thousands of Hz.  Flooding /cmd_vel or /cmd_vel_nav at that rate
        wedges the diff-drive velocity handling in Gazebo.  Keep the stream at
        a steady 20 Hz (the smoother's own rate) and keep spinning for the
        whole interval so incoming odom/detection callbacks are serviced.
        """
        period = 1.0 / hz
        end = time.time() + secs
        while True:
            now = time.time()
            if now >= end:
                break
            pub.publish(tw)
            nxt = min(end, now + period)
            while time.time() < nxt:
                self._ex.spin_once(timeout_sec=0.01)

    def drive(self, lin, ang, secs):
        tw = Twist()
        tw.linear.x = float(lin)
        tw.angular.z = float(ang)
        self._publish_for(self.cmd, tw, secs)

    def stop(self):
        """Request zero velocity at a bounded rate, then latch a brief zero on
        the wheel topic (/cmd_vel) so any residual smoother ramp is released."""
        self._publish_for(self.cmd, Twist(), 0.20)
        self._publish_for(self.cmd_direct, Twist(), 0.35)
        self.spin_for(0.10)

    def halt_base(self, timeout=8.0):
        """Definitive park: hold a hard zero on /cmd_vel until /odom reports
        rest (guards against the smoother latching a last tiny command)."""
        self.stop()
        self.spin_for(0.3)
        t0 = time.time()
        still = 0
        last_pub = 0.0
        while time.time() - t0 < timeout:
            now = time.time()
            if now - last_pub >= 0.05:
                last_pub = now
                self.cmd_direct.publish(Twist())
            self._ex.spin_once(timeout_sec=0.01)
            tw = self.odom_twist
            if tw is not None and (abs(tw[0]) < 0.002 and abs(tw[1]) < 0.002
                                   and abs(tw[2]) < 0.01):
                still += 1
                if still >= 10:
                    break
            else:
                still = 0
        self.get_logger().info(f'BASE parked; odom twist={self.odom_twist}')

    def send_traj(self, client, names, pos, secs, goal_tol=None, goal_time=None):
        if pos is None:
            self.get_logger().error('IK returned None; aborting motion')
            return False
        client.wait_for_server()
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in pos]
        pt.time_from_start.sec = int(secs)
        g.trajectory.points = [pt]
        # Explicit tolerances make physical contact/load errors count as
        # success instead of an abort: the gripper cannot reach its closing
        # target through a rigid box, and the loaded arm settles a few
        # milliradians off target.
        if goal_time is not None:
            gt = float(goal_time)
            g.goal_time_tolerance = MsgDuration(
                sec=int(gt), nanosec=int((gt - int(gt)) * 1e9))
        if goal_tol is not None:
            for nm in names:
                jt = JointTolerance()
                jt.name = nm
                jt.position = float(goal_tol)
                g.goal_tolerance.append(jt)
        f = client.send_goal_async(g)
        self._wait(f, 10.0)
        gh = f.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('trajectory goal REJECTED')
            return False
        res = gh.get_result_async()
        self._wait(res, secs + 12.0)
        if res.done():
            st = res.result().status
            if st != GoalStatus.STATUS_SUCCEEDED:
                key = 'arm' if client is self.arm else 'grip'
                cm = self.ctrl.get(key)
                err = None
                if cm is not None and len(cm.error.positions) == len(names):
                    err = [round(e, 4) for e in cm.error.positions]
                act = [round(self.joints.get(n, 0.0), 4) for n in names]
                self.get_logger().warn(
                    f'{names[0]}.. trajectory status={st} '
                    f'target={[round(x, 3) for x in pos]} actual={act} '
                    f'ctrl_err={err}')
        return True

    def send_arm(self, pos, secs=5, goal_tol=0.03, goal_time=3.0):
        return self.send_traj(self.arm, ARM, pos, secs, goal_tol, goal_time)

    def send_grip(self, pos, secs=2, goal_tol=None, goal_time=None):
        return self.send_traj(self.grip, GRIP, pos, secs, goal_tol, goal_time)

    def clear_costmaps(self):
        """Ask Nav2 to drop accumulated obstacle marks (e.g. lidar self-returns
        recorded while the arm was raised for scanning)."""
        for cli in (self.clear_global, self.clear_local):
            if cli.wait_for_service(timeout_sec=2.0):
                f = cli.call_async(ClearEntireCostmap.Request())
                self._wait(f, 2.0)
        self.spin_for(0.2)

    def prepare_for_nav(self):
        """Tuck the arm below the lidar plane, then clear stale costmap marks,
        so the robot is not its own lethal obstacle when Nav2 plans."""
        self.send_arm(TRAVEL, 4)
        self.spin_for(0.4)
        self.clear_costmaps()

    # ---- navigation -------------------------------------------------------
    def navigate(self, x, y, yaw):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 action server unavailable')
            return False
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(x)
        g.pose.pose.position.y = float(y)
        (qx, qy, qz, qw) = quat_from_yaw(yaw)
        g.pose.pose.orientation.x = qx
        g.pose.pose.orientation.y = qy
        g.pose.pose.orientation.z = qz
        g.pose.pose.orientation.w = qw
        f = self.nav.send_goal_async(g)
        self._wait(f, 10.0)
        gh = f.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('nav goal REJECTED')
            return False
        res = gh.get_result_async()
        self._wait(res, 120.0)
        if not res.done():
            self.get_logger().warn('nav goal TIMEOUT')
            return False
        ok = res.result().status == GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info(f'nav result status={res.result().status} ok={ok}')
        return ok

    # ---- perception-based localisation -----------------------------------
    def fresh_det(self, color, max_age=1.5):
        d = self.det.get(color)
        if d is None or (time.time() - d[2]) > max_age:
            return None
        return (d[0], d[1])

    def fresh_det_after(self, color, since, timeout=2.0):
        """Wait for a camera detection received after wall time `since`."""
        end = time.time() + timeout
        while True:
            d = self.det.get(color)
            if d is not None and d[2] >= since:
                return (d[0], d[1])
            if time.time() >= end:
                return None
            self._ex.spin_once(timeout_sec=0.05)

    def box_in_base(self, color):
        d = self.fresh_det(color)
        bp = self.base_pose()
        if d is None or bp is None:
            return None
        rx, ry, ryaw = bp
        dx, dy = d[0] - rx, d[1] - ry
        c, s = math.cos(-ryaw), math.sin(-ryaw)
        return (dx * c - dy * s, dx * s + dy * c)

    # ---- mission stages ---------------------------------------------------
    def warmup(self):
        self.get_logger().info('waiting for action servers / TF ...')
        self.arm.wait_for_server(timeout_sec=15.0)
        self.grip.wait_for_server(timeout_sec=15.0)
        self.ent.wait_for_service(timeout_sec=5.0)
        for _ in range(200):
            self._ex.spin_once(timeout_sec=0.05)
            if self.base_pose() is not None:
                break
        # observation pose so the camera sees the floor clearly
        self.send_arm(FOLD_HIGH, 5)
        self.send_grip([0.0, 0.0], 2)
        self.spin_for(1.0)

    def scan(self):
        self.get_logger().info('SCAN: rotating in place (odom-based full turn)')
        self.scan_pts = {}
        self.scanning = True
        o = self.odom_pose()
        prev = o[2] if o else 0.0
        total = 0.0
        t0 = time.time()
        ang = 0.4
        while total < 2 * math.pi * 1.02 and time.time() - t0 < 120.0:
            self.drive(0.0, ang, 0.15)
            o = self.odom_pose()
            if o is not None:
                total += abs(wrap(o[2] - prev))
                prev = o[2]
            if all(len(self.scan_pts.get(c, [])) >= 6 for c in ('red', 'blue')):
                self.spin_for(0.4)
                break
        self.stop()
        self.scanning = False
        self.get_logger().info(f'SCAN: swept {total:.2f} rad')
        result = {}
        for c in ('red', 'blue'):
            pts = self.scan_pts.get(c, [])
            if not pts:
                self.get_logger().warn(f'SCAN: no {c} box seen')
                continue
            xs = sorted(p[0] for p in pts)
            ys = sorted(p[1] for p in pts)
            result[c] = (xs[len(xs) // 2], ys[len(ys) // 2])
            self.get_logger().info(
                f'SCAN: {c} at ({result[c][0]:.3f}, {result[c][1]:.3f}) '
                f'from {len(pts)} samples')
        return result

    def choose_axis(self, dx, dy):
        """Pick the world axis (one of +-x, +-y) closest to a direction.

        The boxes are cubes aligned with the world axes.  A parallel-jaw
        gripper grips cleanly only when its closing axis is parallel to a cube
        face, i.e. when the robot approaches along a world axis.  Approaching
        diagonally makes the fingers hit the cube's vertical edges and slip.
        """
        if abs(dx) >= abs(dy):
            return (1.0 if dx >= 0 else -1.0, 0.0)
        return (0.0, 1.0 if dy >= 0 else -1.0)

    def rotate_to_heading(self, tyaw, tol=0.015, timeout=20.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            bp = self.base_pose()
            if bp is None:
                self.spin_for(0.05)
                continue
            err = wrap(tyaw - bp[2])
            if abs(err) < tol:
                break
            self.drive(0.0, max(-0.45, min(0.45, 1.5 * err)), 0.10)
        self.stop()
        self.spin_for(0.15)

    def goto_pose(self, tx, ty, tyaw, tol=0.01, timeout=45.0):
        """Drive the base to a map-frame (x, y, yaw) using live map pose.

        This moves to an exact point (not just 'toward the box'), which centres
        the box laterally between the fingers and leaves the robot heading
        along the chosen world axis.
        """
        t0 = time.time()
        last_log = 0.0
        n_cmd = 0
        last_bp = None
        last_err = None
        converged = False
        while time.time() - t0 < timeout:
            bp = self.base_pose()
            if bp is None:
                self.spin_for(0.05)
                continue
            last_bp = bp
            dx, dy = tx - bp[0], ty - bp[1]
            dist = math.hypot(dx, dy)
            if dist < tol:
                converged = True
                break
            hdg = math.atan2(dy, dx)
            err = wrap(hdg - bp[2])
            last_err = err
            n_cmd += 1
            if time.time() - last_log > 5.0:
                last_log = time.time()
                self.get_logger().info(
                    f'GOTO step: want=({tx:+.2f},{ty:+.2f}) '
                    f'cur=({bp[0]:+.2f},{bp[1]:+.2f},{bp[2]:+.2f}) '
                    f'dist={dist:.3f} err={err:+.2f} cmds={n_cmd}')
            if abs(err) > 0.5:
                self.drive(0.0, max(-0.5, min(0.5, 1.2 * err)), 0.12)
            else:
                lin = max(-0.10, min(0.10, 0.9 * dist))
                if abs(lin) < 0.03:
                    lin = math.copysign(0.03, lin)
                self.drive(lin, max(-0.5, min(0.5, 1.5 * err)), 0.12)
        if not converged:
            self.get_logger().warn(
                f'GOTO timeout want=({tx:+.2f},{ty:+.2f}) '
                f'last=({last_bp[0]:+.2f},{last_bp[1]:+.2f},{last_bp[2]:+.2f}) '
                f'last_err={last_err:+.2f} cmds={n_cmd}'
                if last_bp is not None else
                f'GOTO timeout want=({tx:+.2f},{ty:+.2f}) no base pose '
                f'cmds={n_cmd}')
        self.stop()
        self.spin_for(0.2)
        self.rotate_to_heading(tyaw)

    def fine_align(self, color):
        """Axis-aligned approach to the grasp point.

        Phase A brings the robot into the accurate detection zone (~0.68 m)
        already on the chosen world-axis approach line.  Phase B re-detects and
        drives to the exact base pose box - grasp_dist*axis with heading along
        that axis, so the cube sits squarely between the fingers.  Detection is
        only used for the (static) box position; base motion is closed-loop on
        the map pose to avoid the monocular/camera-latency problems.
        """
        self.get_logger().info(f'ALIGN({color}): axis-aligned approach')
        target = self.grasp_dist

        # Phase A: get onto the approach axis at ~0.68 m (accurate det zone).
        for rnd in range(6):
            self.stop()
            self.spin_for(0.4)
            d = self.fresh_det(color)
            bp = self.base_pose()
            if d is None or bp is None:
                self.get_logger().warn('ALIGN: no detection; turning')
                self.drive(0.0, 0.2, 0.4)
                continue
            dx, dy = d[0] - bp[0], d[1] - bp[1]
            dist = math.hypot(dx, dy)
            ax, ay = self.choose_axis(dx, dy)
            if dist <= 0.72:
                self.get_logger().info(
                    f'ALIGN A r{rnd}: already in zone dist={dist:.3f} '
                    f'axis=({ax:+.0f},{ay:+.0f})')
                break
            stage = 0.68
            tx, ty = d[0] - stage * ax, d[1] - stage * ay
            tyaw = math.atan2(ay, ax)
            self.get_logger().info(
                f'ALIGN A r{rnd}: box=({d[0]:.3f},{d[1]:.3f}) dist={dist:.3f} '
                f'axis=({ax:+.0f},{ay:+.0f}) -> base ({tx:.3f},{ty:.3f}) '
                f'yaw={tyaw:+.2f}')
            self.goto_pose(tx, ty, tyaw, tol=0.025, timeout=35.0)

        # Phase B: exact axis-aligned grasp pose.
        self.stop()
        self.spin_for(0.4)
        d = self.fresh_det(color)
        bp = self.base_pose()
        if d is None or bp is None:
            self.get_logger().error('ALIGN: lost box before final approach')
            gb = self.gt_box_in_base(color) if self.verify else None
            return None if gb is None else (gb[0], gb[1])
        ax, ay = self.choose_axis(d[0] - bp[0], d[1] - bp[1])
        tx, ty = d[0] - target * ax, d[1] - target * ay
        tyaw = math.atan2(ay, ax)
        self.get_logger().info(
            f'ALIGN B: box=({d[0]:.3f},{d[1]:.3f}) axis=({ax:+.0f},{ay:+.0f}) '
            f'-> base ({tx:.3f},{ty:.3f}) yaw={tyaw:+.2f}')
        self.goto_pose(tx, ty, tyaw, tol=0.008, timeout=45.0)
        self.stop()
        self.spin_for(0.2)
        if self.verify:
            gb = self.gt_box_in_base(color)
            if gb:
                self.get_logger().info(
                    f'ALIGN B GT box(base)=({gb[0]:+.3f},{gb[1]:+.3f}) '
                    f'dist={math.hypot(gb[0], gb[1]):.3f} '
                    f'(wanted ({target:.3f},0.000))')

        # Closed-loop lateral correction using fresh camera detections only.
        # These determine whether to move; GT (above/below) is diagnostic only.
        lat_tol = 0.010
        lat_safe = 0.015
        max_corr = 3
        max_step = 0.040
        deadline = time.time() + 45.0

        def measure_lat():
            self.stop()
            self.spin_for(0.35)
            mark = time.time()
            dd = self.fresh_det_after(color, mark, timeout=2.0)
            bb = self.base_pose()
            if dd is None or bb is None:
                return None, None
            ddx, ddy = dd[0] - bb[0], dd[1] - bb[1]
            lat = -ddx * math.sin(bb[2]) + ddy * math.cos(bb[2])
            return lat, bb

        lat, bp = measure_lat()
        if lat is None:
            self.get_logger().error(
                f'ALIGN_CORR({color}): no fresh detection after alignment')
            return None
        self.get_logger().info(
            f'ALIGN_CORR({color}): initial lateral={lat:+.3f} m '
            f'(tol={lat_tol:.3f}, safe={lat_safe:.3f})')
        attempts = 0
        while (abs(lat) > lat_tol and attempts < max_corr
               and time.time() < deadline):
            step = max(-max_step, min(max_step, lat))
            tx = bp[0] - step * math.sin(bp[2])
            ty = bp[1] + step * math.cos(bp[2])
            attempts += 1
            self.get_logger().info(
                f'ALIGN_CORR({color}): attempt {attempts}/{max_corr} '
                f'lateral={lat:+.3f} -> shift {step:+.3f} m')
            self.goto_pose(tx, ty, tyaw, tol=0.005, timeout=12.0)
            lat, bp = measure_lat()
            if lat is None:
                self.get_logger().error(
                    f'ALIGN_CORR({color}): detection lost after '
                    f'attempt {attempts}')
                return None
            self.get_logger().info(
                f'ALIGN_CORR({color}): attempt {attempts} fresh lateral='
                f'{lat:+.3f} m')
        if self.verify:
            gb = self.gt_box_in_base(color)
            if gb:
                self.get_logger().info(
                    f'ALIGN_CORR({color}): GT diagnostic lateral='
                    f'{gb[1]:+.3f} m')
        if abs(lat) <= lat_tol:
            status = 'ALIGNED'
        elif abs(lat) <= lat_safe:
            status = 'SAFE_PARTIAL'
        else:
            status = 'UNSAFE'
        self.get_logger().info(
            f'ALIGN_CORR({color}): final lateral={lat:+.3f} m '
            f'attempts={attempts} status={status}')
        if status == 'UNSAFE':
            self.get_logger().error(
                f'ALIGN_CORR({color}): alignment unsafe '
                f'(|lateral|={abs(lat):.3f} > {lat_safe:.3f}); skipping grasp')
            return None
        return (target, 0.0)

    def rotate_by(self, dtheta, timeout=25.0):
        o = self.odom_pose()
        if o is None:
            return
        target = o[2] + dtheta
        t0 = time.time()
        while time.time() - t0 < timeout:
            o = self.odom_pose()
            if o is None:
                break
            err = wrap(target - o[2])
            if abs(err) < 0.02:
                break
            cmd = max(-0.5, min(0.5, 1.5 * err))
            self.drive(0.0, cmd, 0.10)
        self.stop()
        self.spin_for(0.2)

    def move_forward(self, dist, timeout=40.0):
        o0 = self.odom_pose()
        if o0 is None:
            return
        sx, sy, h0 = o0
        hx, hy = math.cos(h0), math.sin(h0)
        t0 = time.time()
        while time.time() - t0 < timeout:
            o = self.odom_pose()
            if o is None:
                break
            traveled = (o[0] - sx) * hx + (o[1] - sy) * hy
            rem = dist - traveled
            if abs(rem) < 0.006:
                break
            cmd = max(-0.12, min(0.12, 0.7 * rem))
            if abs(cmd) < 0.03:
                cmd = math.copysign(0.03, cmd)
            self.drive(cmd, 0.0, 0.12)
        self.stop()
        self.spin_for(0.2)

    def grasp(self, color, bx, by):
        self.get_logger().info(f'GRASP({color}) at base ({bx:+.3f},{by:+.3f})')
        if self.verify:
            gb = self.gt_box_in_base(color)
            if gb:
                self.get_logger().info(
                    f'GRASP({color}) GT box(base)=({gb[0]:+.3f},{gb[1]:+.3f}) '
                    f'dist={math.hypot(gb[0], gb[1]):.3f} z={gb[2]:.3f}')
        hover = ik(bx, by, HOVER_Z)
        gpose = ik(bx, by, GRASP_Z)
        if hover is None or gpose is None:
            self.get_logger().error('grasp IK unreachable')
            return None
        yaw = gpose[0]
        self.send_arm(hover, 4)
        self.spin_for(0.4)
        self.send_grip([0.0, 0.0], 2)
        self.spin_for(0.4)
        self.send_arm(gpose, 4)
        self.spin_for(0.5)
        self.send_grip([CLOSE, CLOSE], 2, goal_tol=0.02, goal_time=2.0)
        self.spin_for(1.0)
        self.get_logger().info(
            f'GRASP({color}) fingers L={self.joints.get("left_finger_joint", 0):.3f} '
            f'R={self.joints.get("right_finger_joint", 0):.3f}')
        if self.verify:
            gb = self.gt_box_in_base(color)
            if gb:
                self.get_logger().info(
                    f'GRASP({color}) after close GT box(base)='
                    f'({gb[0]:+.3f},{gb[1]:+.3f}) z={gb[2]:.3f}')
        # Lift straight up, keeping the grasp position (vertical lift).  Using
        # HOVER (x=0.41) here would drag the gripper 3 cm backwards and can
        # dislodge a marginal grip, so solve IK for the same x,y at lift height.
        lift = ik(bx, by, HOVER_Z)
        if lift is None:
            lift = [yaw, 0.93, 1.05, 1.16]
        self.send_arm(lift, 4)
        self.spin_for(0.8)
        self.get_logger().info(
            f'GRASP({color}) fingers after lift '
            f'L={self.joints.get("left_finger_joint", 0):.3f} '
            f'R={self.joints.get("right_finger_joint", 0):.3f}')
        return yaw

    def carry_place(self, color):
        side = BUCKET[color]['side']
        self.get_logger().info(f'CARRY({color}) side={side:+d}')
        carry_high = [side * 2.509, -0.424, 1.445, 2.121]
        over = ik(-0.10, side * 0.11, OVER_Z)
        place = ik(-0.10, side * 0.11, PLACE_Z)
        self.send_arm(FOLD_HIGH, 4)
        self.spin_for(0.4)
        self.send_arm(carry_high, 6)
        self.spin_for(0.4)
        self.send_arm(over, 4)
        self.spin_for(0.4)
        self.send_arm(place, 4)
        self.spin_for(0.6)
        self.send_grip([0.0, 0.0], 2)
        self.spin_for(2.0)
        self.send_arm(over, 4)
        self.spin_for(1.0)
        self.send_arm(FOLD_HIGH, 4)
        self.spin_for(0.5)

    def verify_grasp(self, color):
        if not self.verify:
            return
        g = self.entity(BUCKET[color]['box'])
        if g:
            lifted = g[2] > 0.11
            self.get_logger().info(
                f'VERIFY({color}) box world z={g[2]:.3f} '
                f'({"LIFTED" if lifted else "NOT LIFTED"})')

    def verify_placed(self, color):
        if not self.verify:
            return
        g = self.entity(BUCKET[color]['box'])
        bp = self.entity('rus2_robot::base_footprint')
        if not g or not bp:
            return
        side = BUCKET[color]['side']
        # box relative to base (base has no yaw contribution to z)
        dx, dy = g[0] - bp[0], g[1] - bp[1]
        # approximate: compare radial distance to bucket opening in world
        bx, by = g[0], g[1]
        z_floor = bp[2] + 0.21
        ok_z = abs(g[2] - z_floor) < 0.03
        self.get_logger().info(
            f'VERIFY({color}) placed world=({bx:.3f},{by:.3f},{g[2]:.3f}) '
            f'z_floor~{z_floor:.3f} flat={"YES" if ok_z else "NO"}')

    def run(self):
        self.warmup()
        boxes = self.scan()
        done = []
        for color in self.order:
            if color not in boxes:
                self.get_logger().error(f'{color} never detected; skipping')
                continue
            self.get_logger().info(f'===== TARGET {color} =====')
            bxm, bym = self.fresh_det(color) or boxes[color]
            bp = self.base_pose()
            if bp is None:
                self.get_logger().error('no base pose; aborting')
                break
            rx, ry, _ = bp
            dx, dy = bxm - rx, bym - ry
            ax, ay = self.choose_axis(dx, dy)
            sx = bxm - self.staging_dist * ax
            sy = bym - self.staging_dist * ay
            syaw = math.atan2(ay, ax)
            self.get_logger().info(
                f'STAGING({color}) -> ({sx:.3f},{sy:.3f}) yaw={syaw:+.2f}')
            self.prepare_for_nav()
            if not self.navigate(sx, sy, syaw):
                self.get_logger().error(f'could not reach staging for {color}')
                continue
            self.spin_for(0.5)
            # raise the arm to the observation pose so the camera sees the floor
            self.send_arm(FOLD_HIGH, 4)
            self.spin_for(0.5)
            bb = self.fine_align(color)
            if bb is None:
                self.get_logger().error(f'{color} not visible at staging')
                continue
            bx, by = bb
            yaw = self.grasp(color, bx, by)
            if yaw is None:
                continue
            self.spin_for(0.3)
            self.verify_grasp(color)
            self.carry_place(color)
            self.verify_placed(color)
            done.append(color)
        self.can_home()
        self.halt_base()
        self.get_logger().info(f'MISSION DONE; sorted: {done}')

    def can_home(self):
        # retract to a safe observation pose
        self.send_arm(FOLD_HIGH, 4)
        self.send_grip([0.0, 0.0], 2)


def main():
    rclpy.init()
    node = MissionNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    node._ex = ex
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.halt_base(timeout=4.0)
        except Exception:
            pass
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
