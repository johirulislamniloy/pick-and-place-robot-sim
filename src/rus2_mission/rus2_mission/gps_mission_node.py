#!/usr/bin/env python3
"""Phase-3 GPS-guided sorting mission with manual terminal target input.

Flow (objects are never teleported; detection supplies object poses and
ground truth is used only for verification/logging):
  1. Read two GPS targets (lat lon) interactively from the terminal.
  2. Convert each target to map coordinates using navsat_transform_node's
     /fromLL service.
  3. Do a full 360-degree lidar sweep at spawn so SLAM/Nav2 know enough of
     the initially unknown 20x20 world to plan.
  4. For each GPS target:
       navigate to the target (with explore/replan fallback if it lies in
       still-unmapped space), raise the arm, rotate a full 360 degrees while
       collecting red/blue detections, then sort the detected object whose
       nearest GPS target is the current one.
  5. Sort any remaining object seen from the other target, park and finish.
     Red goes to the right bucket (side=-1), blue to the left (side=+1),
     reusing the verified Method-A grasp/carry/place sequence unchanged.
"""
import math
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as MsgDuration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from gazebo_msgs.srv import GetEntityState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from trajectory_msgs.msg import JointTrajectoryPoint
from robot_localization.srv import FromLL

from rus2_mission.mission_node import (ARM, GRIP, MissionNode, FOLD_HIGH,
                                       TRAVEL, quat_from_yaw)

MAX_MAP_COORD = 9.5


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class GpsMissionNode(MissionNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('nav_timeout', 300.0)
        self.nav_timeout = float(self.get_parameter('nav_timeout').value)
        self.from_ll = self.create_client(FromLL, '/fromLL')
        self.scan_msg = None
        self.scan_time = 0.0
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.map_msg = None
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(
            OccupancyGrid, '/map', self._on_map, map_qos)
        self.all_scan_pts = {'red': [], 'blue': []}
        self.targets = []

    def _wait(self, fut, timeout):
        # Base mission busy-spins whenever any callback is pending (it has
        # high-rate /joint_states, /odom and /scan subscriptions), which can
        # sit at ~100% CPU for the whole navigation wait.  Yield briefly
        # between executor turns; 5 ms still gives ~200 Hz responsiveness.
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            self._ex.spin_once(timeout_sec=0.02)
            if not fut.done():
                time.sleep(0.005)
        return fut.done()

    # ---- low-RTF timeout scaling for the reused Method-A helpers ---------
    # Base MissionNode's closed-loop helpers use wall-clock timeouts sized
    # for a near-real-time Gazebo.  At RTF ~0.16 the same motion takes ~6x
    # longer in wall time, so the base timeouts expire mid-approach.  These
    # overrides change ONLY the timeouts; the control law, grasp trajectories
    # and bucket placement stay exactly Method A.
    def rotate_to_heading(self, tyaw, tol=0.015, timeout=20.0):
        return super().rotate_to_heading(
            tyaw, tol=tol, timeout=timeout * 5.0)

    def goto_pose(self, tx, ty, tyaw, tol=0.01, timeout=45.0):
        return super().goto_pose(
            tx, ty, tyaw, tol=tol, timeout=timeout * 4.0)

    def rotate_by(self, dtheta, timeout=25.0):
        return super().rotate_by(dtheta, timeout=timeout * 4.0)

    def move_forward(self, dist, timeout=40.0):
        return super().move_forward(dist, timeout=timeout * 4.0)

    def entity(self, name):
        if not self.ent.service_is_ready():
            return None
        r = GetEntityState.Request()
        r.name = name
        r.reference_frame = 'world'
        f = self.ent.call_async(r)
        if not self._wait(f, 15.0):
            return None
        res = f.result()
        if res is None or not res.success:
            return None
        p = res.state.pose.position
        return (p.x, p.y, p.z)

    def entity_pose(self, name):
        if not self.ent.service_is_ready():
            return None
        r = GetEntityState.Request()
        r.name = name
        r.reference_frame = 'world'
        f = self.ent.call_async(r)
        if not self._wait(f, 15.0):
            return None
        res = f.result()
        if res is None or not res.success:
            return None
        p = res.state.pose.position
        q = res.state.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, p.z, yaw)

    # ---- live lidar/map callbacks ---------------------------------------
    def _on_scan(self, msg):
        self.scan_msg = msg
        self.scan_time = time.time()

    def _on_map(self, msg):
        self.map_msg = msg

    def _map_inside(self, x, y, margin=0.05):
        m = self.map_msg
        if m is None or not m.data:
            return False
        info = m.info
        ox = info.origin.position.x
        oy = info.origin.position.y
        w = info.width * info.resolution
        h = info.height * info.resolution
        return (ox + margin <= x <= ox + w - margin
                and oy + margin <= y <= oy + h - margin)

    def _map_cell_value(self, x, y):
        m = self.map_msg
        if m is None or not m.data:
            return None
        info = m.info
        mx = int(math.floor((x - info.origin.position.x) / info.resolution))
        my = int(math.floor((y - info.origin.position.y) / info.resolution))
        if mx < 0 or my < 0 or mx >= info.width or my >= info.height:
            return None
        return m.data[my * info.width + mx]

    def _front_clearance(self, half_angle=0.50):
        """Minimum finite lidar range in a forward sector (base frame)."""
        if self.scan_msg is None or (time.time() - self.scan_time) > 1.0:
            return None
        msg = self.scan_msg
        best = None
        n = len(msg.ranges)
        for i in range(n):
            if not math.isfinite(msg.ranges[i]):
                continue
            ang = msg.angle_min + i * msg.angle_increment
            if abs(wrap_angle(ang)) <= half_angle:
                if best is None or msg.ranges[i] < best:
                    best = msg.ranges[i]
        return best

    # ---- manual GPS input / conversion ----------------------------------
    def _convert_ll(self, lat, lon, alt=0.0):
        if not self.from_ll.wait_for_service(timeout_sec=30.0):
            raise RuntimeError('/fromLL service unavailable (is navsat running?)')
        req = FromLL.Request()
        req.ll_point.latitude = float(lat)
        req.ll_point.longitude = float(lon)
        req.ll_point.altitude = float(alt)
        last_error = '/fromLL call timed out'
        # A freshly-started client can see the service in the ROS graph a
        # moment before the DDS request/response endpoints are matched, so a
        # first request can be dropped.  Use a generous per-attempt timeout
        # so a slow-but-live server response is not abandoned mid-flight and
        # retried (overlapping requests only add load).
        for attempt in range(1, 4):
            self.spin_for(0.4 if attempt == 1 else 0.2)
            call_t0 = time.time()
            fut = self.from_ll.call_async(req)
            if not self._wait(fut, 30.0):
                last_error = '/fromLL call timed out'
                self.get_logger().warn(
                    f'/fromLL attempt {attempt} timed out after '
                    f'{time.time() - call_t0:.1f}s; retrying')
                continue
            res = fut.result()
            if res is None:
                last_error = '/fromLL returned no response'
                self.get_logger().warn(
                    f'/fromLL attempt {attempt} returned no response; retrying')
                continue
            self.get_logger().info(
                f'/fromLL reply in {time.time() - call_t0:.2f}s')
            return res.map_point
        raise RuntimeError(last_error)

    def read_gps_targets(self):
        print('=' * 72, flush=True)
        print('GPS MISSION: enter two GPS search targets (lat lon)', flush=True)
        print('Example: 23.810321335 90.412454230', flush=True)
        print('=' * 72, flush=True)
        targets = []
        idx = 1
        while len(targets) < 2:
            try:
                line = input(f'GPS target {idx} (lat lon): ')
            except EOFError as exc:
                raise RuntimeError(
                    'GPS target input closed (stdin EOF)') from exc
            parts = line.replace(',', ' ').split()
            if len(parts) not in (2, 3):
                print('Expected: <lat> <lon> [alt]', flush=True)
                continue
            try:
                lat = float(parts[0])
                lon = float(parts[1])
                alt = float(parts[2]) if len(parts) == 3 else 0.0
            except ValueError:
                print('Invalid number; expected lat lon', flush=True)
                continue
            if not (math.isfinite(lat) and math.isfinite(lon)
                    and math.isfinite(alt)):
                print('Latitude/longitude must be finite', flush=True)
                continue
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                print('Latitude must be -90..90 and longitude -180..180',
                      flush=True)
                continue
            try:
                p = self._convert_ll(lat, lon, alt)
            except RuntimeError as exc:
                print(f'ERROR: {exc}', flush=True)
                self.get_logger().error(str(exc))
                raise
            if abs(p.x) > MAX_MAP_COORD or abs(p.y) > MAX_MAP_COORD:
                print(f'Target maps outside the 20x20 m world: '
                      f'({p.x:.3f}, {p.y:.3f}); please re-enter', flush=True)
                continue
            t = {
                'id': f'gps_target_{idx}',
                'lat': lat, 'lon': lon, 'alt': alt,
                'x': p.x, 'y': p.y,
            }
            targets.append(t)
            msg = (f'GPS target {idx}: lat={lat:.9f} lon={lon:.9f} '
                   f'-> map ({p.x:+.3f}, {p.y:+.3f})')
            print(msg, flush=True)
            self.get_logger().info(msg)
            idx += 1
        return targets

    # ---- trajectory helper with low-RTF-safe completion timeout ---------
    def send_traj(self, client, names, pos, secs, goal_tol=None,
                  goal_time=None):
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
        # Under a low Gazebo real-time factor an N-second trajectory takes
        # much longer in wall time; wait for actual completion instead of
        # moving on while the previous motion is still running.  Include the
        # controller's goal_time_tolerance (sim time) in the wall budget.
        hold = float(goal_time) if goal_time is not None else 0.0
        timeout = max(secs + 12.0, (secs + hold) * 15.0 + 20.0)
        if not self._wait(res, timeout):
            self.get_logger().warn(
                f'{names[0]}.. trajectory TIMEOUT after {timeout:.0f}s wall')
            return True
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

    # ---- low-RTF arm settle tolerance -----------------------------------
    def send_arm(self, pos, secs=5, goal_tol=0.03, goal_time=3.0):
        # At low RTF the effort-controlled arm can still be converging when
        # the default 3 s goal_time_tolerance expires, making the controller
        # abort mid-descent (seen once during a blue grasp).  Allow extra
        # settle time in simulation time; targets, trajectory timing and the
        # Method-A control sequence are unchanged.
        return super().send_arm(
            pos, secs, goal_tol, max(float(goal_time), 15.0))

    # ---- full 360-degree rotation ---------------------------------------
    def full_turn(self, label, collect):
        self.scan_pts = {}
        self.scanning = collect
        o = self.odom_pose()
        prev = o[2] if o else 0.0
        total = 0.0
        t0 = time.time()
        ang = 0.4
        self.get_logger().info(
            f'GPS_SCAN[{label}]: rotating 360 deg'
            + (' (collecting detections)' if collect else ' (lidar map sweep)'))
        while total < 2.0 * math.pi * 1.02 and time.time() - t0 < 240.0:
            self.drive(0.0, ang, 0.15)
            o = self.odom_pose()
            if o is not None:
                total += abs(wrap_angle(o[2] - prev))
                prev = o[2]
        self.stop()
        self.scanning = False
        self.get_logger().info(f'GPS_SCAN[{label}]: swept {total:.2f} rad')
        result = {}
        if collect:
            for c in ('red', 'blue'):
                pts = self.scan_pts.get(c, [])
                if not pts:
                    self.get_logger().warn(
                        f'GPS_SCAN[{label}]: no {c} box seen')
                    continue
                xs = sorted(p[0] for p in pts)
                ys = sorted(p[1] for p in pts)
                result[c] = (xs[len(xs) // 2], ys[len(ys) // 2])
                self.all_scan_pts[c].extend(pts)
                self.get_logger().info(
                    f'GPS_SCAN[{label}]: {c} at '
                    f'({result[c][0]:.3f}, {result[c][1]:.3f}) '
                    f'from {len(pts)} samples')
        return result

    def scan_360(self, label):
        return self.full_turn(label, collect=True)

    def median_box(self, color):
        pts = self.all_scan_pts.get(color, [])
        if not pts:
            return None
        xs = sorted(p[0] for p in pts)
        ys = sorted(p[1] for p in pts)
        return (xs[len(xs) // 2], ys[len(ys) // 2])

    # ---- unknown-world navigation ---------------------------------------
    def _navigate_timed(self, x, y, yaw, timeout):
        """NavigateToPose with a configurable wall timeout and goal cancel."""
        if not self.nav.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 action server unavailable')
            return False
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(x)
        g.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(yaw)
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
        if not self._wait(res, timeout):
            self.get_logger().warn(
                f'nav goal TIMEOUT after {timeout:.0f}s wall')
            cancel_f = gh.cancel_goal_async()
            self._wait(cancel_f, 5.0)
            return False
        ok = res.result().status == GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info(f'nav result status={res.result().status} ok={ok}')
        return ok

    def _map_stamp(self):
        m = self.map_msg
        if m is None:
            return None
        return (m.header.stamp.sec, m.header.stamp.nanosec)

    def _wait_fresh_map(self, old_stamp, timeout=35.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.spin_for(0.2)
            cur = self._map_stamp()
            if cur is not None and cur != old_stamp:
                return True
        return False

    def _choose_explore_point(self, tx, ty):
        """Pick a safe intermediate Nav2 goal inside the currently-mapped
        costmap toward the still-unmapped GPS target."""
        bp = self.base_pose()
        if bp is None or self.map_msg is None:
            return None
        dx, dy = tx - bp[0], ty - bp[1]
        dist = math.hypot(dx, dy)
        if dist < 0.30:
            return None
        base = math.atan2(dy, dx)
        offsets = [0.0, 0.26, -0.26, 0.52, -0.52, 0.79, -0.79,
                   1.05, -1.05, 1.31, -1.31]
        max_step = min(dist, 1.8)
        if max_step < 0.35:
            return None
        for off in offsets:
            ang = base + off
            ux, uy = math.cos(ang), math.sin(ang)
            d = max_step
            unknown = None
            while d >= 0.34:
                px = bp[0] + d * ux
                py = bp[1] + d * uy
                if self._map_inside(px, py, margin=0.20):
                    val = self._map_cell_value(px, py)
                    if val is not None and val < 50:
                        if val == 0:
                            return (px, py, ang, d)
                        if unknown is None:
                            unknown = (px, py, ang, d)
                d -= 0.15
            # Stay as close to the target direction as possible; if the only
            # in-bounds cells along this ray are still unknown, Nav2's
            # allow_unknown planner can safely use them and the lidar will
            # reveal the rest as we move.
            if unknown is not None:
                return unknown
        return None

    def _resolve_nav_yaw(self, x, y, yaw):
        """Yaw for a Nav2 goal.

        When no final heading is required (yaw is None), face along the
        current approach direction.  DWB here has min_vel_x = 0 (no reverse),
        so asking for a goal heading opposite the approach makes the robot
        spin in place just outside the position tolerance and trip the
        progress checker forever.
        """
        if yaw is not None:
            return yaw
        bp = self.base_pose()
        if bp is None:
            return 0.0
        dx, dy = x - bp[0], y - bp[1]
        if math.hypot(dx, dy) < 0.35:
            return bp[2]
        return math.atan2(dy, dx)

    def navigate_to_point(self, x, y, yaw=None, label='target', max_iters=25):
        """Reach a map point in a possibly initially-unknown world.

        Nav2 refuses goals outside the current SLAM map ("off the global
        costmap").  Until the target is inside the map, move toward it via
        Nav2 to intermediate points inside the known map, which lets the
        lidar/SLAM reveal more space.  Once the target is mapped, Nav2 plans
        through unknown space (allow_unknown) with the live costmaps.
        """
        self.prepare_for_nav()
        nav_failures = 0
        reveals = 0
        for iteration in range(1, max_iters + 1):
            if self._map_inside(x, y, margin=0.05):
                gyaw = self._resolve_nav_yaw(x, y, yaw)
                self.get_logger().info(
                    f'GPS_NAV[{label}]: goal inside live map, Nav2 -> '
                    f'({x:+.3f},{y:+.3f}, yaw={gyaw:+.2f})')
                if self._navigate_timed(x, y, gyaw, self.nav_timeout):
                    self.get_logger().info(
                        f'GPS_NAV[{label}]: reached ({x:+.3f},{y:+.3f})')
                    return True
                nav_failures += 1
                self.get_logger().warn(
                    f'GPS_NAV[{label}]: attempt {nav_failures} failed; '
                    'revealing and retrying')
                self.clear_costmaps()
                if nav_failures > 2:
                    return False
                self.full_turn(f'{label}_reveal{nav_failures}',
                               collect=False)
                self.clear_costmaps()
                continue

            pt = self._choose_explore_point(x, y)
            if pt is None:
                reveals += 1
                self.get_logger().warn(
                    f'GPS_EXPLORE[{label}]: no mapped frontier point; '
                    f'360 deg sweep {reveals}')
                if reveals > 3:
                    return False
                self.full_turn(f'{label}_explore_reveal{reveals}',
                               collect=False)
                self._wait_fresh_map(self._map_stamp())
                self.clear_costmaps()
                continue
            ex, ey, eyaw, step = pt
            self.get_logger().info(
                f'GPS_EXPLORE[{label}]: target outside map; Nav2 -> '
                f'intermediate ({ex:+.3f},{ey:+.3f}) step={step:.2f} m '
                f'(iter {iteration})')
            ok = self._navigate_timed(
                ex, ey, eyaw, min(240.0, self.nav_timeout))
            self._wait_fresh_map(self._map_stamp())
            self.clear_costmaps()
            if not ok:
                self.get_logger().warn(
                    f'GPS_EXPLORE[{label}]: intermediate goal failed; '
                    '360 deg sweep')
                self.full_turn(f'{label}_step_reveal{iteration}',
                               collect=False)
                self._wait_fresh_map(self._map_stamp())
                self.clear_costmaps()
        return False

    # ---- sorting one object ---------------------------------------------
    def nearest_target(self, bx, by):
        return min(self.targets,
                   key=lambda t: math.hypot(bx - t['x'], by - t['y']))

    def sort_one(self, color, bx, by, hint_target=None):
        if hint_target is None:
            hint_target = self.nearest_target(bx, by)
        dx = bx - hint_target['x']
        dy = by - hint_target['y']
        if math.hypot(dx, dy) < 1e-6:
            bp = self.base_pose()
            if bp is None:
                self.get_logger().error('no base pose for approach axis')
                return False
            dx, dy = bx - bp[0], by - bp[1]
        ax, ay = self.choose_axis(dx, dy)
        sx = bx - self.staging_dist * ax
        sy = by - self.staging_dist * ay
        syaw = math.atan2(ay, ax)
        self.get_logger().info(f'===== TARGET {color} =====')
        self.get_logger().info(
            f'GPS_SORT({color}): box=({bx:.3f},{by:.3f}) '
            f'axis=({ax:+.0f},{ay:+.0f}) staging=({sx:.3f},{sy:.3f}) '
            f'yaw={syaw:+.2f}')
        # Let Nav2 arrive facing its travel direction (yaw=None).  Requesting
        # the final grasp yaw here makes DWB's RotateToGoal critic spin the
        # robot just outside the 0.25 m position tolerance, where its
        # no-reverse min_vel_x=0 cannot recover; fine_align then sets the
        # exact axis heading with closed-loop direct control as in Method A.
        if not self.navigate_to_point(
                sx, sy, None, label=f'staging_{color}'):
            self.get_logger().error(f'could not reach staging for {color}')
            return False
        self.spin_for(0.5)
        self.send_arm(FOLD_HIGH, 4)
        self.spin_for(0.5)
        # Nav2 arrives facing its travel direction; turn in place to face the
        # detected box so the narrow camera FOV sees it before fine_align.
        bp = self.base_pose()
        if bp is not None:
            face_yaw = math.atan2(by - bp[1], bx - bp[0])
            self.get_logger().info(
                f'FACE({color}): rotate to box bearing {face_yaw:+.2f}')
            self.rotate_to_heading(face_yaw, tol=0.03, timeout=25.0)
            self.spin_for(0.3)
        bb = self.fine_align(color)
        if bb is None:
            self.get_logger().error(f'{color} not visible at staging')
            return False
        bx_b, by_b = bb
        yaw = self.grasp(color, bx_b, by_b)
        if yaw is None:
            return False
        self.spin_for(0.3)
        self.verify_grasp(color)
        self.carry_place(color)
        self.verify_placed(color)
        return True

    # ---- mission ---------------------------------------------------------
    def run(self):
        self.targets = self.read_gps_targets()
        self.warmup()

        # A full 360-degree lidar sweep at spawn expands the SLAM map to the
        # lidar range (~6 m) before Nav2 is asked to reach the GPS targets.
        self.prepare_for_nav()
        self.full_turn('initial_map_sweep', collect=False)
        self._wait_fresh_map(self._map_stamp())
        self.clear_costmaps()

        known = {}
        sorted_colors = []
        for i, t in enumerate(self.targets, start=1):
            self.get_logger().info(
                f'===== GPS TARGET {i}: map ({t["x"]:+.3f},{t["y"]:+.3f}) '
                f'lat={t["lat"]:.9f} lon={t["lon"]:.9f} =====')
            if not self.navigate_to_point(
                    t['x'], t['y'], None, label=t['id']):
                self.get_logger().error(
                    f'could not reach GPS target {i} ({t["id"]})')
                continue
            self.stop()
            self.spin_for(0.4)
            self.send_arm(FOLD_HIGH, 4)
            self.spin_for(0.5)
            self.scan_360(t['id'])
            for c in ('red', 'blue'):
                b = self.median_box(c)
                if b is not None:
                    known[c] = b
            # Sort objects whose nearest GPS target is the current target.
            for color in self.order:
                if color in sorted_colors or color not in known:
                    continue
                bx, by = known[color]
                if self.nearest_target(bx, by) is not t:
                    continue
                if self.sort_one(color, bx, by, hint_target=t):
                    sorted_colors.append(color)

        # Any object seen only from the other target, sorted at the end.
        for color in self.order:
            if color in sorted_colors:
                continue
            b = self.median_box(color)
            if b is None:
                self.get_logger().error(f'{color} never detected; skipping')
                continue
            bx, by = b
            t = self.nearest_target(bx, by)
            if self.sort_one(color, bx, by, hint_target=t):
                sorted_colors.append(color)

        self.can_home()
        self.halt_base()
        self.get_logger().info(f'MISSION DONE; sorted: {sorted_colors}')


def main():
    rclpy.init()
    node = GpsMissionNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    node._ex = ex
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001 - mission CLI reports failure
        node.get_logger().error(f'GPS mission failed: {exc}')
        print(f'GPS mission failed: {exc}', flush=True)
        raise SystemExit(1)
    finally:
        try:
            node.halt_base(timeout=4.0)
        except Exception:
            pass
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
