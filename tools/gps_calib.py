#!/usr/bin/env python3
"""Phase-1 GPS calibration: compare Gazebo world pose, /gps/fix and /fromLL.

Runs against a live simulation.  It teleports the robot to a few known world
points ONLY for this calibration test (never during a mission) and reports:

  * Gazebo world (x,y) -> /gps/fix (lat,lon)
  * /gps/fix -> /fromLL -> map (x,y)              (mission-critical path)
  * our WGS84 map->GPS -> /fromLL -> map           (generator roundtrip)

Exit code 0 only if every measured error is <= 0.05 m.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from gazebo_msgs.srv import GetEntityState, SetEntityState
from rus2_gps.local_cartesian import Wgs84LocalCartesian
from robot_localization.srv import FromLL
from sensor_msgs.msg import NavSatFix

DATUM_LAT = 23.8103000
DATUM_LON = 90.4125000
ROBOT = 'rus2_robot'


class Calib(Node):
    def __init__(self):
        super().__init__('phase1_gps_calib')
        self.fix = None
        self.create_subscription(NavSatFix, '/gps/fix', self._fix_cb,
                                 qos_profile_sensor_data)
        self.set_cli = self.create_client(SetEntityState, '/set_entity_state')
        self.get_cli = self.create_client(GetEntityState, '/get_entity_state')
        self.from_ll = self.create_client(FromLL, '/fromLL')
        self.lc = Wgs84LocalCartesian(DATUM_LAT, DATUM_LON, 0.0)

    def _fix_cb(self, msg):
        self.fix = msg

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self, timeout=60.0):
        for name, client in (('set_entity_state', self.set_cli),
                             ('get_entity_state', self.get_cli),
                             ('fromLL', self.from_ll)):
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError(f'service {name} not available')
        start = time.time()
        while time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.fix is not None:
                return
        raise RuntimeError('/gps/fix never arrived')

    def set_state(self, x, y, yaw=0.0):
        req = SetEntityState.Request()
        st = req.state
        st.name = ROBOT
        st.pose.position.x = float(x)
        st.pose.position.y = float(y)
        st.pose.position.z = 0.10
        st.pose.orientation.z = math.sin(yaw / 2.0)
        st.pose.orientation.w = math.cos(yaw / 2.0)
        st.twist.linear.x = st.twist.linear.y = st.twist.linear.z = 0.0
        st.twist.angular.x = st.twist.angular.y = st.twist.angular.z = 0.0
        st.reference_frame = 'world'
        fut = self.set_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        return fut.result()

    def get_state(self):
        req = GetEntityState.Request()
        req.name = ROBOT
        req.reference_frame = 'world'
        fut = self.get_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        return fut.result().state.pose

    def fresh_fix(self, timeout=8.0):
        self.fix = None
        start = time.time()
        while time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.fix is not None and math.isfinite(self.fix.latitude)
                    and math.isfinite(self.fix.longitude)):
                return self.fix
        raise RuntimeError('no fresh finite /gps/fix')

    def from_ll_point(self, lat, lon, alt=0.0):
        req = FromLL.Request()
        req.ll_point.latitude = float(lat)
        req.ll_point.longitude = float(lon)
        req.ll_point.altitude = float(alt)
        fut = self.from_ll.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        return fut.result().map_point


def main():
    rclpy.init()
    node = Calib()
    try:
        node.wait_ready()
        node.spin(2.0)

        print('=' * 74)
        print('PHASE 1 GPS CALIBRATION')
        print(f'datum: lat={DATUM_LAT:.7f} lon={DATUM_LON:.7f} alt=0 '
              '(EARTH_WGS84, ENU)')
        print('=' * 74)

        p0 = node.from_ll_point(DATUM_LAT, DATUM_LON, 0.0)
        print(f'fromLL(datum)                 -> map ({p0.x:+.4f}, {p0.y:+.4f})'
              '  [expected (0,0)]')

        points = [(0.0, 0.0), (2.0, 0.0), (0.0, 2.0), (-1.5, 1.0)]
        rows = []
        for (wx, wy) in points:
            node.set_state(wx, wy, 0.0)
            node.spin(1.2)
            pose = node.get_state()
            fix = node.fresh_fix()
            lat, lon = fix.latitude, fix.longitude
            elat, elon, _ = node.lc.reverse(wx, wy, 0.0)
            p = node.from_ll_point(lat, lon, 0.0)
            err_map = math.hypot(p.x - wx, p.y - wy)
            g = node.from_ll_point(elat, elon, 0.0)
            err_round = math.hypot(g.x - wx, g.y - wy)
            dlat_m = (lat - elat) * 111320.0
            dlon_m = (lon - elon) * 111320.0 * math.cos(math.radians(DATUM_LAT))
            err_gps = math.hypot(dlat_m, dlon_m)
            rows.append((err_map, err_gps, err_round))
            print(f'\nworld ({wx:+.2f},{wy:+.2f})  gazebo=({pose.position.x:+.3f},'
                  f'{pose.position.y:+.3f})')
            print(f'  fix lat={lat:.9f} lon={lon:.9f}')
            print(f'  expected GPS lat={elat:.9f} lon={elon:.9f}  '
                  f'(diff {err_gps*100:.2f} cm)')
            print(f'  /fromLL(fix)        -> map ({p.x:+.4f}, {p.y:+.4f})  '
                  f'error {err_map*100:.2f} cm')
            print(f'  map->GPS->/fromLL   -> map ({g.x:+.4f}, {g.y:+.4f})  '
                  f'error {err_round*100:.2f} cm')

        print('\n' + '-' * 74)
        max_map = max(r[0] for r in rows)
        max_gps = max(r[1] for r in rows)
        max_round = max(r[2] for r in rows)
        ok_map = max_map <= 0.05
        ok_round = max_round <= 0.05
        print(f'max /fromLL(fix) error      : {max_map:.4f} m  '
              f'({"PASS" if ok_map else "FAIL"}, limit 0.05)')
        print(f'max map->GPS->/fromLL error : {max_round:.4f} m  '
              f'({"PASS" if ok_round else "FAIL"}, limit 0.05)')
        print(f'max Gazebo-vs-expected GPS  : {max_gps:.4f} m')
        print('-' * 74)
        return 0 if (ok_map and ok_round) else 1
    finally:
        try:
            node.set_state(0.0, 0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
