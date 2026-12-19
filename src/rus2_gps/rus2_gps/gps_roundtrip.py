#!/usr/bin/env python3
"""Verify GPS <-> map conversion through the running navsat_transform_node.

Examples
--------
Convert a GPS point to a map point::

    ros2 run rus2_gps gps_roundtrip --lat 23.8103000 --lon 90.4125000

Convert and compare against a known world position::

    ros2 run rus2_gps gps_roundtrip --lat <lat> --lon <lon> \
        --expect-x 2.0 --expect-y 0.0

The expected values come from the georeferenced Gazebo world; see
``gps_test_world.world`` and ``config/gps_origin.yaml``.
"""
import argparse
import math
import sys

import rclpy
from rclpy.node import Node

from robot_localization.srv import FromLL


class GpsRoundtrip(Node):
    def __init__(self):
        super().__init__('gps_roundtrip_cli')
        self.from_ll = self.create_client(FromLL, 'fromLL')

    def convert(self, lat, lon, alt):
        if not self.from_ll.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(
                'fromLL service not available. Is navsat_transform_node running '
                'with a datum?')
        req = FromLL.Request()
        req.ll_point.latitude = float(lat)
        req.ll_point.longitude = float(lon)
        req.ll_point.altitude = float(alt)
        future = self.from_ll.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        response = future.result()
        if response is None:
            raise RuntimeError('fromLL call timed out')
        return response.map_point


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lat', type=float, required=True)
    parser.add_argument('--lon', type=float, required=True)
    parser.add_argument('--alt', type=float, default=0.0)
    parser.add_argument('--expect-x', type=float, default=None)
    parser.add_argument('--expect-y', type=float, default=None)
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = GpsRoundtrip()
    try:
        p = node.convert(args.lat, args.lon, args.alt)
        print(f'fromLL(lat={args.lat:.9f}, lon={args.lon:.9f}, alt={args.alt:.3f})')
        print(f'  -> map x={p.x:.6f} y={p.y:.6f} z={p.z:.6f}')
        if args.expect_x is not None and args.expect_y is not None:
            err = math.hypot(p.x - args.expect_x, p.y - args.expect_y)
            print(f'  expected x={args.expect_x:.6f} y={args.expect_y:.6f}')
            print(f'  error = {err:.6f} m')
            if err > 0.05:
                print('  RESULT: FAIL (> 0.05 m)')
                return 1
            print('  RESULT: PASS (<= 0.05 m)')
        return 0
    except Exception as exc:  # noqa: BLE001 - CLI reports any failure
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
