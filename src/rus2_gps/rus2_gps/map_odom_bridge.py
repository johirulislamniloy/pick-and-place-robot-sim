#!/usr/bin/env python3
"""Publish the SLAM map-frame robot pose as nav_msgs/Odometry.

navsat_transform_node needs an Odometry message describing the robot in the
same frame in which GPS positions are reported (the SLAM ``map`` frame).  The
robot already provides:

  * ``odom -> base_footprint`` from the Gazebo diff-drive plugin
  * ``map  -> odom``           from SLAM Toolbox

This bridge composes those through TF and republishes the resulting pose on
``/odometry/filtered``.  It never publishes TF, so it cannot conflict with
SLAM's ``map -> odom`` authority.  It only reads the transform tree.
"""
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (Buffer, ConnectivityException, ExtrapolationException,
                     LookupException, TransformListener)

from nav_msgs.msg import Odometry


class MapOdomBridge(Node):
    def __init__(self):
        super().__init__('map_odom_bridge')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('output_topic', '/odometry/filtered')
        self.declare_parameter('rate', 20.0)

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.output_topic = self.get_parameter('output_topic').value
        self.rate = float(self.get_parameter('rate').value)

        self.pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._warned = False

        self.get_logger().info(
            f'map_odom_bridge: {self.map_frame} -> {self.base_frame} '
            f'published on {self.output_topic} at {self.rate:.0f} Hz')
        self.timer = self.create_timer(1.0 / self.rate, self.tick)

    def tick(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except (LookupException, ConnectivityException,
                ExtrapolationException) as exc:
            if not self._warned:
                self.get_logger().warn(
                    f'waiting for TF {self.map_frame} -> {self.base_frame}: {exc}')
                self._warned = True
            return
        self._warned = False

        msg = Odometry()
        msg.header.stamp = tf.header.stamp
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = tf.transform.translation.x
        msg.pose.pose.position.y = tf.transform.translation.y
        msg.pose.pose.position.z = tf.transform.translation.z
        msg.pose.pose.orientation = tf.transform.rotation

        # Modest diagonal covariance.  navsat_transform only forwards this;
        # nothing in the mission fuses it as a measurement.
        for i in range(6):
            msg.pose.covariance[i * 7] = 1e-3

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
