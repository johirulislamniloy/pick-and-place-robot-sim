import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener, TransformException

# HSV সীমা (OpenCV-তে H: 0-180, S: 0-255, V: 0-255)
COLOR_RANGES = {
    'red': [((0, 120, 70), (10, 255, 255)),
            ((170, 120, 70), (180, 255, 255))],
    'blue': [((100, 150, 50), (130, 255, 255))],
}
DRAW_COLORS = {'red': (0, 0, 255), 'blue': (255, 0, 0)}  # BGR


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ])


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')

        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('object_height', 0.1)
        self.declare_parameter('floor_z', 0.0)
        self.declare_parameter('min_area', 60.0)
        self.declare_parameter('max_range', 4.0)

        self.target_frame = self.get_parameter('target_frame').value
        self.object_height = self.get_parameter('object_height').value
        self.plane_z = self.object_height / 2.0
        self.floor_z = self.get_parameter('floor_z').value
        self.min_area = self.get_parameter('min_area').value
        self.max_range = self.get_parameter('max_range').value

        self.bridge = CvBridge()
        self.K = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.info_cb,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/image_raw', self.image_cb,
            qos_profile_sensor_data)

        self.pubs = {
            c: self.create_publisher(PoseStamped, f'/detected_objects/{c}', 10)
            for c in COLOR_RANGES
        }
        self.debug_pub = self.create_publisher(Image, '/detector/debug_image', 10)

        self.get_logger().info('color_detector started')

    def info_cb(self, msg):
        self.K = msg.k

    def image_cb(self, msg):
        if self.K is None:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        kernel = np.ones((5, 5), np.uint8)

        for color, ranges in COLOR_RANGES.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            contours = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
            if not contours:
                continue

            best = max(contours, key=cv2.contourArea)
            if cv2.contourArea(best) < self.min_area:
                continue

            m = cv2.moments(best)
            u = m['m10'] / m['m00']
            v = m['m01'] / m['m00']

            x, y, w, h = cv2.boundingRect(best)
            cv2.rectangle(frame, (x, y), (x + w, y + h), DRAW_COLORS[color], 2)

            # Locate the box by its front-bottom edge on the floor (stable
            # at close range), falling back to the centroid-on-plane method.
            point = self.pixel_to_target(
                u, v, x + w / 2.0, y + h, msg.header)
            if point is None:
                continue

            pose = PoseStamped()
            pose.header.frame_id = self.target_frame
            pose.header.stamp = msg.header.stamp
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = float(point[2])
            pose.pose.orientation.w = 1.0
            self.pubs[color].publish(pose)

            label = f'{color} ({point[0]:.2f}, {point[1]:.2f})'
            cv2.putText(frame, label, (x, max(y - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, DRAW_COLORS[color], 1)

        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(frame, 'bgr8'))

    def pixel_to_target(self, u, v, ub, vb, header):
        tf = None
        for stamp in (Time.from_msg(header.stamp), Time()):
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame, header.frame_id, stamp)
                break
            except TransformException:
                continue
        if tf is None:
            self.get_logger().warn(
                f'No TF {self.target_frame} <- {header.frame_id}',
                throttle_duration_sec=2.0)
            return None

        fx, fy, cx, cy = self.K[0], self.K[4], self.K[2], self.K[5]

        t = tf.transform.translation
        origin = np.array([t.x, t.y, t.z])
        rot = quat_to_rot(tf.transform.rotation)

        # Method B: project the blob's bottom-centre onto the floor, then step
        # half the box depth away from the camera to reach the box centre.
        # This is view-stable and accurate at close range (grasp distance).
        ray_b = rot @ np.array([(ub - cx) / fx, (vb - cy) / fy, 1.0])
        if ray_b[2] < -1e-6:
            s = (self.floor_z - origin[2]) / ray_b[2]
            if s > 0:
                edge = origin + s * ray_b
                hor = np.array([edge[0] - origin[0], edge[1] - origin[1], 0.0])
                nrm = np.hypot(hor[0], hor[1])
                if nrm > 1e-6:
                    centre = edge + (self.object_height / 2.0) * hor / nrm
                    centre[2] = self.plane_z
                    if np.hypot(centre[0] - origin[0],
                                centre[1] - origin[1]) <= self.max_range:
                        return centre

        # Method A (fallback): centroid ray onto the z=plane_z plane.
        ray_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        direction = rot @ ray_cam
        if direction[2] >= -1e-6:
            return None
        s = (self.plane_z - origin[2]) / direction[2]
        if s <= 0:
            return None
        point = origin + s * direction
        if np.hypot(point[0] - origin[0], point[1] - origin[1]) > self.max_range:
            return None
        return point


def main():
    rclpy.init()
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
