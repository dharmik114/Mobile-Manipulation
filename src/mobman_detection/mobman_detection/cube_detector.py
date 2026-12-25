#!/usr/bin/env python3
"""RGB-D cube detector.

Keeps the behavior-tree interfaces (/cube_position/<colour>) and adds pixel
regions on /cube_detection/roi/<colour> for the optional image visualizer.
"""
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, RegionOfInterest
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

RULES = {
    'red': lambda r, g, b: (r > 80) & (r > 2 * g) & (r > 2 * b),
    'green': lambda r, g, b: (g > 80) & (g > 2 * r) & (g > 2 * b),
    'blue': lambda r, g, b: (b > 80) & (b > 2 * r) & (b > 2 * g),
}


def quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class CubeDetector(Node):
    def __init__(self):
        super().__init__('cube_detector')
        get = lambda n, d: self.declare_parameter(n, d).value
        self.target = get('target_frame', 'base_footprint')
        self.min_px = get('min_pixels', 12)
        self.half = get('cube_half_size', 0.0125)
        self.gz = get('gz_convention', True)
        self.depth, self.depth_frame, self.K = None, '', None
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.pubs = {c: self.create_publisher(PointStamped, f'/cube_position/{c}', 10) for c in RULES}
        self.roi_pubs = {c: self.create_publisher(RegionOfInterest, f'/cube_detection/roi/{c}', 10) for c in RULES}
        self.marker_pub = self.create_publisher(MarkerArray, '/cube_detections', 10)
        self.create_subscription(Image, get('depth_topic', '/intel_camera/depth_image'), self.depth_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, get('info_topic', '/intel_camera/camera_info'), self.info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, get('rgb_topic', '/intel_camera/image_raw'), self.rgb_cb, qos_profile_sensor_data)
        self.get_logger().info('cube_detector ready')

    def info_cb(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def depth_cb(self, msg):
        try:
            if msg.encoding in ('32FC1', '32fc1'):
                dtype, scale = np.float32, 1.0
            elif msg.encoding in ('16UC1', 'mono16'):
                dtype, scale = np.uint16, 0.001
            else:
                return
            size = np.dtype(dtype).itemsize
            raw = np.frombuffer(msg.data, dtype=dtype)
            self.depth = raw.reshape(msg.height, msg.step // size)[:, :msg.width].astype(np.float32) * scale
            self.depth_frame = msg.header.frame_id
        except (ValueError, TypeError) as exc:
            self.get_logger().warn(f'invalid depth image: {exc}', throttle_duration_sec=5.0)

    def rgb_cb(self, msg):
        if self.depth is None or self.K is None or msg.encoding not in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
            return
        channels = 4 if 'a8' in msg.encoding else 3
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            img = img[:, :msg.width * channels].reshape(msg.height, msg.width, channels)[..., :3]
        except (ValueError, TypeError):
            return
        if msg.encoding.startswith('bgr'):
            img = img[..., ::-1]
        rgb = img.astype(np.int16)
        if self.depth.shape != rgb.shape[:2]:
            return
        fx, fy, cx, cy = self.K
        try:
            tf = self.tf_buf.lookup_transform(self.target, self.depth_frame or msg.header.frame_id, Time())
        except Exception as exc:
            self.get_logger().warn(f'tf not ready: {exc}', throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        R, T = quat_to_R(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])
        markers = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL; markers.markers.append(clear)
        for color, rule in RULES.items():
            ys, xs = np.nonzero(rule(rgb[..., 0], rgb[..., 1], rgb[..., 2]))
            if len(xs) < self.min_px:
                continue
            x0, x1 = int(xs.min()), int(xs.max())
            y0, y1 = int(ys.min()), int(ys.max())
            roi = RegionOfInterest(x_offset=x0, y_offset=y0, width=x1 - x0 + 1, height=y1 - y0 + 1)
            self.roi_pubs[color].publish(roi)
            d = self.depth[ys, xs]
            d = d[np.isfinite(d) & (d > 0.05)]
            if d.size == 0:
                continue
            u, v = float(np.median(xs)), float(np.median(ys))
            D = float(np.median(d)) + self.half
            if self.gz:
                pc = np.array([D, -(u - cx) * D / fx, -(v - cy) * D / fy])
            else:
                pc = np.array([(u - cx) * D / fx, (v - cy) * D / fy, D])
            p = R @ pc + T
            point = PointStamped()
            point.header.frame_id, point.header.stamp = self.target, self.get_clock().now().to_msg()
            point.point.x, point.point.y, point.point.z = (float(v) for v in p)
            self.pubs[color].publish(point)
            markers.markers.extend(self.detection_markers(color, p, msg.header.stamp))
        self.marker_pub.publish(markers)

    def detection_markers(self, color, p, stamp):
        rgb = {'red': (1.0, .05, .05), 'green': (.05, 1.0, .05), 'blue': (.05, .25, 1.0)}[color]
        x, y, z = (float(v) for v in p); size = float(self.half * 2.0); idx = list(RULES).index(color)
        box = Marker(); box.header.frame_id = self.target; box.header.stamp = stamp; box.ns = 'cube_detection_box'
        box.id = idx; box.type = Marker.CUBE; box.action = Marker.ADD
        box.pose.position.x, box.pose.position.y, box.pose.position.z = x, y, z; box.pose.orientation.w = 1.0
        box.scale.x = box.scale.y = box.scale.z = size; box.color.r, box.color.g, box.color.b = rgb; box.color.a = .35
        label = Marker(); label.header = box.header; label.ns = 'cube_detection_label'; label.id = idx
        label.type = Marker.TEXT_VIEW_FACING; label.action = Marker.ADD; label.pose.position.x = x; label.pose.position.y = y
        label.pose.position.z = z + size; label.pose.orientation.w = 1.0; label.scale.z = .035
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = f'{color} ({x:.3f}, {y:.3f}, {z:.3f}) [{self.target}]'
        return [box, label]


def main(args=None):
    rclpy.init(args=args); rclpy.spin(CubeDetector()); rclpy.shutdown()


if __name__ == '__main__':
    main()
