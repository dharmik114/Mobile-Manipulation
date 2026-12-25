#!/usr/bin/env python3
"""Draw detector ROIs and labels on the camera image for RViz Image display."""
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, RegionOfInterest


class DetectionVisualizer(Node):
    def __init__(self):
        super().__init__('detection_visualizer')
        get = lambda n, d: self.declare_parameter(n, d).value
        self.image_topic = get('image_topic', '/intel_camera/image_raw')
        self.output_topic = get('output_topic', '/cube_detections/image')
        self.rois, self.points = {}, {}
        for color in ('red', 'green', 'blue'):
            self.create_subscription(RegionOfInterest, f'/cube_detection/roi/{color}',
                                     lambda msg, c=color: self.rois.__setitem__(c, msg), 10)
            self.create_subscription(PointStamped, f'/cube_position/{color}',
                                     lambda msg, c=color: self.points.__setitem__(c, msg), 10)
        self.pub = self.create_publisher(Image, self.output_topic, 10)
        self.create_subscription(Image, self.image_topic, self.image_cb, qos_profile_sensor_data)
        self.get_logger().info(f'visualizing {self.image_topic} -> {self.output_topic}')

    def image_cb(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        channels = 3
        image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = image[:, :msg.width * channels].reshape(msg.height, msg.width, channels).copy()
        if msg.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        colors = {'red': (0, 0, 255), 'green': (0, 220, 0), 'blue': (255, 0, 0)}
        for color, roi in list(self.rois.items()):
            x, y = int(roi.x_offset), int(roi.y_offset)
            x2, y2 = min(x + int(roi.width), msg.width - 1), min(y + int(roi.height), msg.height - 1)
            cv2.rectangle(image, (x, y), (x2, y2), colors[color], 2)
            point = self.points.get(color)
            coords = '' if point is None else f' ({point.point.x:.3f}, {point.point.y:.3f}, {point.point.z:.3f})'
            cv2.putText(image, color + coords, (x, max(20, y - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                        .45, colors[color], 1, cv2.LINE_AA)
        out = Image(); out.header = msg.header; out.height, out.width = msg.height, msg.width
        out.encoding, out.is_bigendian, out.step = 'bgr8', msg.is_bigendian, msg.width * 3
        out.data = image.tobytes(); self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args); rclpy.spin(DetectionVisualizer()); rclpy.shutdown()


if __name__ == '__main__':
    main()
