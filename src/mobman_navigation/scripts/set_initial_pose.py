#!/usr/bin/env python3
"""Publish the configured AMCL initial pose until AMCL acknowledges it."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('initial_pose_publisher')
        self.x = float(self.declare_parameter('x', -1.8).value)
        self.y = float(self.declare_parameter('y', 0.0).value)
        self.yaw = float(self.declare_parameter('yaw', 0.0).value)
        self.remaining = int(self.declare_parameter('retries', 30).value)
        self.acknowledged = False
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_pose_cb, 10)
        self.timer = self.create_timer(0.5, self.publish_pose)

    def amcl_pose_cb(self, msg):
        dx = msg.pose.pose.position.x - self.x
        dy = msg.pose.pose.position.y - self.y
        if math.hypot(dx, dy) < 0.25:
            self.acknowledged = True

    def publish_pose(self):
        if self.acknowledged or self.remaining <= 0:
            self.timer.cancel()
            self.get_logger().info('Initial pose publication complete')
            self.destroy_node()
            rclpy.shutdown()
            return

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.publisher.publish(msg)
        self.remaining -= 1


def main():
    rclpy.init()
    node = InitialPosePublisher()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
