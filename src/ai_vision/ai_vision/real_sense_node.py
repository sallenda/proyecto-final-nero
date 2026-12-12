#!/usr/bin/env python3
"""Relay synchronized RGB, aligned depth, and CameraInfo from RealSense."""

import copy

import message_filters

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, Image


class RealSenseRelayNode(Node):
    """Republish synchronized RGB and aligned depth with matching timestamps."""

    def __init__(self):
        super().__init__('realsense_relay_node')

        self.declare_parameter('sync_slop', 0.03)
        self.declare_parameter('sync_queue_size', 10)
        slop = float(self.get_parameter('sync_slop').value)
        queue_size = int(self.get_parameter('sync_queue_size').value)

        self.rgb_pub = self.create_publisher(
            Image,
            'camera/image',
            qos_profile_sensor_data,
        )
        self.depth_pub = self.create_publisher(
            Image,
            'camera/aligned_depth',
            qos_profile_sensor_data,
        )
        self.info_pub = self.create_publisher(
            CameraInfo,
            'camera/camera_info',
            qos_profile_sensor_data,
        )

        self.color_sub = message_filters.Subscriber(
            self,
            Image,
            '/camera/camera/color/image_raw',
            qos_profile=qos_profile_sensor_data,
        )
        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            '/camera/camera/aligned_depth_to_color/image_raw',
            qos_profile=qos_profile_sensor_data,
        )
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=queue_size,
            slop=slop,
        )
        self.synchronizer.registerCallback(self.rgbd_callback)

        self.info_sub = self.create_subscription(
            CameraInfo,
            '/camera/camera/color/camera_info',
            self.info_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'RealSense relay iniciado: publicando camera/image, '
            'camera/aligned_depth y camera/camera_info.'
        )

    def info_callback(self, msg: CameraInfo):
        self.info_pub.publish(msg)

    def rgbd_callback(self, color_msg: Image, depth_msg: Image):
        aligned_depth_msg = copy.copy(depth_msg)
        aligned_depth_msg.header = copy.deepcopy(color_msg.header)

        self.depth_pub.publish(aligned_depth_msg)
        self.rgb_pub.publish(color_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RealSenseRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()