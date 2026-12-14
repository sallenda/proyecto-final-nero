#!/usr/bin/env python3
import numpy as np

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray


class FollowerNode(Node):
    def __init__(self):
        super().__init__('follower_node')

        self.previous_point = None
        self.pending_target = None
        self.target_orientation = np.deg2rad([-90.0, 80.0, 179.0])
        self.gripper_position = 0.0

        self.create_subscription(
            PointStamped,
            '/closest_hand_point',
            self.hand_position_callback,
            10,
        )

        target_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.arm_position_publisher = self.create_publisher(
            Float64MultiArray,
            '/obj_point',
            target_qos,
        )
        self.publish_timer = self.create_timer(0.3, self.publish_target)

    def hand_position_callback(self, msg: PointStamped):
        point = np.array(
            [msg.point.x, msg.point.y, msg.point.z],
            dtype=float,
        )
        if not np.all(np.isfinite(point)):
            self.get_logger().warning('Ignoring non-finite hand position.')
            return

        if self.previous_point is None:
            self.pending_target = self.create_target(point)
        else:
            displacement = float(np.linalg.norm(point - self.previous_point))
            previous_magnitude = float(np.linalg.norm(self.previous_point))
            threshold = 0.05 * previous_magnitude
            if displacement > 0.0 and displacement >= threshold:
                self.pending_target = self.create_target(point)

        self.previous_point = point

    def create_target(self, point: np.ndarray) -> np.ndarray:
        return np.concatenate((
            point,
            self.target_orientation,
            [self.gripper_position],
        ))

    def publish_target(self):
        if self.pending_target is None:
            return

        target_msg = Float64MultiArray()
        target_msg.data = self.pending_target.tolist()
        self.arm_position_publisher.publish(target_msg)
        self.pending_target = None


def main(args=None):
    rclpy.init(args=args)
    follower_node = FollowerNode()
    try:
        rclpy.spin(follower_node)
    except KeyboardInterrupt:
        pass
    finally:
        follower_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
