#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

from cv_bridge import CvBridge

from geometry_msgs.msg import PointStamped

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image

from ultralytics import YOLO


class YoloNode(Node):
    """Subscribe to camera images and publish the open-hand bounding-box center."""

    def __init__(self):
        """Initialize the model and ROS interfaces."""
        super().__init__('yolo_node')

        default_model_path = os.path.join(
            get_package_share_directory('ai_vision'),
            'models',
            'open_hand_yolov8n.pt',
        )
        self.declare_parameter('model_path', default_model_path)
        model_path = self.get_parameter('model_path').value
        if not os.path.isfile(model_path):
            raise FileNotFoundError(
                f"YOLO weights not found at '{model_path}'. Place "
                'open_hand_yolov8n.pt in the ai_vision package models '
                'directory.'
            )

        self.model = YOLO(model_path)
        model_names = self.model.names
        self.open_hand_class_id = next(
            (
                class_id
                for class_id, class_name in (
                    model_names.items()
                    if isinstance(model_names, dict)
                    else enumerate(model_names)
                )
                if class_name == 'open_hand'
            ),
            None,
        )
        if self.open_hand_class_id is None:
            raise ValueError(
                "The YOLO model does not contain the required "
                "'open_hand' class."
            )

        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(
            PointStamped,
            '/yolo/open_hand_center',
            10,
        )
        # Publish (-1, -1) when there is no detection so it is outside image bounds.
        self.subscription = self.create_subscription(
            Image,
            'camera/image',
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"YOLO node started with model '{model_path}'."
        )

    def image_callback(self, msg: Image):
        """Infer on an image and publish the highest-confidence target center."""
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model.predict(source=image, verbose=False)

        center_x = -1.0
        center_y = -1.0
        highest_confidence = -1.0

        for result in results:
            if result.boxes is None:
                continue
            for box in result.boxes:
                if int(box.cls[0].item()) != self.open_hand_class_id:
                    continue

                confidence = float(box.conf[0].item())
                if confidence > highest_confidence:
                    x1, y1, x2, y2 = box.xyxy[0].tolist()
                    center_x = (x1 + x2) / 2.0
                    center_y = (y1 + y2) / 2.0
                    highest_confidence = confidence

        point_msg = PointStamped()
        point_msg.header = msg.header
        point_msg.point.x = center_x
        point_msg.point.y = center_y
        point_msg.point.z = 0.0
        self.publisher_.publish(point_msg)


def main(args=None):
    """Run the YOLO ROS 2 node."""
    rclpy.init(args=args)
    node = None
    try:
        node = YoloNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
