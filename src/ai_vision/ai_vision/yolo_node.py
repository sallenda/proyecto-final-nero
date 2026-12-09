#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

import cv2

from cv_bridge import CvBridge

from geometry_msgs.msg import PointStamped

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image

from ultralytics import YOLO


def _validate_model_path(model_path):
    if os.path.isfile(model_path):
        if not model_path.lower().endswith('.pt'):
            raise ValueError(
                'Model files must use .pt; NCNN models must be supplied '
                'as their exported directory.'
            )
        return 'PyTorch'

    if os.path.isdir(model_path):
        required_files = (
            'model.ncnn.param',
            'model.ncnn.bin',
            'metadata.yaml',
        )
        missing_files = [
            filename
            for filename in required_files
            if not os.path.isfile(os.path.join(model_path, filename))
        ]
        if missing_files:
            raise FileNotFoundError(
                f"NCNN model directory '{model_path}' is missing: "
                f'{", ".join(missing_files)}.'
            )
        return 'NCNN'

    raise FileNotFoundError(
        f"YOLO model path '{model_path}' does not exist."
    )


class YoloNode(Node):
    """Subscribe to camera images and publish the open-hand bounding-box center."""

    def __init__(self):
        """Initialize the model and ROS interfaces."""
        super().__init__('yolo_node')

        default_model_path = os.path.join(
            get_package_share_directory('ai_vision'),
            'models',
            'open_hand_yolov8n_ncnn_model',
            'best_ncnn_model',
        )
        self.declare_parameter('model_path', default_model_path)
        model_path = self.get_parameter('model_path').value
        model_format = _validate_model_path(model_path)
        self.declare_parameter('display_image', False)
        self.display_image = self.get_parameter('display_image').value
        if self.display_image and not os.environ.get('DISPLAY'):
            self.get_logger().warning(
                'DISPLAY is unset; skipping the YOLO preview window.'
            )
            self.display_image = False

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
            f"YOLO node started with {model_format} model '{model_path}'."
        )

    def image_callback(self, msg: Image):
        """Infer on an image and publish the highest-confidence target center."""
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model.predict(source=image, verbose=False)

        center_x = -1.0
        center_y = -1.0
        highest_confidence = -1.0
        selected_box = None

        for result in results:
            if result.boxes is None:
                continue
            for box in result.boxes:
                if int(box.cls[0].item()) != self.open_hand_class_id:
                    continue

                confidence = float(box.conf[0].item())
                if confidence > highest_confidence:
                    selected_box = tuple(
                        int(coordinate)
                        for coordinate in box.xyxy[0].tolist()
                    )
                    x1, y1, x2, y2 = selected_box
                    center_x = (x1 + x2) / 2.0
                    center_y = (y1 + y2) / 2.0
                    highest_confidence = confidence

        if self.display_image:
            display_frame = image.copy()
            if selected_box is not None:
                x1, y1, x2, y2 = selected_box
                cv2.rectangle(
                    display_frame,
                    (x1, y1),
                    (x2, y2),
                    (0, 255, 0),
                    2,
                )
                cv2.putText(
                    display_frame,
                    f'open_hand {highest_confidence:.2f}',
                    (x1, max(y1 - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2,
                )
            cv2.imshow('YOLO - open_hand', display_frame)
            cv2.waitKey(1)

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
            if node.display_image:
                cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

# To launch yolo with display window DISPLAY=:0 ros2 launch ai_vision yolo_webcam_test.launch.py
