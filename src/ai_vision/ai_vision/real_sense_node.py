#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import mediapipe as mp
from mediapipe.tasks import python as mp_tasks
from mediapipe.tasks.python import vision
import numpy as np

"""
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x30 \
  depth_module.depth_profile:=640x480x30
"""
class ClosestHandTrackerNode(Node):
    def __init__(self):
        super().__init__('closest_hand_tracker_node')
        self.bridge = CvBridge()

        # Parámetros de filtrado espacial (en metros)
        self.min_distance_m = 0.15
        self.max_distance_m = 1.50

        # Cargar modelo HandLandmarker (MediaPipe Tasks API >= 0.10.30 / 1.3.0)
        model_path = os.path.expanduser('~/models/hand_landmarker.task')
        base_options = mp_tasks.BaseOptions(model_asset_path=model_path)
        options = vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=vision.RunningMode.IMAGE,
            num_hands=4,
            min_hand_detection_confidence=0.6,
            min_tracking_confidence=0.5,
        )
        self.detector = vision.HandLandmarker.create_from_options(options)

        self.latest_depth = None
        self.latest_depth_scale_m = None
        self.intrinsics = None  # (fx, fy, cx, cy)

        self.hand_pub = self.create_publisher(PointStamped, '/closest_hand_point', 10)

        self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.color_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            '/camera/camera/aligned_depth_to_color/image_raw',
            self.depth_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            '/camera/camera/color/camera_info',
            self.info_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info('Nodo de seguimiento de mano más cercana iniciado (MediaPipe Tasks).')

    def info_callback(self, msg: CameraInfo):
        if self.intrinsics is None:
            self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            self.get_logger().info('Parámetros intrínsecos de la cámara cargados.')

    def depth_callback(self, msg: Image):
        depth_scales_m = {'16UC1': 0.001, '32FC1': 1.0}
        scale_m = depth_scales_m.get(msg.encoding)
        if scale_m is None:
            self.latest_depth = None
            self.latest_depth_scale_m = None
            self.get_logger().warning(
                f"Unsupported depth encoding '{msg.encoding}'; "
                'expected 16UC1 (millimeters) or 32FC1 (meters).'
            )
            return

        self.latest_depth = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='passthrough',
        )
        self.latest_depth_scale_m = scale_m

    def get_robust_depth_m(self, u: int, v: int, patch_radius: int = 2):
        if self.latest_depth is None or self.latest_depth_scale_m is None:
            return None

        h, w = self.latest_depth.shape
        u_min = max(0, u - patch_radius)
        u_max = min(w, u + patch_radius + 1)
        v_min = max(0, v - patch_radius)
        v_max = min(h, v + patch_radius + 1)

        patch = self.latest_depth[v_min:v_max, u_min:u_max]
        valid_depths = patch[(patch > 0) & np.isfinite(patch)]

        if valid_depths.size == 0:
            return None

        return float(np.median(valid_depths)) * self.latest_depth_scale_m

    def color_callback(self, msg: Image):
        if self.latest_depth is None or self.intrinsics is None:
            return

        bgr_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
        h, w, _ = rgb_image.shape

        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_image)
        detection_result = self.detector.detect(mp_image)

        if not detection_result.hand_landmarks:
            return

        closest_hand_3d = None
        min_z = float('inf')
        fx, fy, cx, cy = self.intrinsics

        for hand_landmarks in detection_result.hand_landmarks:
            # Landmark 9 = nudillo central (centro estable de la palma)
            palm = hand_landmarks[9]
            u = int(np.clip(palm.x * w, 0, w - 1))
            v = int(np.clip(palm.y * h, 0, h - 1))

            z = self.get_robust_depth_m(u, v)
            if z is None:
                continue

            if self.min_distance_m <= z <= self.max_distance_m and z < min_z:
                min_z = z
                x = (u - cx) * z / fx
                y = (v - cy) * z / fy
                closest_hand_3d = (x, y, z)

        if closest_hand_3d is not None:
            point_msg = PointStamped()
            point_msg.header = msg.header
            point_msg.point.x = closest_hand_3d[0]
            point_msg.point.y = closest_hand_3d[1]
            point_msg.point.z = closest_hand_3d[2]
            self.hand_pub.publish(point_msg)

    def destroy_node(self):
        self.detector.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ClosestHandTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
# Coded with Gemini

#out /closest_hand_point (PointStamped) Coordenada 3D (X, Y, Z) en metros
