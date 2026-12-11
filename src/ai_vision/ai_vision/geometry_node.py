#!/usr/bin/env python3
"""Fuse the overhead webcam pixel with RealSense depth in the base frame."""

import cv2

from geometry_msgs.msg import PointStamped

import message_filters

import numpy as np

import rclpy
from rclpy.node import Node


# Replace None with lists of matching rows: image points (N, 2), world points
# (N, 3) in base-frame meters. Each camera needs 6+ non-coplanar world points.
# Example row: image [u, v] corresponds to world [x, y, z].
WEBCAM_IMAGE_POINTS_PX = None
WEBCAM_WORLD_POINTS_BASE_M = None
REALSENSE_IMAGE_POINTS_PX = None
REALSENSE_WORLD_POINTS_BASE_M = None


def _normalize_points(points):
    dimensions = points.shape[1]
    center = np.mean(points, axis=0)
    mean_distance = np.mean(np.linalg.norm(points - center, axis=1))
    if mean_distance < 1e-12:
        raise ValueError('Calibration points must not all be identical.')

    scale = np.sqrt(dimensions) / mean_distance
    transform = np.eye(dimensions + 1)
    transform[:dimensions, :dimensions] *= scale
    transform[:dimensions, dimensions] = -scale * center
    homogeneous = np.column_stack(
        (points, np.ones(points.shape[0])),
    )
    normalized = (transform @ homogeneous.T).T[:, :dimensions]
    return normalized, transform


def _project_points(projection, world_points):
    homogeneous_world = np.column_stack(
        (world_points, np.ones(world_points.shape[0])),
    )
    projected = (projection @ homogeneous_world.T).T
    if np.any(np.abs(projected[:, 2]) < 1e-12):
        raise ValueError('Projection produced a point at infinity.')
    return projected[:, :2] / projected[:, 2, np.newaxis]


def _estimate_projection_matrix(image_points_px, world_points_base_m):
    image_points = np.asarray(image_points_px, dtype=float)
    world_points = np.asarray(world_points_base_m, dtype=float)
    if image_points.ndim != 2 or image_points.shape[1] != 2:
        raise ValueError('Image calibration points must have shape (N, 2).')
    if world_points.ndim != 2 or world_points.shape[1] != 3:
        raise ValueError('World calibration points must have shape (N, 3).')
    if image_points.shape[0] != world_points.shape[0]:
        raise ValueError('Each image point must match one world point.')
    if image_points.shape[0] < 6:
        raise ValueError('At least 6 calibration point pairs are required.')
    if not np.all(np.isfinite(image_points)) or not np.all(
        np.isfinite(world_points)
    ):
        raise ValueError('Calibration points must contain only finite values.')
    if np.linalg.matrix_rank(world_points - np.mean(world_points, axis=0)) < 3:
        raise ValueError(
            'World calibration points must be non-coplanar to estimate a '
            'full 3D projection matrix.'
        )

    normalized_image, image_transform = _normalize_points(image_points)
    normalized_world, world_transform = _normalize_points(world_points)
    design_matrix = np.zeros((2 * image_points.shape[0], 12))

    for index, (image_point, world_point) in enumerate(
        zip(normalized_image, normalized_world)
    ):
        world_h = np.append(world_point, 1.0)
        u, v = image_point
        design_matrix[2 * index, :4] = -world_h
        design_matrix[2 * index, 8:] = u * world_h
        design_matrix[2 * index + 1, 4:8] = -world_h
        design_matrix[2 * index + 1, 8:] = v * world_h

    _, _, right_vectors = np.linalg.svd(design_matrix, full_matrices=True)
    normalized_projection = right_vectors[-1].reshape(3, 4)
    projection = (
        np.linalg.inv(image_transform)
        @ normalized_projection
        @ world_transform
    )
    scale = np.linalg.norm(projection[2, :3])
    if scale < 1e-12:
        raise ValueError('Calibration points do not define a valid camera.')
    projection /= scale

    homogeneous_world = np.column_stack(
        (world_points, np.ones(world_points.shape[0])),
    )
    if np.mean((projection @ homogeneous_world.T).T[:, 2]) < 0.0:
        projection *= -1.0

    reprojection = _project_points(projection, world_points)
    rms_error = float(np.sqrt(np.mean(np.sum(
        (reprojection - image_points) ** 2,
        axis=1,
    ))))
    return projection, rms_error


def _base_from_camera_projection(projection):
    """Extract camera-to-base pose from a base-to-image projection matrix."""
    _, base_to_camera_rotation, camera_center_h, *_ = (
        cv2.decomposeProjectionMatrix(projection)
    )
    camera_center_h = camera_center_h.reshape(-1)
    if abs(camera_center_h[3]) < 1e-12:
        raise ValueError('Projection matrix has a camera center at infinity.')
    # secure the rotation matrix has a positive determinant
    signs = np.sign(np.diag(camera_matrix))
    signs[signs == 0] = 1.0
    base_to_camera_rotation = np.diag(signs) @ base_to_camera_rotation
    base_from_camera_rotation = base_to_camera_rotation.T
    camera_origin_base = camera_center_h[:3] / camera_center_h[3]
    return base_from_camera_rotation, camera_origin_base


def _xy_at_height(projection, pixel_x, pixel_y, height_m):
    """Recover base-frame X,Y from a pixel and known base-frame height."""
    p0, p1, p2 = projection
    system = np.array(
        [
            [
                pixel_x * p2[0] - p0[0],
                pixel_x * p2[1] - p0[1],
            ],
            [
                pixel_y * p2[0] - p1[0],
                pixel_y * p2[1] - p1[1],
            ],
        ],
        dtype=float,
    )
    values = np.array(
        [
            p0[2] * height_m + p0[3]
            - pixel_x * (p2[2] * height_m + p2[3]),
            p1[2] * height_m + p1[3]
            - pixel_y * (p2[2] * height_m + p2[3]),
        ],
        dtype=float,
    )
    return np.linalg.solve(system, values)


class GeometryNode(Node):
    """Fuse webcam XY with RealSense height in the base frame."""

    def __init__(self):
        """Estimate camera matrices and initialize ROS interfaces."""
        super().__init__('geometry_node')
        self._load_calibration()

        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('sync_slop', 0.05)
        self.base_frame_id = self.get_parameter('base_frame_id').value

        self.position_publisher = self.create_publisher(
            PointStamped,
            '/object/position',
            10,
        )
        self.webcam_subscriber = message_filters.Subscriber(
            self,
            PointStamped,
            '/yolo/open_hand_center',
            qos_profile=10,
        )
        self.realsense_subscriber = message_filters.Subscriber(
            self,
            PointStamped,
            '/closest_hand_point',
            qos_profile=10,
        )
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.webcam_subscriber, self.realsense_subscriber],
            queue_size=10,
            slop=float(self.get_parameter('sync_slop').value),
        )
        self.synchronizer.registerCallback(self.synchronized_callback)

        self.get_logger().info(
            'Geometry node started; publishing positions in '
            f"'{self.base_frame_id}'."
        )
        self.get_logger().warning(
            'Fusion assumes the webcam box center and RealSense hand point '
            'refer to the same physical point.'
        )

    def _load_calibration(self):
        calibrations = (
            (
                'webcam',
                WEBCAM_IMAGE_POINTS_PX,
                WEBCAM_WORLD_POINTS_BASE_M,
            ),
            (
                'RealSense',
                REALSENSE_IMAGE_POINTS_PX,
                REALSENSE_WORLD_POINTS_BASE_M,
            ),
        )
        for camera_name, image_points, world_points in calibrations:
            if image_points is None or world_points is None:
                raise ValueError(
                    f'Set both pixel and world calibration points for '
                    f'{camera_name}.'
                )

        (
            self.webcam_projection,
            webcam_error,
        ) = _estimate_projection_matrix(
            WEBCAM_IMAGE_POINTS_PX,
            WEBCAM_WORLD_POINTS_BASE_M,
        )
        (
            self.realsense_projection,
            realsense_error,
        ) = _estimate_projection_matrix(
            REALSENSE_IMAGE_POINTS_PX,
            REALSENSE_WORLD_POINTS_BASE_M,
        )
        (
            self.base_from_realsense_rotation,
            self.base_from_realsense_translation,
        ) = _base_from_camera_projection(self.realsense_projection)

        self.get_logger().info(
            'Webcam projection matrix (base to pixels):\n'
            f'{np.array2string(self.webcam_projection, precision=6)}\n'
            f'Reprojection RMS: {webcam_error:.3f} px'
        )
        self.get_logger().info(
            'RealSense projection matrix (base to pixels):\n'
            f'{np.array2string(self.realsense_projection, precision=6)}\n'
            f'Reprojection RMS: {realsense_error:.3f} px'
        )

    def synchronized_callback(self, webcam_msg, realsense_msg):
        """Publish XYZ at the intersection of the ray and depth plane."""
        pixel_x = float(webcam_msg.point.x)
        pixel_y = float(webcam_msg.point.y)
        if pixel_x < 0.0 or pixel_y < 0.0:
            return

        realsense_point = np.array(
            [
                realsense_msg.point.x,
                realsense_msg.point.y,
                realsense_msg.point.z,
            ],
            dtype=float,
        )
        if not np.all(np.isfinite(realsense_point)):
            return

        point_in_base = (
            self.base_from_realsense_rotation @ realsense_point
            + self.base_from_realsense_translation
        )
        position_xy = _xy_at_height(
            self.webcam_projection,
            pixel_x,
            pixel_y,
            point_in_base[2],
        )
        if not np.all(np.isfinite(position_xy)) or not np.isfinite(
            point_in_base[2]
        ):
            return

        output = PointStamped()
        output.header.stamp = webcam_msg.header.stamp
        output.header.frame_id = self.base_frame_id
        output.point.x = float(position_xy[0])
        output.point.y = float(position_xy[1])
        output.point.z = float(point_in_base[2])
        self.position_publisher.publish(output)


def main(args=None):
    """Run the geometry fusion node."""
    rclpy.init(args=args)
    node = None
    try:
        node = GeometryNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
