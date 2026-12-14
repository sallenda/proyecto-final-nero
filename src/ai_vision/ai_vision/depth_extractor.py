#!/usr/bin/env python3
"""Extract 3D hand coordinates around the YOLO 2D center and transform to world frame."""

from collections import deque

from cv_bridge import CvBridge

from geometry_msgs.msg import PointStamped

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, Image


# Puntos reales del robot convertidos de mm a m (forma 8x3).
# Cada fila i de ROBOT_POINTS_3D debe corresponder a la fila i de RGB_POINTS_2D.
ROBOT_POINTS_3D = np.array(
    [
        [-513.922,  252.250, 138.573],
        [-433.740,  294.839, 162.831],
        [-437.598, -234.530, 161.524],
        [-523.668, -207.622, 154.000],
        [-461.668,  235.025, 357.210],
        [-400.334,  251.381, 408.905],
        [-384.567, -226.623, 411.996],
        [-467.602, -194.874, 379.166],
    ],
    dtype=np.float64,
) * 0.001

# Píxeles crudos correspondientes en RealSense RGB (forma 8x2)
RGB_POINTS_2D = np.array(
    [
        [ 977.0, 491.0],
        [ 975.0, 619.0],
        [ 533.0, 608.0],
        [ 536.0, 485.0],
        [1051.0, 542.0],
        [1048.0, 706.0],
        [ 467.0, 684.0],
        [ 471.0, 528.0],
    ],
    dtype=np.float64,
)

CALIBRATION_IMAGE_SIZE = (1280, 720)


def _validate_frame_dimensions(width: int, height: int, source: str) -> None:
    if (int(width), int(height)) != CALIBRATION_IMAGE_SIZE:
        expected_width, expected_height = CALIBRATION_IMAGE_SIZE
        raise ValueError(
            f'{source} resolution is {width}x{height}; calibration requires '
            f'{expected_width}x{expected_height}.'
        )


def _validate_calibration_points(image_points: np.ndarray) -> None:
    width, height = CALIBRATION_IMAGE_SIZE
    if image_points.ndim != 2 or image_points.shape[1] != 2:
        raise ValueError('RGB calibration points must have shape (N, 2).')
    if not np.all(np.isfinite(image_points)):
        raise ValueError('RGB calibration points must be finite.')
    if (
        np.any(image_points[:, 0] < 0.0)
        or np.any(image_points[:, 0] >= width)
        or np.any(image_points[:, 1] < 0.0)
        or np.any(image_points[:, 1] >= height)
    ):
        raise ValueError(
            f'RGB calibration points must lie inside the {width}x{height} image.'
        )


def _stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _weighted_median(values: np.ndarray, weights: np.ndarray) -> float:
    order = np.argsort(values)
    v_sorted = values[order]
    w_sorted = weights[order]
    cum_w = np.cumsum(w_sorted)
    idx = int(np.searchsorted(cum_w, 0.5 * cum_w[-1]))
    return float(v_sorted[min(idx, len(v_sorted) - 1)])


def solve_cam_to_world_from_pnp(robot_pts_m: np.ndarray, img_pts_px: np.ndarray, msg_k, msg_d):
    obj_pts = np.ascontiguousarray(robot_pts_m, dtype=np.float64).reshape(-1, 3)
    img_pts = np.ascontiguousarray(img_pts_px, dtype=np.float64).reshape(-1, 2)
    k_mat = np.asarray(msg_k, dtype=np.float64).reshape(3, 3)
    dist = (
        np.asarray(msg_d, dtype=np.float64).reshape(-1)
        if msg_d is not None and len(msg_d) > 0
        else np.zeros(5, dtype=np.float64)
    )

    ok, rvec, tvec = cv2.solvePnP(
        obj_pts,
        img_pts,
        k_mat,
        dist,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok:
        raise RuntimeError(f'cv2.solvePnP no convergió con los {obj_pts.shape[0]} pares.')

    r_w2c, _ = cv2.Rodrigues(rvec)
    t_w2c = tvec.reshape(3)

    # Inversa rígida SE(3): p_world = R_c2w @ p_cam + t_c2w
    r_c2w = r_w2c.T
    t_c2w = -r_w2c.T @ t_w2c

    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = r_c2w
    transform[:3, 3] = t_c2w

    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, k_mat, dist)
    rmse_px = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img_pts) ** 2, axis=1))))
    return transform, rmse_px


class HandDepthExtractorNode(Node):
    """Fuse /yolo/open_hand_center with aligned depth, CameraInfo, and PnP SE(3)."""

    def __init__(self):
        super().__init__('hand_depth_extractor_node')
        self.bridge = CvBridge()

        self.declare_parameter('patch_radius', 5)
        self.declare_parameter('sigma_spatial', 2.0)
        self.declare_parameter('sigma_color', 25.0)
        self.declare_parameter('min_distance_m', 0.28)
        self.declare_parameter('table_depth_m', 1.10)
        self.declare_parameter('table_margin_m', 0.02)
        self.declare_parameter('min_valid_pixels', 8)
        self.declare_parameter('max_stamp_diff_s', 0.05)

        self.declare_parameter('apply_world_transform', True)
        self.declare_parameter('world_frame_id', 'world')
        self.declare_parameter(
            'robot_points_flat',
            ROBOT_POINTS_3D.reshape(-1).tolist(),
        )
        self.declare_parameter(
            'rgb_points_flat',
            RGB_POINTS_2D.reshape(-1).tolist(),
        )

        self.radius = int(self.get_parameter('patch_radius').value)
        self.sigma_s = float(self.get_parameter('sigma_spatial').value)
        self.sigma_c = float(self.get_parameter('sigma_color').value)
        self.min_z = float(self.get_parameter('min_distance_m').value)
        self.table_z = float(self.get_parameter('table_depth_m').value)
        self.table_margin = float(self.get_parameter('table_margin_m').value)
        self.min_valid = int(self.get_parameter('min_valid_pixels').value)
        self.max_stamp_diff_ns = int(
            float(self.get_parameter('max_stamp_diff_s').value) * 1_000_000_000
        )

        self.apply_world_transform = bool(
            self.get_parameter('apply_world_transform').value
        )
        self.world_frame_id = str(self.get_parameter('world_frame_id').value)

        robot_flat = list(self.get_parameter('robot_points_flat').value)
        rgb_flat = list(self.get_parameter('rgb_points_flat').value)
        if len(robot_flat) % 3 != 0 or len(rgb_flat) % 2 != 0:
            raise ValueError(
                'robot_points_flat debe ser múltiplo de 3 y rgb_points_flat múltiplo de 2.'
            )

        self.robot_pts = np.asarray(robot_flat, dtype=np.float64).reshape(-1, 3)
        self.rgb_pts = np.asarray(rgb_flat, dtype=np.float64).reshape(-1, 2)
        if self.robot_pts.shape[0] != self.rgb_pts.shape[0] or self.robot_pts.shape[0] < 4:
            raise ValueError(
                'robot_points_flat y rgb_points_flat deben definir la misma cantidad de pares (>= 4).'
            )
        _validate_calibration_points(self.rgb_pts)

        self.intrinsics = None  # (fx, fy, cx, cy)
        self.k_mat = None
        self.dist_coeffs = None
        self.transform_cam_to_world = None
        self.depth_buffer = deque(maxlen=45)  # (stamp_ns, depth_m)
        self.color_buffer = deque(maxlen=45)  # (stamp_ns, color_bgr)
        self.dimension_errors_reported: set[str] = set()

        self.hand_pub = self.create_publisher(
            PointStamped,
            '/closest_hand_point',
            10,
        )

        self.create_subscription(
            CameraInfo,
            'camera/camera_info',
            self.info_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            'camera/aligned_depth',
            self.depth_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            'camera/image',
            self.color_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointStamped,
            '/yolo/open_hand_center',
            self.yolo_callback,
            10,
        )

        self.get_logger().info(
            'Nodo extractor de profundidad iniciado: esperando CameraInfo para resolver PnP.'
        )

    def info_callback(self, msg: CameraInfo):
        if not self._check_frame_dimensions(
            'CameraInfo',
            msg.width,
            msg.height,
        ):
            return

        fx = float(msg.k[0])
        fy = float(msg.k[4])
        cx = float(msg.k[2])
        cy = float(msg.k[5])
        if fx <= 0.0 or fy <= 0.0:
            return

        if self.intrinsics is None:
            self.intrinsics = (fx, fy, cx, cy)
            self.k_mat = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = (
                np.asarray(msg.d, dtype=np.float64).reshape(-1)
                if len(msg.d) > 0
                else np.zeros(5, dtype=np.float64)
            )
            self.get_logger().info('Parámetros intrínsecos de la cámara cargados.')

        if self.apply_world_transform and self.transform_cam_to_world is None:
            try:
                self.transform_cam_to_world, rmse_px = solve_cam_to_world_from_pnp(
                    self.robot_pts,
                    self.rgb_pts,
                    msg.k,
                    msg.d,
                )
            except RuntimeError as exc:
                self.get_logger().error(str(exc))
                return

            rot = self.transform_cam_to_world[:3, :3]
            trans = self.transform_cam_to_world[:3, 3]
            self.get_logger().info(
                f'Transformación SE(3) por PnP calculada con {self.robot_pts.shape[0]} pares '
                f'(RMSE={rmse_px:.2f} px, t={np.round(trans, 4).tolist()}, '
                f'det(R)={np.linalg.det(rot):.4f}).'
            )

    def _check_frame_dimensions(
        self,
        source: str,
        width: int,
        height: int,
    ) -> bool:
        """Log dimension mismatches once and reject those frames."""
        try:
            _validate_frame_dimensions(width, height, source)
        except ValueError as exc:
            if source not in self.dimension_errors_reported:
                self.get_logger().error(str(exc))
                self.dimension_errors_reported.add(source)
            return False
        return True

    def depth_callback(self, msg: Image):
        if not self._check_frame_dimensions(
            'Aligned depth message',
            msg.width,
            msg.height,
        ):
            return

        raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if raw.ndim != 2 or not self._check_frame_dimensions(
            'Decoded aligned depth image',
            raw.shape[1],
            raw.shape[0],
        ):
            return

        if msg.encoding == '16UC1':
            depth_m = raw.astype(np.float64) * 0.001
        elif msg.encoding == '32FC1':
            depth_m = raw.astype(np.float64)
        else:
            depth_m = raw.astype(np.float64) * 0.001
        self.depth_buffer.append((_stamp_to_ns(msg.header.stamp), depth_m))

    def color_callback(self, msg: Image):
        if not self._check_frame_dimensions(
            'RGB message',
            msg.width,
            msg.height,
        ):
            return

        color_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if not self._check_frame_dimensions(
            'Decoded RGB image',
            color_bgr.shape[1],
            color_bgr.shape[0],
        ):
            return

        self.color_buffer.append((_stamp_to_ns(msg.header.stamp), color_bgr))

    def _find_closest(self, buffer, target_ns: int):
        best_item = None
        best_diff = self.max_stamp_diff_ns + 1
        for stamp_ns, data in reversed(buffer):
            diff = abs(stamp_ns - target_ns)
            if diff == 0:
                return data
            if diff < best_diff:
                best_diff = diff
                best_item = data
        return best_item if best_diff <= self.max_stamp_diff_ns else None

    def _estimate_depth_m(self, depth_m: np.ndarray, color_bgr, u: float, v: float):
        h, w = depth_m.shape
        if not (0.0 <= u < w and 0.0 <= v < h):
            return None

        u_i = int(round(u))
        v_i = int(round(v))
        x1, x2 = max(0, u_i - self.radius), min(w, u_i + self.radius + 1)
        y1, y2 = max(0, v_i - self.radius), min(h, v_i + self.radius + 1)

        patch_m = depth_m[y1:y2, x1:x2]
        valid = (
            np.isfinite(patch_m)
            & (patch_m > self.min_z)
            & (patch_m < self.table_z - self.table_margin)
        )
        if int(np.count_nonzero(valid)) < self.min_valid:
            return None

        xs = np.arange(x1, x2, dtype=np.float64) - u
        ys = np.arange(y1, y2, dtype=np.float64) - v
        du, dv = np.meshgrid(xs, ys)
        weights_2d = np.exp(-(du**2 + dv**2) / (2.0 * self.sigma_s**2))

        if color_bgr is not None and color_bgr.shape[:2] == (h, w):
            patch_bgr = color_bgr[y1:y2, x1:x2].astype(np.float64)
            center_bgr = color_bgr[
                np.clip(v_i, 0, h - 1),
                np.clip(u_i, 0, w - 1),
            ].astype(np.float64)
            color_dist2 = np.sum((patch_bgr - center_bgr) ** 2, axis=2)
            weights_2d *= np.exp(-color_dist2 / (2.0 * self.sigma_c**2))

        weights = weights_2d[valid]
        if float(np.sum(weights)) <= 1e-12:
            return None

        return _weighted_median(patch_m[valid], weights)

    def yolo_callback(self, msg: PointStamped):
        if self.intrinsics is None:
            return
        if self.apply_world_transform and self.transform_cam_to_world is None:
            return

        u = float(msg.point.x)
        v = float(msg.point.y)
        if u < 0.0 or v < 0.0:
            return

        target_ns = _stamp_to_ns(msg.header.stamp)
        depth_m = self._find_closest(self.depth_buffer, target_ns)
        if depth_m is None:
            return

        color_bgr = self._find_closest(self.color_buffer, target_ns)
        z_c = self._estimate_depth_m(depth_m, color_bgr, u, v)
        if z_c is None:
            return

        z_c = float(z_c)
        if np.any(self.dist_coeffs != 0.0):
            undist = cv2.undistortPoints(
                np.array([[[u, v]]], dtype=np.float64),
                self.k_mat,
                self.dist_coeffs,
            ).reshape(2)
            x_c = float(undist[0] * z_c)
            y_c = float(undist[1] * z_c)
        else:
            fx, fy, cx, cy = self.intrinsics
            x_c = float((u - cx) * z_c / fx)
            y_c = float((v - cy) * z_c / fy)

        point_msg = PointStamped()
        point_msg.header = msg.header

        if self.apply_world_transform:
            p_cam_h = np.array([x_c, y_c, z_c, 1.0], dtype=np.float64)
            p_world_h = self.transform_cam_to_world @ p_cam_h
            point_msg.header.frame_id = self.world_frame_id
            point_msg.point.x = float(p_world_h[0])
            point_msg.point.y = float(p_world_h[1])
            point_msg.point.z = float(p_world_h[2])
        else:
            point_msg.point.x = x_c
            point_msg.point.y = y_c
            point_msg.point.z = z_c

        self.hand_pub.publish(point_msg)


def main(args=None):
    rclpy.init(args=args)
    node = HandDepthExtractorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
