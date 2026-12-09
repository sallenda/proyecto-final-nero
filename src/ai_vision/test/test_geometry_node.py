"""Tests for geometry calibration and reconstruction."""
from ai_vision.geometry_node import (
    _base_from_camera_projection,
    _estimate_projection_matrix,
    _project_points,
    _xy_at_height,
)

import numpy as np

import pytest


def _known_camera():
    intrinsic = np.array(
        [
            [800.0, 0.0, 320.0],
            [0.0, 800.0, 240.0],
            [0.0, 0.0, 1.0],
        ],
    )
    rotation_translation = np.column_stack(
        (np.eye(3), np.array([0.0, 0.0, 5.0])),
    )
    projection = intrinsic @ rotation_translation
    world_points = np.array(
        [
            [-1.0, -1.0, 0.0],
            [1.0, -1.0, 0.0],
            [-1.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [-1.0, -1.0, 1.0],
            [1.0, -1.0, 1.0],
            [-1.0, 1.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.3, -0.4, 2.0],
        ],
    )
    image_points = _project_points(projection, world_points)
    return projection, world_points, image_points


def test_dlt_estimates_projection_and_recovers_xy():
    """Estimate a 3D projection from points and recover XY at known height."""
    known_projection, world_points, image_points = _known_camera()
    estimated_projection, rms_error = _estimate_projection_matrix(
        image_points,
        world_points,
    )

    np.testing.assert_allclose(
        _project_points(estimated_projection, world_points),
        image_points,
        atol=1e-8,
    )
    assert rms_error < 1e-8

    target = np.array([0.25, -0.15, 1.4])
    target_pixel = _project_points(
        known_projection,
        target.reshape(1, 3),
    )[0]
    recovered_xy = _xy_at_height(
        estimated_projection,
        target_pixel[0],
        target_pixel[1],
        target[2],
    )
    np.testing.assert_allclose(recovered_xy, target[:2], atol=1e-8)


def test_projection_decomposition_recovers_camera_pose():
    """Recover camera-to-world rotation and origin from its projection."""
    projection, _, _ = _known_camera()

    rotation, camera_origin = _base_from_camera_projection(projection)

    np.testing.assert_allclose(rotation, np.eye(3), atol=1e-8)
    np.testing.assert_allclose(camera_origin, [0.0, 0.0, -5.0], atol=1e-8)


def test_dlt_rejects_coplanar_world_points():
    """Require calibration points with variation in all three dimensions."""
    world_points = np.array(
        [
            [-1.0, -1.0, 0.0],
            [1.0, -1.0, 0.0],
            [-1.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, -0.5, 0.0],
            [0.5, 0.0, 0.0],
        ],
    )
    image_points = np.zeros((6, 2))

    with pytest.raises(ValueError, match='non-coplanar'):
        _estimate_projection_matrix(image_points, world_points)
