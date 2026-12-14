"""Tests for depth extractor calibration image dimensions."""

from ai_vision.depth_extractor import (
    CALIBRATION_IMAGE_SIZE,
    RGB_POINTS_2D,
    _validate_calibration_points,
    _validate_frame_dimensions,
)

import numpy as np

import pytest


def test_calibration_points_fit_expected_image_size():
    """Keep the configured calibration correspondences within the image."""
    width, height = CALIBRATION_IMAGE_SIZE
    _validate_frame_dimensions(width, height, 'RGB')
    _validate_calibration_points(RGB_POINTS_2D)


@pytest.mark.parametrize(
    ('width', 'height'),
    [(640, 480), (1280, 800), (1920, 1080)],
)
def test_frame_dimensions_must_match_calibration(width, height):
    """Reject streams whose pixel coordinates do not match calibration."""
    with pytest.raises(ValueError, match='calibration requires 1280x720'):
        _validate_frame_dimensions(width, height, 'RGB')


def test_calibration_points_must_be_inside_image():
    """Reject calibration coordinates outside the configured image bounds."""
    points = np.array([[1280.0, 719.0]])

    with pytest.raises(ValueError, match='must lie inside'):
        _validate_calibration_points(points)
