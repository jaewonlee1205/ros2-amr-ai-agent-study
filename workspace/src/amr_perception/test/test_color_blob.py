import math

import numpy as np
import pytest

from amr_perception.color_blob import bearing_from_pixel, color_mask, largest_blob
from amr_perception.odom_imu_compare import angle_diff, yaw_from_quaternion


def make_image_with_red_square(x0, y0, size=20, w=320, h=240):
    img = np.full((h, w, 3), 128, dtype=np.uint8)        # 회색 배경
    img[y0:y0 + size, x0:x0 + size] = (0, 0, 220)        # BGR 빨강
    return img


def test_red_square_found_at_center_of_square():
    img = make_image_with_red_square(200, 100)
    blob = largest_blob(color_mask(img, 'red'), min_area=50)
    assert blob is not None
    cx, cy, area = blob
    assert abs(cx - 209.5) <= 1 and abs(cy - 109.5) <= 1
    assert area > 300


def test_small_blob_ignored():
    img = make_image_with_red_square(10, 10, size=5)
    assert largest_blob(color_mask(img, 'red'), min_area=50) is None


def test_no_green_in_red_image():
    img = make_image_with_red_square(50, 50)
    assert largest_blob(color_mask(img, 'green'), min_area=10) is None


def test_bearing_sign_and_value():
    assert bearing_from_pixel(160, fx=277.0, cx=160.0) == pytest.approx(0.0)
    assert bearing_from_pixel(60, fx=277.0, cx=160.0) > 0      # 왼쪽은 +
    assert bearing_from_pixel(437, fx=277.0, cx=160.0) == pytest.approx(-math.pi / 4)


def test_yaw_from_quaternion():
    half = math.radians(90) / 2
    assert yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)) == pytest.approx(math.pi / 2)


def test_angle_diff_wraps():
    assert angle_diff(math.radians(179), math.radians(-179)) == pytest.approx(math.radians(-2))
