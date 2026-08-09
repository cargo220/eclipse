import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("eclipse_pkg_msgs")

from eclipse_pkg.wheel_odometry import (
    differential_drive_twist,
    integrate_pose,
)


def test_differential_drive_twist_straight():
    linear, angular = differential_drive_twist(0.2, 0.2, 0.5)
    assert linear == 0.2
    assert angular == 0.0


def test_differential_drive_twist_turning():
    linear, angular = differential_drive_twist(0.1, 0.3, 0.5)
    assert math.isclose(linear, 0.2)
    assert math.isclose(angular, 0.4)


def test_integrate_pose_along_x_axis():
    x, y, theta = integrate_pose(0.0, 0.0, 0.0, 0.2, 0.1, 2.0)
    assert math.isclose(x, 0.4)
    assert math.isclose(y, 0.0)
    assert math.isclose(theta, 0.2)


def test_integrate_pose_with_existing_heading():
    x, y, theta = integrate_pose(1.0, 2.0, math.pi / 2.0, 0.5, 0.0, 2.0)
    assert math.isclose(x, 1.0)
    assert math.isclose(y, 3.0)
    assert math.isclose(theta, math.pi / 2.0)
