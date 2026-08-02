import math

from eclipse_pkg.heading_hold import (
    calculate_heading_hold_correction,
    normalize_angle,
    quaternion_to_yaw,
)


def test_quaternion_to_yaw_zero():
    assert quaternion_to_yaw(0.0, 0.0, 0.0, 1.0) == 0.0


def test_quaternion_to_yaw_half_turn():
    yaw = quaternion_to_yaw(0.0, 0.0, 1.0, 0.0)
    assert math.isclose(abs(yaw), math.pi, rel_tol=0.0, abs_tol=1e-9)


def test_normalize_angle_wraps_into_pi_range():
    assert math.isclose(normalize_angle(3.5), math.atan2(math.sin(3.5), math.cos(3.5)))
    assert math.isclose(
        normalize_angle(-3.5),
        math.atan2(math.sin(-3.5), math.cos(-3.5)),
    )


def test_heading_hold_resets_when_not_straight_or_missing_imu():
    assert calculate_heading_hold_correction(
        cmd_v=0.0,
        cmd_w=0.0,
        has_imu_yaw=True,
        imu_yaw=0.1,
        heading_target_yaw=0.2,
        min_cmd_vel=0.05,
        cmd_w_threshold=0.02,
        kp=0.8,
        max_w=0.3,
    ) == (0.0, None)
    assert calculate_heading_hold_correction(
        cmd_v=0.1,
        cmd_w=0.03,
        has_imu_yaw=True,
        imu_yaw=0.1,
        heading_target_yaw=0.2,
        min_cmd_vel=0.05,
        cmd_w_threshold=0.02,
        kp=0.8,
        max_w=0.3,
    ) == (0.0, None)
    assert calculate_heading_hold_correction(
        cmd_v=0.1,
        cmd_w=0.0,
        has_imu_yaw=False,
        imu_yaw=0.1,
        heading_target_yaw=0.2,
        min_cmd_vel=0.05,
        cmd_w_threshold=0.02,
        kp=0.8,
        max_w=0.3,
    ) == (0.0, None)


def test_heading_hold_initializes_target_before_correcting():
    correction, target = calculate_heading_hold_correction(
        cmd_v=0.1,
        cmd_w=0.0,
        has_imu_yaw=True,
        imu_yaw=0.25,
        heading_target_yaw=None,
        min_cmd_vel=0.05,
        cmd_w_threshold=0.02,
        kp=0.8,
        max_w=0.3,
    )
    assert correction == 0.0
    assert target == 0.25


def test_heading_hold_calculates_limited_correction():
    correction, target = calculate_heading_hold_correction(
        cmd_v=0.1,
        cmd_w=0.0,
        has_imu_yaw=True,
        imu_yaw=0.0,
        heading_target_yaw=1.0,
        min_cmd_vel=0.05,
        cmd_w_threshold=0.02,
        kp=0.8,
        max_w=0.3,
    )
    assert correction == 0.3
    assert target == 1.0
