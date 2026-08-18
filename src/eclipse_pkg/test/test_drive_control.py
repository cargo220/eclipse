import math

from eclipse_pkg import eclipse_test_config as config
from eclipse_pkg.drive_control import (
    DRIVE_STATE_BRAKING,
    DRIVE_STATE_CRUISING,
    DRIVE_STATE_STOPPED,
    DRIVE_STATE_TURNING,
    DriveControlConfig,
    DriveController,
    DriveInput,
    apply_navigation_stop,
    block_autonomy_reverse,
    normalize_trigger,
)


def test_default_linear_speed_limit_matches_180mm_trial():
    speed_limit = DriveControlConfig().max_linear_speeds[0]
    assert speed_limit == 0.2245
    velocity_ticks = int(
        (
            speed_limit
            / config.WHEEL_COMMAND_RADIUS
            / config.MOTOR_TO_WHEEL_SPEED_RATIO
        )
        * config.RAD_PER_SEC_TO_DXL_VEL_FACTOR
    )
    assert velocity_ticks == 130


def test_normalize_trigger_default_game_controller_axis():
    assert normalize_trigger(1.0) == 0.0
    assert normalize_trigger(-1.0) == 1.0
    assert math.isclose(normalize_trigger(0.0), 0.5)


def test_autonomy_reverse_is_blocked_but_manual_reverse_is_preserved():
    assert block_autonomy_reverse(-0.2, autonomy_active=True) == 0.0
    assert block_autonomy_reverse(-0.2, autonomy_active=False) == -0.2
    assert block_autonomy_reverse(0.2, autonomy_active=True) == 0.2


def test_navigation_stop_blocks_linear_and_angular_motion():
    assert apply_navigation_stop(0.2, -0.5, True) == (0.0, 0.0)
    assert apply_navigation_stop(0.2, -0.5, False) == (0.2, -0.5)


def test_deadman_missing_stops_command():
    controller = DriveController()
    output = controller.step(
        DriveInput(accel=1.0, deadman=False),
        now_sec=0.0,
        input_age_sec=0.0,
    )
    assert output.linear == 0.0
    assert output.angular == 0.0
    assert output.state == DRIVE_STATE_STOPPED
    assert output.height_allowed is False


def test_acceleration_is_rate_limited():
    config = DriveControlConfig(
        max_linear_speeds=(0.20,),
        max_linear_accel=0.10,
    )
    controller = DriveController(config)

    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.0)
    output = controller.step(DriveInput(accel=1.0, deadman=True), now_sec=1.0)

    assert math.isclose(output.linear, 0.10)


def test_brake_overrides_accel():
    config = DriveControlConfig(
        max_linear_speeds=(0.20,),
        max_linear_accel=1.0,
        max_linear_decel=1.0,
    )
    controller = DriveController(config)

    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.0)
    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.2)
    output = controller.step(
        DriveInput(accel=1.0, brake=1.0, deadman=True),
        now_sec=0.4,
    )

    assert output.linear == 0.0
    assert output.angular == 0.0
    assert output.state == DRIVE_STATE_BRAKING
    assert output.height_allowed is False


def test_direct_target_linear_is_rate_limited():
    config = DriveControlConfig(
        max_linear_speeds=(0.20,),
        max_linear_accel=0.10,
    )
    controller = DriveController(config)

    controller.step(DriveInput(target_linear=0.08, deadman=True), now_sec=0.0)
    output = controller.step(
        DriveInput(target_linear=0.08, deadman=True),
        now_sec=0.2,
    )

    assert math.isclose(output.linear, 0.02)


def test_direct_target_linear_is_clamped_to_speed_mode():
    config = DriveControlConfig(
        max_linear_speeds=(0.05,),
        max_linear_accel=1.0,
    )
    controller = DriveController(config)

    controller.step(DriveInput(target_linear=0.20, deadman=True), now_sec=0.0)
    output = controller.step(
        DriveInput(target_linear=0.20, deadman=True),
        now_sec=1.0,
    )

    assert math.isclose(output.linear, 0.05)


def test_direct_negative_target_linear_is_rate_limited():
    config = DriveControlConfig(
        max_linear_speeds=(0.20,),
        max_linear_accel=0.10,
    )
    controller = DriveController(config)

    controller.step(DriveInput(target_linear=-0.08, deadman=True), now_sec=0.0)
    output = controller.step(
        DriveInput(target_linear=-0.08, deadman=True),
        now_sec=0.2,
    )

    assert math.isclose(output.linear, -0.02)


def test_direct_negative_target_linear_is_clamped_to_speed_mode():
    config = DriveControlConfig(
        max_linear_speeds=(0.05,),
        max_linear_accel=1.0,
    )
    controller = DriveController(config)

    controller.step(DriveInput(target_linear=-0.20, deadman=True), now_sec=0.0)
    output = controller.step(
        DriveInput(target_linear=-0.20, deadman=True),
        now_sec=1.0,
    )

    assert math.isclose(output.linear, -0.05)


def test_direction_change_decelerates_to_zero_before_reverse():
    config = DriveControlConfig(
        max_linear_speeds=(0.20,),
        max_linear_accel=1.0,
        max_linear_decel=1.0,
    )
    controller = DriveController(config)

    controller.step(DriveInput(target_linear=0.10, deadman=True), now_sec=0.0)
    controller.step(DriveInput(target_linear=0.10, deadman=True), now_sec=0.1)
    output = controller.step(
        DriveInput(target_linear=-0.10, deadman=True),
        now_sec=0.2,
    )

    assert math.isclose(output.linear, 0.0)


def test_timeout_stops_immediately():
    config = DriveControlConfig(
        max_linear_speeds=(0.20,),
        max_linear_accel=1.0,
    )
    controller = DriveController(config)

    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.0)
    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.2)
    output = controller.step(
        DriveInput(accel=1.0, deadman=True),
        now_sec=0.6,
        input_age_sec=1.0,
    )

    assert output.linear == 0.0
    assert output.angular == 0.0
    assert output.state == DRIVE_STATE_STOPPED
    assert output.height_allowed is False


def test_height_allowed_only_after_stable_straight_motion():
    config = DriveControlConfig(
        max_linear_speeds=(0.10,),
        max_linear_accel=1.0,
        cruise_min_duration=1.0,
        min_height_speed=0.05,
    )
    controller = DriveController(config)

    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.0)
    controller.step(DriveInput(accel=1.0, deadman=True), now_sec=0.2)
    output = controller.step(DriveInput(accel=1.0, deadman=True), now_sec=1.2)

    assert output.state == DRIVE_STATE_CRUISING
    assert output.height_allowed is True


def test_turning_disables_height_allowed():
    config = DriveControlConfig(
        max_linear_speeds=(0.10,),
        max_linear_accel=1.0,
        max_angular_accel=10.0,
        cruise_min_duration=1.0,
        min_height_speed=0.05,
    )
    controller = DriveController(config)

    controller.step(DriveInput(accel=1.0, deadman=True, steer=1.0), now_sec=0.0)
    output = controller.step(
        DriveInput(accel=1.0, deadman=True, steer=1.0),
        now_sec=1.2,
    )

    assert output.state == DRIVE_STATE_TURNING
    assert output.height_allowed is False


def test_steering_without_accel_does_not_turn_in_place():
    config = DriveControlConfig(
        max_linear_speeds=(0.10,),
        max_angular_accel=10.0,
    )
    controller = DriveController(config)

    controller.step(DriveInput(accel=0.0, deadman=True, steer=1.0), now_sec=0.0)
    output = controller.step(
        DriveInput(accel=0.0, deadman=True, steer=1.0),
        now_sec=1.0,
    )

    assert output.linear == 0.0
    assert output.angular == 0.0
    assert output.state == DRIVE_STATE_STOPPED


# --- 휠 포화 시 비례 축소 (2026-08-11) ---------------------------------
#
# 차동구동은 두 바퀴 속도의 "비율"로 선회한다. 빠른 쪽만 펌웨어에서 잘리면
# 그 비율이 바뀌어 명령한 호와 다른 호를 그리게 되고(덜 돌고 덜 나감),
# Nav2 가 경로 이탈을 보고 더 세게 조향하면서 서로를 쫓을 수 있다.
# 양쪽을 같은 비율로 줄이면 호는 지키고 속도만 떨어진다.

from eclipse_pkg.drive_control import scale_to_wheel_limit  # noqa: E402


def test_no_scaling_when_within_limit():
    left, right, scale = scale_to_wheel_limit(80.0, 100.0, 130.0)
    assert (left, right, scale) == (80.0, 100.0, 1.0)


def test_scales_both_wheels_when_one_exceeds():
    left, right, scale = scale_to_wheel_limit(100.0, 200.0, 130.0)
    assert scale == 0.65
    assert left == 65.0
    assert right == 130.0          # 넘친 쪽이 정확히 한계에 맞춰진다


def test_turn_ratio_is_preserved_under_saturation():
    """핵심 성질: 축소 후에도 좌우 비율이 같아야 호가 보존된다."""
    left_in, right_in = 90.0, 160.0
    left, right, _ = scale_to_wheel_limit(left_in, right_in, 130.0)
    assert abs((right / left) - (right_in / left_in)) < 1e-9


def test_reverse_and_spin_use_magnitude_not_sign():
    """제자리 회전(부호 반대)에서도 크기 기준으로 판정한다."""
    left, right, scale = scale_to_wheel_limit(-200.0, 200.0, 130.0)
    assert scale == 0.65
    assert left == -130.0
    assert right == 130.0


def test_unknown_limit_disables_scaling():
    """한계 읽기 실패(0)를 '한계 0'으로 오해해 전부 정지시키면 안 된다."""
    for bad_limit in (0.0, -1.0):
        left, right, scale = scale_to_wheel_limit(500.0, 900.0, bad_limit)
        assert (left, right, scale) == (500.0, 900.0, 1.0)


def test_zero_command_is_untouched():
    assert scale_to_wheel_limit(0.0, 0.0, 130.0) == (0.0, 0.0, 1.0)
