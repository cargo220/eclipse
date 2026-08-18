import math

from eclipse_pkg import eclipse_test_config as config


def test_wheel_runtime_constants_match_current_robot_setup():
    assert config.WHEEL_SEPARATION == 0.4788
    assert config.WHEEL_COMMAND_RADIUS == 0.090
    assert config.WHEEL_ODOM_RADIUS == 0.090
    assert config.MOTOR_DRIVE_GEAR_TEETH == 24.0
    assert config.WHEEL_DRIVEN_GEAR_TEETH == 30.0
    assert math.isclose(config.MOTOR_TO_WHEEL_SPEED_RATIO, 0.8)
    assert config.FIXED_HEIGHT_DOWN_MM == 45.0
    assert config.DXL_LEFT_IDS == (2, 3)
    assert config.DXL_RIGHT_IDS == (12, 13)
    assert config.DXL_HEIGHT_IDS == (11, 1)
    assert config.HEIGHT_POSITION_LIMITS_BY_ID == {
        config.DXL_HEIGHT_FRONT_ID: (836, 1407),
        config.DXL_HEIGHT_REAR_ID: (2671, 2845),
    }
    assert config.WHEEL_TORQUE_DISABLE_ON_SHUTDOWN is True
    assert config.HEIGHT_TORQUE_HOLD_ON_SHUTDOWN is True


def test_dynamixel_velocity_conversion_factor_uses_velocity_unit():
    expected = (60.0 / (2.0 * math.pi)) / config.VELOCITY_UNIT_RPM
    assert math.isclose(config.RAD_PER_SEC_TO_DXL_VEL_FACTOR, expected)


def test_motor_safety_limits_are_conservative():
    assert config.MOTOR_TEMPERATURE_WARN_C < config.MOTOR_TEMPERATURE_STOP_C
    assert config.MOTOR_TEMPERATURE_STOP_C < config.MOTOR_TEMPERATURE_LIMIT_C
    assert config.MOTOR_TEMPERATURE_LIMIT_C == 70
    assert config.MOTOR_PWM_LIMIT == 885
    assert config.MOTOR_PWM_STALL_THRESHOLD < config.MOTOR_PWM_LIMIT
    assert math.isclose(
        config.MOTOR_PWM_LIMIT * config.MOTOR_PWM_UNIT_PERCENT,
        100.005,
    )
    assert config.MOTOR_BUS_WATCHDOG == 0
    assert math.isclose(
        config.MOTOR_BUS_WATCHDOG * config.MOTOR_BUS_WATCHDOG_UNIT_SEC,
        0.0,
    )
    assert config.MOTOR_SHUTDOWN_MASK == 0x3D
    assert config.MOTOR_TEMP_WARN_SPEED_SCALE < 1.0
    assert config.MOTOR_SAFETY_READ_FAILURE_LIMIT >= 3


def test_covariance_config_matches_named_constants():
    covariance = config.CURRENT_COVARIANCE_CONFIG
    assert covariance.normal_std == config.NORMAL_STD
    assert covariance.cov_gain == config.COV_GAIN
    assert covariance.terrain_samples == config.CURRENT_TERRAIN_SAMPLES
    assert covariance.continuous_max_cov == config.CONTINUOUS_TERRAIN_MAX_COV
    assert covariance.baseline_alpha == config.CURRENT_BASELINE_ALPHA
    assert covariance.baseline_margin == config.CURRENT_BASELINE_MARGIN
    assert covariance.baseline_max_std == config.CURRENT_BASELINE_MAX_STD
    assert covariance.max_cov == config.MAX_COV


def test_control_dt_scales_sample_buffers_to_wall_time_windows():
    """BUFFER_SIZE / terrain samples / baseline alpha track CONTROL_DT."""
    assert config.CONTROL_DT > 0.0
    assert config.BUFFER_SIZE == max(
        4, int(round(config.CURRENT_BUFFER_WINDOW_SEC / config.CONTROL_DT))
    )
    assert config.CURRENT_TERRAIN_SAMPLES == max(
        2, int(round(config.CURRENT_TERRAIN_WINDOW_SEC / config.CONTROL_DT))
    )
    # At 0.125 s (8 Hz wheel loop): buffer ~1.25 s → 10 samples; terrain ~0.5 s → 4 samples.
    assert config.BUFFER_SIZE >= 4
    assert config.CURRENT_TERRAIN_SAMPLES >= 2
    # Wall-time EMA strength ≈ reference 8 Hz * 0.01.
    rate_alpha = (1.0 / config.CONTROL_DT) * config.CURRENT_BASELINE_ALPHA
    ref_rate_alpha = (1.0 / config._REF_CONTROL_DT) * config._REF_BASELINE_ALPHA
    assert math.isclose(rate_alpha, ref_rate_alpha, rel_tol=1e-6)
    # Freshness window for AI traction samples stays at least one wheel period.
    assert config.CONTROL_DT <= 0.5


def test_gps_good_wheel_odom_covariance_constants_are_current_trial_values():
    assert config.GPS_MIN_GOOD_FIX_STATUS == 1
    assert config.GPS_GOOD_WHEEL_ODOM_COV == 0.015
    assert config.GPS_POSE_COVARIANCE_FLOOR == 0.004
    assert config.GPS_FIX_TIMEOUT_SEC == 1.0
    assert config.GPS_VELOCITY_TIMEOUT_SEC == 1.0


def test_wheel_odom_slip_bias_constants_are_removed():
    assert not hasattr(config, "WHEEL_ODOM_SLIP_BIAS_MPS")
    assert not hasattr(config, "WHEEL_ODOM_SLIP_BIAS_MIN_CMD_V")
    assert not hasattr(config, "WHEEL_ODOM_SLIP_BIAS_MAX_CMD_W")
