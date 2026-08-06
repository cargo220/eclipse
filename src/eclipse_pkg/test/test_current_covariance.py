import math

from eclipse_pkg.current_covariance import (
    CurrentCovarianceConfig,
    CurrentCovarianceState,
    apply_gps_good_wheel_covariance_floor,
    calculate_current_covariance,
    gps_fix_status_is_good,
)


def config():
    return CurrentCovarianceConfig(
        normal_std=60.0,
        cov_gain=5.0,
        terrain_samples=4,
        continuous_max_cov=0.5,
        baseline_alpha=0.01,
        baseline_margin=1.5,
        baseline_max_std=120.0,
        baseline_std_step_limit=2.0,
        baseline_min_cmd_v=0.05,
        baseline_max_cmd_w=0.03,
        baseline_min_wheel_speed=0.03,
        shock_std_step=3.0,
        shock_ratio=1.8,
        base_cov=0.0018,
        max_cov=99.0,
    )


def state(**overrides):
    values = {
        "baseline": 60.0,
        "exceed_count": 0,
        "rough_count": 0,
        "shock_active": False,
        "prev_avg_std": None,
        "baseline_sample_count": 0,
    }
    values.update(overrides)
    return CurrentCovarianceState(**values)


def test_normal_current_resets_counts_and_keeps_base_covariance():
    result = calculate_current_covariance(
        avg_std=40.0,
        state=state(exceed_count=3, rough_count=4, shock_active=True),
        config=config(),
        samples_ready=False,
        cmd_v=0.1,
        cmd_w=0.0,
        wheel_odom_speed=0.1,
    )
    assert result.current_mode == "normal"
    assert result.dynamic_cov == 0.0018
    assert result.state.exceed_count == 0
    assert result.state.rough_count == 0
    assert not result.state.shock_active


def test_learned_normal_uses_baseline_margin_without_delta():
    result = calculate_current_covariance(
        avg_std=80.0,
        state=state(baseline=60.0),
        config=config(),
        samples_ready=False,
        cmd_v=0.1,
        cmd_w=0.0,
        wheel_odom_speed=0.1,
    )
    assert result.current_mode == "learned_normal"
    assert result.current_delta == 0.0
    assert result.dynamic_cov == 0.0018
    assert result.effective_normal_std == 90.0


def test_shock_allows_large_covariance_delta():
    result = calculate_current_covariance(
        avg_std=120.0,
        state=state(prev_avg_std=60.0),
        config=config(),
        samples_ready=True,
        cmd_v=0.1,
        cmd_w=0.0,
        wheel_odom_speed=0.1,
    )
    assert result.current_mode == "shock"
    assert result.current_raw_delta == 4501.0
    assert result.current_delta == 4501.0
    assert result.dynamic_cov == 99.0
    assert result.state.exceed_count == 1
    assert result.state.shock_active


def test_continuous_current_delta_is_capped():
    result = calculate_current_covariance(
        avg_std=120.0,
        state=state(exceed_count=3, rough_count=3, shock_active=True),
        config=config(),
        samples_ready=True,
        cmd_v=0.1,
        cmd_w=0.0,
        wheel_odom_speed=0.1,
    )
    assert result.current_mode == "continuous"
    assert math.isclose(result.dynamic_cov, 0.5)
    assert result.state.exceed_count == 4


def test_baseline_updates_only_under_stable_motion():
    result = calculate_current_covariance(
        avg_std=50.0,
        state=state(prev_avg_std=50.0),
        config=config(),
        samples_ready=True,
        cmd_v=0.1,
        cmd_w=0.0,
        wheel_odom_speed=0.1,
    )
    assert result.baseline_updated
    assert result.baseline_update_reason == "updated"
    assert result.state.baseline_sample_count == 1


def test_baseline_skip_reason_reports_first_blocking_condition():
    defaults = {
        "avg_std": 50.0,
        "state": state(prev_avg_std=50.0),
        "config": config(),
        "samples_ready": True,
        "cmd_v": 0.1,
        "cmd_w": 0.0,
        "wheel_odom_speed": 0.1,
    }
    cases = [
        ({"samples_ready": False}, "samples_not_ready"),
        ({"cmd_v": 0.0}, "cmd_v_low"),
        ({"cmd_w": 0.03}, "cmd_w_high"),
        ({"wheel_odom_speed": 0.0}, "wheel_speed_low"),
        ({"avg_std": 50.0, "state": state(prev_avg_std=47.0)}, "std_step_high"),
    ]

    for overrides, expected_reason in cases:
        values = {**defaults, **overrides}
        result = calculate_current_covariance(**values)
        assert not result.baseline_updated
        assert result.baseline_update_reason == expected_reason


def test_baseline_skip_reason_reports_shock():
    result = calculate_current_covariance(
        avg_std=120.0,
        state=state(prev_avg_std=60.0),
        config=config(),
        samples_ready=True,
        cmd_v=0.1,
        cmd_w=0.0,
        wheel_odom_speed=0.1,
    )
    assert result.current_mode == "shock"
    assert not result.baseline_updated
    assert result.baseline_update_reason == "shock"


def test_gps_good_wheel_covariance_floor_is_only_applied_when_gps_is_good():
    assert apply_gps_good_wheel_covariance_floor(
        current_cov=0.0018,
        gps_good=False,
        gps_good_cov=0.015,
        max_cov=99.0,
    ) == 0.0018
    assert apply_gps_good_wheel_covariance_floor(
        current_cov=0.0018,
        gps_good=True,
        gps_good_cov=0.015,
        max_cov=99.0,
    ) == 0.015
    assert apply_gps_good_wheel_covariance_floor(
        current_cov=0.5,
        gps_good=True,
        gps_good_cov=0.015,
        max_cov=99.0,
    ) == 0.5


def test_gps_fix_status_accepts_rtk_float_and_fixed_only():
    assert not gps_fix_status_is_good(None, 1)
    assert not gps_fix_status_is_good(-1, 1)
    assert not gps_fix_status_is_good(0, 1)
    assert gps_fix_status_is_good(1, 1)
    assert gps_fix_status_is_good(2, 1)
