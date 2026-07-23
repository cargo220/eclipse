import ast
import math
from pathlib import Path

from eclipse_pkg import dyxel_sync_config as config


DYXEL_SYNC_SOURCE = (
    Path(__file__).resolve().parents[1] / "eclipse_pkg" / "dyxel_sync.py"
)


def _controller_class():
    tree = ast.parse(DYXEL_SYNC_SOURCE.read_text())
    return next(
        node
        for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "DxlSyncController"
    )


def _controller_method(method_name):
    controller_class = _controller_class()
    return next(
        node
        for node in controller_class.body
        if isinstance(node, ast.FunctionDef) and node.name == method_name
    )


def _method_call_names(method_node):
    return {
        call.func.attr
        for call in ast.walk(method_node)
        if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
    }


def _self_attr_name(node):
    if (
        isinstance(node, ast.Attribute)
        and isinstance(node.value, ast.Name)
        and node.value.id == "self"
    ):
        return node.attr
    return None


def test_wheel_runtime_constants_match_current_robot_setup():
    assert config.WHEEL_SEPARATION == 0.4555
    assert config.WHEEL_COMMAND_RADIUS == 0.08
    assert config.WHEEL_ODOM_RADIUS == 0.08
    assert config.MOTOR_DRIVE_GEAR_TEETH == 24.0
    assert config.WHEEL_DRIVEN_GEAR_TEETH == 30.0
    assert math.isclose(config.MOTOR_TO_WHEEL_SPEED_RATIO, 0.8)
    assert config.DXL_LEFT_IDS == (2, 3)
    assert config.DXL_RIGHT_IDS == (12, 13)
    assert config.DXL_HEIGHT_IDS == (11, 1)
    assert config.HEIGHT_POSITION_LIMITS_BY_ID == {
        config.DXL_HEIGHT_FRONT_ID: (836, 1407),
        config.DXL_HEIGHT_REAR_ID: (2671, 2845),
    }


def test_dynamixel_velocity_conversion_factor_uses_velocity_unit():
    expected = (60.0 / (2.0 * math.pi)) / config.VELOCITY_UNIT_RPM
    assert math.isclose(config.RAD_PER_SEC_TO_DXL_VEL_FACTOR, expected)


def test_covariance_config_matches_named_constants():
    assert config.BASE_COV == 0.0018
    assert config.GPS_GOOD_FIX_STATUS == 2
    assert config.GPS_GOOD_WHEEL_ODOM_COV == 0.015
    assert config.GPS_POSE_COVARIANCE_FLOOR == 0.004
    assert config.GPS_FIX_TIMEOUT_SEC == 1.0
    assert config.GPS_VELOCITY_TIMEOUT_SEC == 1.0
    assert config.NORMAL_STD == 60.0
    assert config.COV_GAIN == 5.0
    assert config.CURRENT_TERRAIN_SAMPLES == 4
    assert config.CURRENT_BASELINE_MAX_STD == 120.0

    covariance = config.CURRENT_COVARIANCE_CONFIG
    assert covariance.normal_std == config.NORMAL_STD
    assert covariance.cov_gain == config.COV_GAIN
    assert covariance.terrain_samples == config.CURRENT_TERRAIN_SAMPLES
    assert covariance.continuous_max_cov == config.CONTINUOUS_TERRAIN_MAX_COV
    assert covariance.baseline_alpha == config.CURRENT_BASELINE_ALPHA
    assert covariance.baseline_margin == config.CURRENT_BASELINE_MARGIN
    assert covariance.baseline_max_std == config.CURRENT_BASELINE_MAX_STD
    assert covariance.max_cov == config.MAX_COV


def test_unreachable_legacy_height_scan_states_are_removed():
    removed_names = (
        "HEIGHT_STATE_MEASURING",
        "HEIGHT_STATE_MOVING",
        "HEIGHT_STATE_TRACK_DOWN",
        "HEIGHT_SCAN_STEP_MM",
        "HEIGHT_TRACTION_DROP_DELTA",
        "HOLD_TRACTION_WINDOW",
        "TRACK_STEP",
        "MAX_TRACK_STEPS",
        "TRACTION_RECOVER_RATIO",
    )
    for name in removed_names:
        assert not hasattr(config, name)


def test_low_speed_height_control_pauses_without_initial_height_reset():
    height_control_loop = _controller_method("height_control_loop")
    low_speed_branch = height_control_loop.body[0]

    call_names = _method_call_names(low_speed_branch)

    assert "height_pause_for_low_speed" in call_names
    assert "height_reset_search" not in call_names


def test_height_measurements_use_fresh_traction_sample_helper():
    sample_methods = (
        "height_record_pre_contact_sample",
        "height_do_hold",
        "height_do_recovery_measuring",
        "height_do_post_recovery_check",
    )
    direct_sample_lists = {
        "pre_contact_score_samples",
        "pre_contact_ekf_samples",
        "height_hold_score_samples",
        "height_hold_ekf_samples",
        "height_recovery_score_samples",
        "height_recovery_ekf_samples",
        "height_post_recovery_score_samples",
        "height_post_recovery_ekf_samples",
    }

    for method_name in sample_methods:
        method = _controller_method(method_name)
        assert "height_append_fresh_traction_sample" in _method_call_names(method)

        for call in ast.walk(method):
            if not (
                isinstance(call, ast.Call)
                and isinstance(call.func, ast.Attribute)
                and call.func.attr == "append"
            ):
                continue

            assert _self_attr_name(call.func.value) not in direct_sample_lists


def test_feedback_loop_updates_traction_sample_metadata():
    feedback_loop = _controller_method("feedback_loop")
    call_names = _method_call_names(feedback_loop)
    assert "update_traction_feedback_sample" in call_names

    controller_class = _controller_class()
    helper_names = {
        node.name
        for node in controller_class.body
        if isinstance(node, ast.FunctionDef)
    }
    assert "height_current_traction_sample" in helper_names
    assert "height_append_fresh_traction_sample" in helper_names
