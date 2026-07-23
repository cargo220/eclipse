import ast
from pathlib import Path


GAMEPAD_DRIVE_SOURCE = (
    Path(__file__).resolve().parents[1] / "eclipse_pkg" / "gamepad_drive.py"
)


def _gamepad_source_tree():
    return ast.parse(GAMEPAD_DRIVE_SOURCE.read_text())


def _gamepad_init_method():
    tree = _gamepad_source_tree()
    gamepad_class = next(
        node
        for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "GamepadDriveNode"
    )
    return next(
        node
        for node in gamepad_class.body
        if isinstance(node, ast.FunctionDef) and node.name == "__init__"
    )


def _param_default(function_name, parameter_name):
    for call in ast.walk(_gamepad_init_method()):
        if not isinstance(call, ast.Call):
            continue
        if isinstance(call.func, ast.Name) and call.func.id == function_name:
            name_index = 1
            default_index = 2
        elif isinstance(call.func, ast.Attribute) and call.func.attr == function_name:
            name_index = 0
            default_index = 1
        else:
            continue
        if len(call.args) <= default_index:
            continue
        name_arg = call.args[name_index]
        if isinstance(name_arg, ast.Constant) and name_arg.value == parameter_name:
            return ast.literal_eval(call.args[default_index])

    raise AssertionError(f"default for {parameter_name!r} was not found")


def test_gamepad_defaults_match_confirmed_tars_mapping():
    assert _param_default("int_param", "axis_steer") == 3
    assert _param_default("int_param", "axis_brake") == 4
    assert _param_default("int_param", "axis_accel") == 5
    assert _param_default("int_param", "button_stop") == 0
    assert _param_default("int_param", "button_deadman") == 9
    assert _param_default("int_param", "button_speed_mode") == 7
    assert _param_default("int_param", "button_speed_down") == 2
    assert _param_default("int_param", "button_speed_up") == 1
    assert _param_default("int_param", "button_speed_reset") == 3
    assert _param_default("float_param", "trigger_idle_value") == 0.0
    assert _param_default("float_param", "trigger_pressed_value") == -1.0
    assert _param_default("float_param", "button_linear_step") == 0.02
    assert _param_default("_float_list_param", "max_linear_speeds") == [0.2245]
    assert _param_default("str_param", "height_step_topic") == "/drive/height_step_mm"
    assert _param_default("str_param", "reference_marker_topic") == "/reference/marker"
    assert (
        _param_default("str_param", "reference_marker_position_topic")
        == "/reference/marker_position_m"
    )
    assert (
        _param_default("str_param", "reference_marker_sequence_topic")
        == "/reference/marker_sequence"
    )
    assert (
        _param_default("str_param", "reference_marker_event_code_topic")
        == "/reference/marker_event_code"
    )
    assert (
        _param_default("str_param", "reference_segment_distance_topic")
        == "/reference/segment_distance_m"
    )
    assert (
        _param_default("str_param", "reference_segment_elapsed_topic")
        == "/reference/segment_elapsed_sec"
    )
    assert (
        _param_default("str_param", "reference_segment_speed_topic")
        == "/reference/segment_speed_mps"
    )
    assert (
        _param_default("str_param", "reference_segment_speed_valid_topic")
        == "/reference/segment_speed_valid"
    )
    assert _param_default("int_param", "axis_height_step") == 7
    assert _param_default("float_param", "height_axis_deadband") == 0.5
    assert _param_default("float_param", "height_axis_up_value") == 1.0
    assert _param_default("float_param", "height_step_mm") == 5.0
    assert _param_default("int_param", "button_reference_marker") == 5
    assert _param_default("float_param", "reference_marker_start_m") == 0.5
    assert _param_default("float_param", "reference_marker_step_m") == 0.5
    assert _param_default("int_param", "reference_marker_count") == 8


def test_gamepad_logger_calls_do_not_use_printf_args():
    tree = _gamepad_source_tree()
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call):
            continue
        if not isinstance(call.func, ast.Attribute):
            continue
        if call.func.attr not in {"debug", "info", "warning", "warn", "error"}:
            continue
        if len(call.args) <= 1:
            continue
        raise AssertionError(
            "rclpy logger calls must format the message before calling logger"
        )
