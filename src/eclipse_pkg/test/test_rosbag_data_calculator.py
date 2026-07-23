import importlib.util
from pathlib import Path


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "rosbag_data_calculator.py"
)


def load_module():
    spec = importlib.util.spec_from_file_location("rosbag_data_calculator", SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Vector:
    __slots__ = ("x", "y")

    def __init__(self, x, y):
        self.x = x
        self.y = y


class Message:
    __slots__ = ("linear", "covariance", "label")

    def __init__(self):
        self.linear = Vector(0.2, -0.1)
        self.covariance = [0.01, 0.02]
        self.label = "ignored"


def test_flatten_and_resolve_numeric_fields():
    module = load_module()
    message = Message()

    fields = module.flatten_numeric_fields(message)

    assert fields == {
        "linear.x": 0.2,
        "linear.y": -0.1,
        "covariance[0]": 0.01,
        "covariance[1]": 0.02,
    }
    assert module.resolve_numeric_field(message, "linear.x") == 0.2
    assert module.resolve_numeric_field(message, "covariance[1]") == 0.02
    assert module.resolve_numeric_field(message, "missing.value") is None
    assert module.flatten_numeric_fields("12.5") == {}
    assert module.resolve_numeric_field({"value": "12.5"}, "value") is None


def test_summary_stats_reports_common_calculations():
    module = load_module()

    result = module.summary_stats([1.0, 2.0, 3.0, float("nan")])

    assert result["count"] == 3
    assert result["mean"] == 2.0
    assert result["median"] == 2.0
    assert result["std"] == 1.0
    assert result["min"] == 1.0
    assert result["max"] == 3.0
    assert result["range"] == 2.0
    assert result["rms"] == 2.160246899

    series_result = module.series_stats(
        [{"t": 0.0, "value": 1.0}, {"t": 1.0, "value": 2.0}, {"t": 2.0, "value": 3.0}]
    )
    assert series_result["duration"] == 2.0
    assert series_result["delta"] == 2.0
    assert series_result["integral"] == 4.0


def test_interpolation_condition_and_comparison_share_time_axis():
    module = load_module()
    primary = [
        {"t": 0.0, "value": 0.0},
        {"t": 1.0, "value": 1.0},
        {"t": 2.0, "value": 2.0},
    ]
    secondary = [
        {"t": 0.0, "value": 0.0},
        {"t": 2.0, "value": 4.0},
    ]
    condition = [
        {"t": 0.0, "value": 0.0},
        {"t": 1.0, "value": 1.0},
        {"t": 2.0, "value": 1.0},
    ]

    assert module.interpolate_series(secondary, [0.0, 1.0, 2.0]) == [0.0, 2.0, 4.0]
    assert module.hold_series(secondary, [0.0, 1.0, 2.0, 3.0]) == [0.0, 0.0, 4.0, 4.0]
    assert module.apply_condition(primary, condition, "gte", 1.0) == [
        {"t": 1.0, "value": 1.0, "segment": 0},
        {"t": 2.0, "value": 2.0, "segment": 0},
    ]
    assert module.apply_condition(primary, [], "gte", 1.0) == []

    comparison = module.comparison_stats(primary, secondary)
    assert comparison["count"] == 3
    assert comparison["bias"] == 1.0
    assert comparison["mae"] == 1.0
    assert comparison["rmse"] == 1.290994449
    assert comparison["correlation"] == 1.0


def test_filtered_series_stats_do_not_integrate_across_rejected_gap():
    module = load_module()
    points = [
        {"t": 0.0, "value": 1.0},
        {"t": 1.0, "value": 1.0},
        {"t": 2.0, "value": 1.0},
        {"t": 3.0, "value": 1.0},
    ]
    condition = [
        {"t": 0.0, "value": 1.0},
        {"t": 1.5, "value": 0.0},
        {"t": 2.5, "value": 1.0},
    ]

    filtered = module.apply_condition(points, condition, "gte", 1.0)
    result = module.series_stats(filtered)

    assert [point["segment"] for point in filtered] == [0, 0, 1]
    assert result["duration"] == 1.0
    assert result["integral"] == 1.0


def test_read_numeric_series_uses_bag_start_and_keeps_pre_window_condition(monkeypatch):
    module = load_module()

    class TopicType:
        def __init__(self, name):
            self.name = name
            self.type = "example/msg/Number"

    class StartingTime:
        nanoseconds = 1_000_000_000

    class Metadata:
        starting_time = StartingTime()

    class Reader:
        def __init__(self):
            self.messages = iter(
                [
                    ("/condition", {"value": 1.0}, 1_500_000_000),
                    ("/signal", {"value": 3.0}, 2_500_000_000),
                ]
            )
            self.next_message = None

        def get_metadata(self):
            return Metadata()

        def get_all_topics_and_types(self):
            return [TopicType("/condition"), TopicType("/signal")]

        def has_next(self):
            if self.next_message is not None:
                return True
            try:
                self.next_message = next(self.messages)
            except StopIteration:
                return False
            return True

        def read_next(self):
            value = self.next_message
            self.next_message = None
            return value

    monkeypatch.setattr(module, "open_reader", lambda _bag_path: Reader())
    monkeypatch.setattr(
        module,
        "import_rosbag_modules",
        lambda: (None, None, None, lambda data, _message_type: data, lambda _name: dict),
    )

    result = module.read_numeric_series(
        "/tmp/bag",
        [
            {"key": "signal_1", "topic": "/signal", "field": "value"},
            {"key": "condition", "topic": "/condition", "field": "value"},
        ],
        start=1.0,
    )

    assert result["condition"] == [{"t": 0.5, "value": 1.0}]
    assert result["signal_1"] == [{"t": 1.5, "value": 3.0}]


def test_calculate_bag_uses_condition_and_two_signal_comparison(monkeypatch):
    module = load_module()

    def fake_read(_bag_path, selections, start=None, end=None):
        assert start == 1.0
        assert end == 3.0
        assert [item["key"] for item in selections] == ["signal_1", "signal_2", "condition"]
        return {
            "signal_1": [
                {"t": 1.0, "value": 1.0},
                {"t": 2.0, "value": 2.0},
                {"t": 3.0, "value": 3.0},
            ],
            "signal_2": [
                {"t": 1.0, "value": 2.0},
                {"t": 2.0, "value": 4.0},
                {"t": 3.0, "value": 6.0},
            ],
            "condition": [
                {"t": 1.0, "value": 0.0},
                {"t": 2.0, "value": 1.0},
                {"t": 3.0, "value": 1.0},
            ],
        }

    monkeypatch.setattr(module, "read_numeric_series", fake_read)
    monkeypatch.setattr(module, "plot_data_url", lambda signals, comparison: "plot")

    result = module.calculate_bag(
        "/tmp/bag",
        [
            {"topic": "/a", "field": "value", "alias": "A"},
            {"topic": "/b", "field": "value", "alias": "B"},
        ],
        start=1.0,
        end=3.0,
        condition={"topic": "/condition", "field": "value", "operator": "gte", "value": 1.0},
    )

    assert result["signals"][0]["stats"]["count"] == 2
    assert result["signals"][0]["stats"]["mean"] == 2.5
    assert result["signals"][1]["stats"]["mean"] == 5.0
    assert result["comparison"]["count"] == 2
    assert result["comparison"]["bias"] == 2.5
    assert result["plot_image_data_url"] == "plot"


def test_calculate_bag_rejects_missing_condition_samples(monkeypatch):
    module = load_module()
    monkeypatch.setattr(
        module,
        "read_numeric_series",
        lambda *_args, **_kwargs: {
            "signal_1": [{"t": 0.0, "value": 1.0}],
            "condition": [],
        },
    )

    try:
        module.calculate_bag(
            "/tmp/bag",
            [{"topic": "/signal", "field": "value", "alias": "signal"}],
            condition={"topic": "/condition", "field": "value", "operator": "gte", "value": 1.0},
        )
    except ValueError as exc:
        assert "condition field has no numeric samples" in str(exc)
    else:
        raise AssertionError("missing condition samples should fail closed")


def test_unit_registry_converts_compatible_units_and_rejects_mismatch():
    module = load_module()

    assert module.convert_unit_value(36.0, "km/h", "m/s") == 10.0
    assert round(module.convert_unit_value(60.0, "rpm", "rad/s"), 9) == 6.283185307
    assert module.convert_unit_value(1.0, "%", "1") == 0.01

    try:
        module.convert_unit_value(1.0, "m", "s")
    except ValueError as exc:
        assert "Incompatible units" in str(exc)
    else:
        raise AssertionError("incompatible unit conversion should fail")


def test_formula_presets_apply_si_conversion_and_physics():
    module = load_module()
    points = [[{"t": 0.0, "value": 60.0}, {"t": 1.0, "value": 60.0}]]
    signals = [{"alias": "wheel", "unit": "rpm"}]

    result = module.calculate_derived_signal(
        points,
        signals,
        {
            "preset": "angular_to_linear",
            "alias": "wheel speed",
            "output_unit": "m/s",
            "constants": {"radius": 0.1},
        },
    )

    assert result["alias"] == "wheel speed"
    assert result["recipe"]["display_formula"] == "v = ω × r"
    assert result["recipe"]["dimension_verified"] is True
    assert result["stats"]["mean"] == 0.628318531
    assert result["stat_units"]["integral"] == "m/s·s"


def test_two_signal_power_and_slip_presets_align_units():
    module = load_module()
    points = [
        [{"t": 0.0, "value": 10.0}, {"t": 1.0, "value": 10.0}],
        [{"t": 0.0, "value": 60.0}, {"t": 1.0, "value": 60.0}],
    ]
    signals = [{"unit": "N*m"}, {"unit": "rpm"}]

    power = module.calculate_derived_signal(
        points,
        signals,
        {"preset": "rotational_power", "output_unit": "W"},
    )
    assert power["stats"]["mean"] == 62.831853072

    slip = module.calculate_derived_signal(
        [
            [{"t": 0.0, "value": 2.0}],
            [{"t": 0.0, "value": 5.4}],
        ],
        [{"unit": "m/s"}, {"unit": "km/h"}],
        {"preset": "slip_ratio", "output_unit": "%"},
    )
    assert slip["stats"]["mean"] == 25.0


def test_temporal_presets_keep_segments_separate():
    module = load_module()
    points = [[
        {"t": 0.0, "value": 36.0, "segment": 0},
        {"t": 10.0, "value": 36.0, "segment": 0},
        {"t": 20.0, "value": 36.0, "segment": 1},
        {"t": 25.0, "value": 36.0, "segment": 1},
    ]]

    distance = module.calculate_derived_signal(
        points,
        [{"unit": "km/h"}],
        {"preset": "integrate_speed", "output_unit": "m"},
    )

    assert [point["value"] for point in distance["_full_points"]] == [0.0, 100.0, 100.0, 150.0]
    assert distance["stats"]["max"] == 150.0
    assert distance["stats"]["delta"] == 150.0
    assert distance["stats"]["duration"] == 15.0


def test_custom_expression_is_safe_and_skips_invalid_samples():
    module = load_module()
    result = module.calculate_derived_signal(
        [
            [{"t": 0.0, "value": 2.0}, {"t": 1.0, "value": 4.0}],
            [{"t": 0.0, "value": 0.0}, {"t": 1.0, "value": 2.0}],
        ],
        [{"unit": "m/s"}, {"unit": "m/s"}],
        {
            "preset": "custom",
            "expression": "A / B + C1",
            "constants": {"C1": 1.0},
            "output_unit": "1",
        },
    )

    assert result["stats"]["count"] == 1
    assert result["stats"]["mean"] == 3.0
    assert result["skipped_sample_count"] == 1
    assert result["recipe"]["dimension_verified"] is True

    rejected = [
        "__import__('os').system('id')",
        "A.__class__",
        "A[0]",
        "(lambda: A)()",
        "[value for value in [A]]",
        "unknown(A)",
        "True",
    ]
    for expression in rejected:
        try:
            module.compile_safe_expression(expression, {"A"})
        except ValueError:
            pass
        else:
            raise AssertionError(f"unsafe expression should fail: {expression}")


def test_custom_expression_validates_dimensions_and_function_arity():
    module = load_module()
    points = [[{"t": 0.0, "value": 2.0}]]
    signals = [{"unit": "m/s"}]

    for expression, output_unit in (("A", "m"), ("A + C1", "m/s")):
        try:
            module.calculate_derived_signal(
                points,
                signals,
                {
                    "preset": "custom",
                    "expression": expression,
                    "output_unit": output_unit,
                },
            )
        except ValueError as exc:
            assert "dimension" in str(exc).lower()
        else:
            raise AssertionError(f"dimension mismatch should fail: {expression} -> {output_unit}")

    for expression in ("sqrt(A, A)", "max(A)"):
        try:
            module.compile_safe_expression(expression, {"A"})
        except ValueError as exc:
            assert "argument" in str(exc)
        else:
            raise AssertionError(f"invalid function arity should fail: {expression}")


def test_custom_expression_only_aligns_signals_it_references():
    module = load_module()
    points = [
        [{"t": 0.0, "value": 2.0}, {"t": 1.0, "value": 4.0}],
        [{"t": 10.0, "value": 100.0}, {"t": 11.0, "value": 200.0}],
    ]
    signals = [{"unit": "m/s"}, {"unit": "m/s"}]

    a_only = module.calculate_derived_signal(
        points,
        signals,
        {"preset": "custom", "expression": "A * C1", "constants": {"C1": 2}, "output_unit": "m/s"},
    )
    b_only = module.calculate_derived_signal(
        points,
        signals,
        {"preset": "custom", "expression": "B", "output_unit": "m/s"},
    )

    assert a_only["stats"]["count"] == 2
    assert a_only["stats"]["mean"] == 6.0
    assert a_only["recipe"]["input_units"] == {"A": "m/s"}
    assert b_only["stats"]["count"] == 2
    assert b_only["stats"]["mean"] == 150.0
    assert b_only["recipe"]["input_units"] == {"B": "m/s"}


def test_calculate_bag_appends_derived_signal_and_converts_comparison_unit(monkeypatch):
    module = load_module()
    monkeypatch.setattr(
        module,
        "read_numeric_series",
        lambda *_args, **_kwargs: {
            "signal_1": [{"t": 0.0, "value": 10.0}, {"t": 1.0, "value": 20.0}],
            "signal_2": [{"t": 0.0, "value": 36.0}, {"t": 1.0, "value": 72.0}],
        },
    )
    monkeypatch.setattr(module, "plot_data_url", lambda signals, comparison: "plot")

    result = module.calculate_bag(
        "/tmp/bag",
        [
            {"topic": "/a", "field": "value", "alias": "A", "unit": "m/s"},
            {"topic": "/b", "field": "value", "alias": "B", "unit": "km/h"},
        ],
        derivation={
            "preset": "custom",
            "expression": "B - A",
            "alias": "error",
            "output_unit": "m/s",
        },
    )

    assert result["comparison"]["bias"] == 0.0
    assert result["comparison"]["unit"] == "m/s"
    assert result["signals"][-1]["alias"] == "error"
    assert result["signals"][-1]["stats"]["mean"] == 0.0
    assert result["derivation"]["input_units"] == {"A": "m/s", "B": "km/h"}


def test_detect_steady_interval_excludes_stop_and_selects_longest_stable_block():
    module = load_module()
    points = [
        {"t": 0.0, "value": 0.0},
        {"t": 1.0, "value": 0.5},
        {"t": 2.0, "value": 1.0},
        {"t": 3.0, "value": 1.5},
        {"t": 4.0, "value": 2.0},
        {"t": 5.0, "value": 2.01},
        {"t": 6.0, "value": 2.0},
        {"t": 7.0, "value": 2.02},
        {"t": 8.0, "value": 2.01},
    ]

    result = module.detect_steady_interval(
        points,
        window_sec=2.0,
        slope_threshold=0.02,
        min_abs_value=0.1,
        range_threshold=0.05,
    )

    assert result["status"] == "ok"
    assert result["start_time_sec"] == 4.0
    assert result["end_time_sec"] == 8.0
    assert result["duration_sec"] == 4.0
    assert result["sample_count"] == 5


def test_detect_steady_interval_does_not_merge_condition_segments_or_time_gaps():
    module = load_module()
    points = [
        {"t": 0.0, "value": -1.0, "segment": 0},
        {"t": 1.0, "value": -1.0, "segment": 0},
        {"t": 2.0, "value": -1.0, "segment": 0},
        {"t": 20.0, "value": -2.0, "segment": 1},
        {"t": 21.0, "value": -2.0, "segment": 1},
        {"t": 22.0, "value": -2.0, "segment": 1},
        {"t": 23.0, "value": -2.0, "segment": 1},
        {"t": 24.0, "value": -2.0, "segment": 1},
    ]

    result = module.detect_steady_interval(
        points,
        window_sec=2.0,
        slope_threshold=0.0,
        min_abs_value=0.5,
        range_threshold=0.0,
    )

    assert result["segment"] == 1
    assert result["start_time_sec"] == 20.0
    assert result["end_time_sec"] == 24.0


def test_calculate_bag_auto_steady_filters_all_signals_before_comparison(monkeypatch):
    module = load_module()

    def fake_read(_bag_path, selections, start=None, end=None):
        assert [selection["key"] for selection in selections] == [
            "signal_1",
            "signal_2",
            "steady_reference",
        ]
        assert start is None and end is None
        return {
            "signal_1": [{"t": float(t), "value": float(t)} for t in range(7)],
            "signal_2": [{"t": float(t), "value": float(t * 2)} for t in range(7)],
            "steady_reference": [
                {"t": 0.0, "value": 0.0},
                {"t": 1.0, "value": 1.0},
                {"t": 2.0, "value": 2.0},
                {"t": 3.0, "value": 2.0},
                {"t": 4.0, "value": 2.0},
                {"t": 5.0, "value": 2.0},
                {"t": 6.0, "value": 1.0},
            ],
        }

    monkeypatch.setattr(module, "read_numeric_series", fake_read)
    monkeypatch.setattr(module, "plot_data_url", lambda signals, comparison: "plot")
    result = module.calculate_bag(
        "/tmp/bag",
        [
            {"topic": "/a", "field": "value", "unit": "m/s"},
            {"topic": "/b", "field": "value", "unit": "m/s"},
        ],
        steady={
            "mode": "auto",
            "reference": {"topic": "/odom", "field": "value", "unit": "m/s"},
            "window_sec": 2.0,
            "slope_threshold": 0.0,
            "min_abs_value": 0.1,
            "range_threshold": 0.0,
        },
    )

    assert result["steady_window"]["start_time_sec"] == 2.0
    assert result["steady_window"]["end_time_sec"] == 5.0
    assert result["signals"][0]["stats"]["count"] == 4
    assert result["signals"][0]["stats"]["mean"] == 3.5
    assert result["signals"][1]["stats"]["count"] == 4
    assert result["comparison"]["count"] == 4


def test_calculate_bag_manual_steady_uses_inclusive_bounds(monkeypatch):
    module = load_module()
    monkeypatch.setattr(
        module,
        "read_numeric_series",
        lambda *_args, **_kwargs: {
            "signal_1": [
                {"t": 0.0, "value": 0.0},
                {"t": 1.0, "value": 1.0},
                {"t": 2.0, "value": 2.0},
                {"t": 3.0, "value": 3.0},
            ]
        },
    )
    monkeypatch.setattr(module, "plot_data_url", lambda signals, comparison: "plot")

    result = module.calculate_bag(
        "/tmp/bag",
        [{"topic": "/a", "field": "value"}],
        steady={"mode": "manual", "start": 1.0, "end": 2.0},
    )

    assert result["signals"][0]["stats"]["count"] == 2
    assert result["signals"][0]["stats"]["mean"] == 1.5
    assert result["steady_window"]["effective_mode"] == "manual"
