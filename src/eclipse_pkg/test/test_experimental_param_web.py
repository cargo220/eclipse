import importlib.util
from pathlib import Path


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "experimental_param_web.py"
)


def load_module():
    spec = importlib.util.spec_from_file_location("experimental_param_web", SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_detect_elapsed_candidates_from_float_named_directories(tmp_path):
    module = load_module()
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    (tmp_path / "3.59").mkdir()
    (tmp_path / "notes").mkdir()

    candidates = module.detect_elapsed_candidates(tmp_path)

    assert candidates == [{"name": "3.59", "elapsed_sec": 3.59}]
    assert module.auto_elapsed_sec(tmp_path) == 3.59


def test_validate_db3_requires_sibling_metadata(tmp_path):
    module = load_module()
    db3_path = tmp_path / "only.db3"
    db3_path.write_bytes(b"sqlite")

    normalized, info = module.validate_bag_path(db3_path)

    assert normalized is None
    assert "metadata.yaml" in info["error"]


def test_validate_db3_normalizes_to_parent_when_metadata_exists(tmp_path):
    module = load_module()
    db3_path = tmp_path / "bag_0.db3"
    db3_path.write_bytes(b"sqlite")
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")

    normalized, info = module.validate_bag_path(db3_path)

    assert normalized == tmp_path
    assert info["input_kind"] == "db3_with_metadata"


def test_extract_cards_reads_recommendations_and_manual_reference():
    module = load_module()
    result = {
        "manual_reference": {
            "reference": {"speed_mps": 0.278552},
            "recommendations": {
                "base_cov_candidate_from_manual_reference": 0.0018,
                "wheel_odom_median_error_mps": 0.015,
                "ekf_median_error_mps": -0.002,
            },
        },
        "recommendations": {
            "odom_covariance": {
                "normal_current_std": 95.0,
                "continuous_max_cov_candidate": 0.5,
                "cov_gain_candidate_low_confidence": 0.01,
            }
        },
    }

    cards = {item["key"]: item["value"] for item in module.extract_cards(result)}

    assert cards["manual_reference_speed_mps"] == 0.278552
    assert cards["base_cov_candidate_from_manual_reference"] == 0.0018
    assert cards["normal_current_std"] == 95.0
    assert cards["continuous_max_cov_candidate"] == 0.5
    assert cards["cov_gain_candidate_low_confidence"] == 0.01
    assert cards["wheel_odom_median_error_mps"] == 0.015
    assert cards["ekf_median_error_mps"] == -0.002


def test_extract_cards_keeps_missing_odom_cov_recommendations_visible():
    module = load_module()
    result = {
        "metadata": {"mode": "odom_cov", "used_drive_samples": 0},
        "manual_reference": {
            "status": "insufficient_drive_samples",
            "reference": {"speed_mps": 0.294985},
            "used_drive_samples": 0,
            "recommendations": {
                "base_cov_candidate_from_manual_reference": None,
                "wheel_odom_median_error_mps": None,
                "ekf_median_error_mps": None,
            },
        },
        "recommendations": {
            "odom_covariance": {
                "normal_current_std": None,
                "continuous_max_cov_candidate": None,
                "cov_gain_candidate_low_confidence": None,
            }
        },
    }

    cards = {item["key"]: item["value"] for item in module.extract_cards(result)}

    assert cards["manual_reference_status"] == "insufficient_drive_samples"
    assert cards["manual_reference_used_drive_samples"] == 0
    assert cards["manual_reference_speed_mps"] == 0.294985
    assert cards["base_cov_candidate_from_manual_reference"] == "값 없음"
    assert cards["normal_current_std"] == "값 없음"
    assert cards["wheel_odom_median_error_mps"] == "값 없음"


def test_extract_cards_reads_steady_speed_summary():
    module = load_module()
    result = {
        "metadata": {"mode": "steady_speed"},
        "status": "ok",
        "steady_window": {
            "target_cmd_v": 0.2,
            "used_samples": 30,
            "window_duration_sec": 3.0,
        },
        "manual_reference": {
            "reference": {"speed_mps": 0.2},
        },
        "signals": {
            "wheel_odom_speed": {"mean": 0.19, "mean_error_mps": -0.01},
            "gps_velocity_odom_speed": {"mean": 0.185},
            "gps_vel_speed": {"mean": 0.18},
            "ekf_speed": {"mean": 0.188},
        },
        "current": {
            "current_abs_mean": {"mean": 12.5},
            "current_std": {"mean": 1.25},
        },
    }

    cards = {item["key"]: item["value"] for item in module.extract_cards(result)}

    assert cards["steady_status"] == "ok"
    assert cards["target_cmd_v"] == 0.2
    assert cards["used_steady_samples"] == 30
    assert cards["stopwatch_speed"] == 0.2
    assert cards["wheel_odom_mean"] == 0.19
    assert cards["wheel_odom_mean_error"] == -0.01
    assert cards["gps_velocity_odom_mean"] == 0.185
    assert cards["current_abs_mean"] == 12.5
    assert cards["current_std_mean"] == 1.25
    assert "gps_vel_mean" not in cards


def test_build_estimator_command_includes_steady_speed_options(tmp_path):
    module = load_module()

    command = module.build_estimator_shell_command(
        tmp_path,
        "steady_speed",
        "straight",
        0.5,
        elapsed_sec=2.5,
        start=0.0,
        end=5.0,
        steady_accel_mode="auto",
        steady_skip_sec=1.2,
        steady_stability_window_sec=0.8,
        steady_slope_threshold=0.015,
        cmd_hold_tolerance=0.02,
        steady_target_cmd_v=0.24,
        output_yaml=tmp_path / "out.yaml",
        output_plot=tmp_path / "out.png",
    )

    assert "--mode steady_speed" in command
    assert "--steady-accel-mode auto" in command
    assert "--steady-skip-sec 1.2" in command
    assert "--steady-stability-window-sec 0.8" in command
    assert "--steady-slope-threshold 0.015" in command
    assert "--cmd-hold-tolerance 0.02" in command
    assert "--steady-target-cmd-v 0.24" in command
    assert "--output-plot" in command


def test_index_html_supports_click_to_zoom_plot():
    module = load_module()

    assert 'id="plot_modal"' in module.INDEX_HTML
    assert 'id="plot_zoom"' in module.INDEX_HTML
    assert "openPlotModal(dataUrl)" in module.INDEX_HTML
    assert 'event.key === "Escape"' in module.INDEX_HTML


def test_batch_helpers_aggregate_mean_and_std():
    module = load_module()

    rows = [
        {"ok": True, "wheel_odom_mean": 0.17, "ekf_mean": 0.18, "current_abs_mean": 10.0},
        {"ok": True, "wheel_odom_mean": 0.19, "ekf_mean": 0.20, "current_abs_mean": 14.0},
        {"ok": False, "wheel_odom_mean": 99.0, "ekf_mean": 99.0, "current_abs_mean": 99.0},
    ]

    aggregate = module.aggregate_batch_rows(rows)

    assert aggregate["wheel_odom_mean"]["count"] == 2
    assert aggregate["wheel_odom_mean"]["mean"] == 0.18
    assert aggregate["wheel_odom_mean"]["std"] == 0.014142
    assert aggregate["ekf_mean"]["mean"] == 0.19
    assert aggregate["current_abs_mean"]["mean"] == 12.0


def test_run_batch_estimator_aggregates_selected_bags(tmp_path, monkeypatch):
    module = load_module()
    bag_a = tmp_path / "rosbag2_a"
    bag_b = tmp_path / "rosbag2_b"
    bag_a.mkdir()
    bag_b.mkdir()
    (bag_a / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    (bag_b / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    (bag_a / "2.0").mkdir()
    calls = []

    def fake_run_estimator(request):
        calls.append(request)
        value = 0.17 if request["bag_path"] == str(bag_a) else 0.19
        result = {
            "metadata": {"mode": "steady_speed", "bag": request["bag_path"]},
            "status": "ok",
            "steady_window": {
                "target_cmd_v": 0.2,
                "used_samples": 10,
                "window_start_sec": 1.0,
                "window_duration_sec": 3.0,
            },
            "manual_reference": {
                "reference": {"speed_mps": 0.5 / float(request["elapsed_sec"])},
            },
            "signals": {
                "cmd_vel_abs": {"mean": 0.2},
                "wheel_odom_speed": {"mean": value, "mean_error_mps": value - 0.2},
                "gps_velocity_odom_speed": {"mean": value + 0.01, "mean_error_mps": value - 0.19},
                "ekf_speed": {"mean": value + 0.02, "mean_error_mps": value - 0.18},
            },
            "current": {
                "current_l": {"mean": 10.0 if request["bag_path"] == str(bag_a) else 12.0},
                "current_r": {"mean": 11.0 if request["bag_path"] == str(bag_a) else 13.0},
                "current_abs_mean": {"mean": 10.5 if request["bag_path"] == str(bag_a) else 12.5},
                "current_std": {"mean": 1.0 if request["bag_path"] == str(bag_a) else 1.4},
            },
        }
        return {
            "ok": True,
            "bag": {"normalized_bag_path": request["bag_path"]},
            "result": result,
        }, 200

    monkeypatch.setattr(module, "run_estimator", fake_run_estimator)
    monkeypatch.setattr(module, "batch_plot_image_data_url", lambda rows, aggregate: "plot")

    payload, status = module.run_batch_estimator(
        {
            "bag_paths": [str(bag_a), str(bag_b)],
            "mode": "steady_speed",
            "scenario": "straight",
            "distance_m": "0.5",
            "elapsed_sec": "2.5",
            "steady_accel_mode": "auto",
            "steady_skip_sec": "1.0",
            "steady_stability_window_sec": "1.0",
            "steady_slope_threshold": "0.02",
            "cmd_hold_tolerance": "0.01",
        }
    )

    assert status == 200
    assert payload["ok"] is True
    assert payload["result"]["summary"]["ok_bags"] == 2
    assert payload["result"]["aggregate"]["wheel_odom_mean"]["mean"] == 0.18
    assert payload["result"]["aggregate"]["current_abs_mean"]["mean"] == 11.5
    assert payload["result"]["bags"][0]["current_abs_mean"] == 10.5
    assert payload["result"]["bags"][0]["elapsed_source"] == "folder_name"
    assert payload["result"]["bags"][1]["elapsed_source"] == "common_request"
    assert calls[0]["include_plot"] is False
    assert calls[0]["elapsed_sec"] == 2.0
    assert calls[1]["elapsed_sec"] == 2.5


def test_index_html_supports_batch_mode():
    module = load_module()

    assert 'id="analysis_kind"' in module.INDEX_HTML
    assert 'value="batch"' in module.INDEX_HTML
    assert "/api/analyze-batch" in module.INDEX_HTML
    assert 'class="bag-check"' in module.INDEX_HTML


def test_run_bag_schema_uses_validated_bag(tmp_path, monkeypatch):
    module = load_module()
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    expected = {
        "topics": [
            {"topic": "/odom", "type": "nav_msgs/msg/Odometry", "fields": ["twist.twist.linear.x"]}
        ],
        "topic_count": 1,
    }
    monkeypatch.setattr(module, "discover_bag_schema", lambda bag_path: expected)

    payload, status = module.run_bag_schema(str(tmp_path))

    assert status == 200
    assert payload["ok"] is True
    assert payload["schema"] == expected


def test_run_data_calculator_returns_cards_and_plot(tmp_path, monkeypatch):
    module = load_module()
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")

    def fake_calculate(
        bag_path,
        signals,
        start=None,
        end=None,
        condition=None,
        derivation=None,
        steady=None,
    ):
        assert bag_path == tmp_path
        assert start == 1.0
        assert end == 4.0
        assert signals[0]["topic"] == "/odom"
        assert condition is None
        assert derivation is None
        assert steady is None
        return {
            "status": "ok",
            "bag_path": str(bag_path),
            "window": {"start": start, "end": end},
            "condition": None,
            "signals": [
                {
                    "key": "signal_1",
                    "alias": "wheel",
                    "field": "twist.twist.linear.x",
                    "stats": {"mean": 0.2, "median": 0.2, "std": 0.01, "min": 0.18, "max": 0.22, "count": 30},
                    "points": [],
                }
            ],
            "comparison": None,
            "plot_image_data_url": "data:image/png;base64,plot",
        }

    monkeypatch.setattr(module, "calculate_bag", fake_calculate)

    payload, status = module.run_data_calculator(
        {
            "bag_path": str(tmp_path),
            "start": "1.0",
            "end": "4.0",
            "signals": [{"topic": "/odom", "field": "twist.twist.linear.x", "alias": "wheel"}],
        }
    )

    assert status == 200
    assert payload["ok"] is True
    assert payload["plot_image_data_url"] == "data:image/png;base64,plot"
    assert payload["cards"][0]["label"] == "wheel 평균"
    assert "plot_image_data_url" not in payload["result"]


def test_run_data_calculator_passes_derivation_and_prioritizes_derived_cards(tmp_path, monkeypatch):
    module = load_module()
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")

    def fake_calculate(_bag_path, _signals, **kwargs):
        assert kwargs["derivation"]["preset"] == "convert"
        return {
            "signals": [
                {
                    "key": "signal_1",
                    "alias": "speed raw",
                    "unit": "km/h",
                    "stats": {"mean": 36.0, "std": 0.0, "median": 36.0, "count": 2},
                },
                {
                    "key": "derived",
                    "kind": "derived",
                    "alias": "speed SI",
                    "unit": "m/s",
                    "stats": {"mean": 10.0, "std": 0.0, "count": 2},
                    "skipped_sample_count": 0,
                },
            ],
            "comparison": None,
            "plot_image_data_url": None,
        }

    monkeypatch.setattr(module, "calculate_bag", fake_calculate)
    payload, status = module.run_data_calculator(
        {
            "bag_path": str(tmp_path),
            "signals": [{"topic": "/speed", "field": "value", "unit": "km/h"}],
            "derivation": {"preset": "convert", "output_unit": "m/s"},
        }
    )

    assert status == 200
    assert payload["cards"][0] == {
        "key": "derived_mean",
        "label": "speed SI 평균",
        "value": 10.0,
        "unit": "m/s",
    }


def test_index_html_supports_data_calculator_and_result_hierarchy():
    module = load_module()

    assert 'value="calculator"' in module.INDEX_HTML
    assert "/api/bag-schema" in module.INDEX_HTML
    assert "/api/calculator-metadata" in module.INDEX_HTML
    assert "/api/calculate" in module.INDEX_HTML
    assert 'id="calc_unit_a"' in module.INDEX_HTML
    assert 'id="calc_formula_preset"' in module.INDEX_HTML
    assert 'id="calc_formula_preview"' in module.INDEX_HTML
    assert 'id="calc_output_unit"' in module.INDEX_HTML
    assert 'id="calc_steady_mode"' in module.INDEX_HTML
    assert 'id="calc_steady_topic"' in module.INDEX_HTML
    assert 'id="calc_steady_manual_fields"' in module.INDEX_HTML
    assert 'id="calculator_table"' in module.INDEX_HTML
    assert 'id="empty_state"' in module.INDEX_HTML
    assert "prefers-color-scheme: dark" in module.INDEX_HTML


def test_calculator_metadata_exposes_units_and_safe_formula_capabilities():
    module = load_module()

    metadata = module.calculator_metadata()
    units = {unit["symbol"]: unit for unit in metadata["units"]}
    formulas = {formula["id"]: formula for formula in metadata["formulas"]}

    assert units["km/h"]["dimension"] == "speed"
    assert units["rpm"]["dimension"] == "angular_speed"
    assert formulas["angular_to_linear"]["output_dimension"] == "speed"
    assert formulas["rotational_power"]["required_signals"] == 2
    assert formulas["rotational_power"]["ui_available"] is False
    assert formulas["force_from_torque"]["ui_available"] is False
    assert metadata["custom_expression"]["functions"] == ["abs", "max", "min", "sqrt"]


def test_run_data_calculator_normalizes_auto_steady_and_returns_detection_cards(tmp_path, monkeypatch):
    module = load_module()
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")

    def fake_calculate(_bag_path, _signals, **kwargs):
        steady = kwargs["steady"]
        assert steady == {
            "mode": "auto",
            "reference": {
                "topic": "/odom",
                "field": "twist.twist.linear.x",
                "alias": "정속 기준 속도",
                "unit": "m/s",
            },
            "window_sec": 1.5,
            "slope_threshold": 0.03,
            "min_abs_value": 0.02,
            "range_threshold": 0.06,
        }
        return {
            "signals": [
                {
                    "key": "signal_1",
                    "alias": "current",
                    "unit": "A",
                    "stats": {"mean": 2.0, "std": 0.1, "median": 2.0, "count": 20},
                }
            ],
            "steady_window": {
                "status": "ok",
                "effective_mode": "auto",
                "start_time_sec": 3.0,
                "end_time_sec": 8.0,
                "duration_sec": 5.0,
                "slope": 0.002,
                "reference": {"unit": "m/s"},
            },
            "comparison": None,
            "plot_image_data_url": None,
        }

    monkeypatch.setattr(module, "calculate_bag", fake_calculate)
    payload, status = module.run_data_calculator(
        {
            "bag_path": str(tmp_path),
            "signals": [{"topic": "/current", "field": "data", "unit": "A"}],
            "steady": {
                "mode": "auto",
                "reference": {
                    "topic": "/odom",
                    "field": "twist.twist.linear.x",
                    "unit": "m/s",
                },
                "window_sec": "1.5",
                "slope_threshold": "0.03",
                "min_abs_value": "0.02",
                "range_threshold": "0.06",
            },
        }
    )

    assert status == 200
    steady_cards = {card["key"]: card for card in payload["cards"]}
    assert steady_cards["steady_interval"]["value"] == "3.0 - 8.0"
    assert steady_cards["steady_duration"]["value"] == 5.0
    assert steady_cards["steady_slope"]["unit"] == "m/s²"


def test_run_data_calculator_rejects_incomplete_manual_steady(tmp_path):
    module = load_module()
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")

    payload, status = module.run_data_calculator(
        {
            "bag_path": str(tmp_path),
            "signals": [{"topic": "/a", "field": "value"}],
            "steady": {"mode": "manual", "start": "1.0", "end": ""},
        }
    )

    assert status == 400
    assert "requires start and end" in payload["error"]
