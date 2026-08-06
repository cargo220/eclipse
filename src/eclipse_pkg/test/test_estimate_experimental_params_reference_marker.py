import importlib.util
from argparse import Namespace
from pathlib import Path


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "estimate_experimental_params.py"
)


def load_module():
    spec = importlib.util.spec_from_file_location(
        "estimate_experimental_params",
        SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def args():
    return Namespace(
        bag="/tmp/test_bag",
        scenario="straight",
        start=None,
        end=None,
        topic_reference_marker="/reference/marker",
    )


def test_reference_speed_mode_builds_windows_from_manual_markers():
    module = load_module()
    records = {
        "reference_marker": [
            {
                "t": 0.0,
                "event": "line_cross",
                "label": "0.5m",
                "position_m": 0.5,
                "sequence": 1,
            },
            {
                "t": 10.0,
                "event": "line_cross",
                "label": "1.0m",
                "position_m": 1.0,
                "sequence": 2,
            },
            {
                "t": 11.0,
                "event": "undo",
                "target_sequence": 2,
                "sequence": 3,
            },
            {
                "t": 12.0,
                "event": "line_cross",
                "label": "1.0m",
                "position_m": 1.0,
                "sequence": 4,
            },
        ],
        "cmd_vel": [{"t": 0.0, "cmd_v": 0.2}],
        "odom": [{"t": 1.0, "wheel_v": 0.18, "wheel_speed": 0.18}],
        "ekf": [{"t": 1.0, "ekf_speed": 0.16}],
        "gps_vel": [],
        "gps_velocity_odom": [{"t": 1.0, "gps_velocity_odom_speed": 0.17}],
    }

    result = module.estimate_reference_speed_params(records, args(), [])

    assert result["status"] == "ok"
    assert result["sample_counts"]["active_reference_marker"] == 2
    assert result["windows"][0]["start_label"] == "0.5m"
    assert result["windows"][0]["end_label"] == "1.0m"
    assert result["windows"][0]["reference_speed_mps"] == 0.041667


def test_cli_exposes_reference_marker_mode():
    module = load_module()

    parsed = module.parse_args(
        ["--bag", "/tmp/test_bag", "--mode", "reference_speed"]
    )
    topics = module.mode_topics(parsed.mode, parsed)

    assert module.MODES == (
        "odom_cov",
        "probe",
        "height",
        "heading",
        "imu",
        "gps",
        "reference_speed",
        "all",
    )
    assert "reference_speed" in module.MODES
    assert topics["reference_marker"] == "/reference/marker"
