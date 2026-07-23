import importlib.util
from argparse import Namespace
from pathlib import Path


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "estimate_experimental_params.py"
)


def load_module():
    spec = importlib.util.spec_from_file_location("estimate_experimental_params", SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def args(scenario="normal"):
    return Namespace(
        bag="/tmp/test_bag",
        scenario=scenario,
        start=None,
        end=None,
        topic_reference_marker="/reference/marker",
        drive_source="cmd_hold",
        min_cmd_v=0.05,
        max_abs_cmd_w=0.03,
        min_wheel_speed=0.03,
        current_window=3,
        min_slip_for_scale=0.05,
        base_cov=0.0153,
        normal_std=5.5,
        rough_quantile=0.90,
        cov_gain=5.0,
        terrain_samples=8,
        continuous_max_cov=0.5,
        baseline_alpha=0.01,
        baseline_margin=1.5,
        baseline_max_std=25.0,
        baseline_std_step_limit=2.0,
        baseline_min_cmd_v=0.05,
        baseline_max_cmd_w=0.03,
        baseline_min_wheel_speed=0.03,
        shock_std_step=3.0,
        shock_ratio=1.8,
        max_cov=99.0,
        manual_reference=None,
        manual_reference_distance_m=0.5,
        manual_reference_elapsed_sec=None,
        manual_reference_time_uncertainty_sec=0.1,
        prompt_manual_reference=False,
        steady_accel_mode="auto",
        steady_skip_sec=1.0,
        steady_stability_window_sec=1.0,
        steady_slope_threshold=0.02,
        cmd_hold_tolerance=0.01,
        steady_target_cmd_v=None,
    )


def test_imu_mode_recommends_yaw_rate_covariance_candidate():
    module = load_module()
    records = {
        "imu": [
            {
                "t": 0.0,
                "av_x": 0.0,
                "av_y": 0.0,
                "av_z": 0.0,
                "la_x": 0.0,
                "la_y": 0.0,
                "la_z": 9.8,
                "quat_norm": 1.0,
            },
            {
                "t": 1.0,
                "av_x": 0.0,
                "av_y": 0.0,
                "av_z": 0.1,
                "la_x": 0.0,
                "la_y": 0.0,
                "la_z": 9.9,
                "quat_norm": 1.0,
            },
            {
                "t": 2.0,
                "av_x": 0.0,
                "av_y": 0.0,
                "av_z": 0.2,
                "la_x": 0.0,
                "la_y": 0.0,
                "la_z": 10.0,
                "quat_norm": 1.0,
            },
        ]
    }

    result = module.estimate_imu_params(records, args("static"), [])

    yaw_cov = result["recommendations"]["imu_measurement_covariance"][
        "ekf_used_yaw_rate_covariance_z"
    ]
    assert yaw_cov["candidate"] == 0.01
    assert yaw_cov["unit"] == "rad^2/s^2"


def test_gps_mode_reports_receiver_and_velocity_covariance_candidates():
    module = load_module()
    records = {
        "gps_fix": [
            {
                "t": 0.0,
                "latitude": 37.0,
                "longitude": 127.0,
                "altitude": 0.0,
                "status": 2,
                "cov_x": 0.04,
                "cov_y": 0.04,
                "cov_z": 0.09,
            },
            {
                "t": 1.0,
                "latitude": 37.000001,
                "longitude": 127.000001,
                "altitude": 0.0,
                "status": 2,
                "cov_x": 0.06,
                "cov_y": 0.06,
                "cov_z": 0.09,
            },
        ],
        "gps_vel": [],
        "gps_velocity_odom": [
            {"t": 0.0, "gps_velocity_odom_v": 0.9, "twist_cov_x": 0.0025},
            {"t": 1.0, "gps_velocity_odom_v": 1.1, "twist_cov_x": 0.0025},
        ],
        "odom_gps": [],
    }

    result = module.estimate_gps_params(records, args("static"), [])

    rec = result["recommendations"]["gps_measurement_covariance"]
    assert rec["navsatfix_receiver_covariance_xy_median"]["candidate"] == [0.05, 0.05]
    assert rec["gps_velocity_speed_variance"]["candidate"] == 0.02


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
        "odom": [
            {"t": 1.0, "wheel_v": 0.18, "wheel_speed": 0.18},
            {"t": 11.0, "wheel_v": 0.2, "wheel_speed": 0.2},
        ],
        "ekf": [
            {"t": 1.0, "ekf_speed": 0.16},
            {"t": 11.0, "ekf_speed": 0.18},
        ],
        "gps_vel": [],
        "gps_velocity_odom": [
            {"t": 1.0, "gps_velocity_odom_speed": 0.17},
            {"t": 11.0, "gps_velocity_odom_speed": 0.19},
        ],
    }

    result = module.estimate_reference_speed_params(records, args("straight"), [])

    assert result["status"] == "ok"
    assert result["sample_counts"]["active_reference_marker"] == 2
    assert len(result["windows"]) == 1
    assert result["windows"][0]["start_label"] == "0.5m"
    assert result["windows"][0]["end_label"] == "1.0m"
    assert result["windows"][0]["reference_speed_mps"] == 0.041667


def test_odom_cov_mode_reports_base_cov_candidate_from_normal_residuals():
    module = load_module()
    drive_samples = [
        {
            "t": 0.0,
            "current_std": 4.0,
            "traction_efficiency": 0.9,
            "slip_ratio": 0.01,
            "speed_residual_sq": 0.01,
            "probe_angle": 5.0,
            "cmd_v": 0.2,
            "cmd_w": 0.0,
            "wheel_speed": 0.9,
        },
        {
            "t": 1.0,
            "current_std": 5.0,
            "traction_efficiency": 0.85,
            "slip_ratio": 0.02,
            "speed_residual_sq": 0.04,
            "probe_angle": 6.0,
            "cmd_v": 0.2,
            "cmd_w": 0.0,
            "wheel_speed": 0.9,
        },
        {
            "t": 2.0,
            "current_std": 6.0,
            "traction_efficiency": 0.8,
            "slip_ratio": 0.08,
            "speed_residual_sq": 0.09,
            "probe_angle": 7.0,
            "cmd_v": 0.2,
            "cmd_w": 0.0,
            "wheel_speed": 0.9,
        },
    ]

    result = module.estimate_odom_cov_params(
        drive_samples,
        drive_samples,
        "normal",
        args("normal"),
        [],
    )

    rec = result["recommendations"]["odom_covariance"]
    assert result["statistics"]["speed_residual_sq"]["p90"] == 0.08
    assert rec["base_cov_candidate"] == 0.08
    assert rec["base_cov_candidate_unit"] == "(m/s)^2"
    assert rec["base_cov_candidate_source"] == "speed_residual_sq_p90"
    assert rec["normal_current_std"] == 5.9
    assert rec["continuous_max_cov_candidate"] == 0.08
    assert rec["continuous_max_cov_candidate_source"] == "speed_residual_sq_p90"
    assert rec["cov_gain_candidate_low_confidence"] == 0.2988
    assert "sweep seed" in rec["cov_gain_fit_warning"]
    replay = result["current_covariance_replay"]
    assert replay["summary"]["replay_samples"] == 3
    assert replay["summary"]["mode_counts"] == {"learned_normal": 1, "normal": 2}
    assert replay["summary"]["baseline_update_reasons"] == {
        "samples_not_ready": 2,
        "updated": 1,
    }


def test_manual_reference_prompt_treats_decimal_as_elapsed_seconds():
    module = load_module()

    reference = module.parse_manual_reference_prompt("3.2", 0.5)

    assert reference["source"] == "prompt_elapsed_sec"
    assert reference["distance_m"] == 0.5
    assert reference["elapsed_sec"] == 3.2
    assert reference["speed_mps"] == 0.15625


def test_odom_cov_mode_reports_manual_stopwatch_reference_candidate():
    module = load_module()
    run_args = args("normal")
    run_args.manual_reference = {
        "source": "manual_reference_elapsed_sec",
        "distance_m": 0.5,
        "elapsed_sec": 5.0,
        "speed_mps": 0.1,
    }
    drive_samples = [
        {
            "t": 0.0,
            "current_std": 4.0,
            "traction_efficiency": 0.9,
            "slip_ratio": 0.01,
            "speed_residual_sq": 0.01,
            "probe_angle": 5.0,
            "cmd_v": 0.1,
            "cmd_w": 0.0,
            "wheel_speed": 0.1,
            "ekf_speed": 0.09,
            "gps_velocity_odom_speed": 0.095,
            "gps_vel_speed": 0.096,
            "gps_fix_status": 2,
        },
        {
            "t": 1.0,
            "current_std": 5.0,
            "traction_efficiency": 0.85,
            "slip_ratio": 0.02,
            "speed_residual_sq": 0.04,
            "probe_angle": 6.0,
            "cmd_v": 0.1,
            "cmd_w": 0.0,
            "wheel_speed": 0.12,
            "ekf_speed": 0.11,
            "gps_velocity_odom_speed": 0.097,
            "gps_vel_speed": 0.098,
            "gps_fix_status": 2,
        },
        {
            "t": 2.0,
            "current_std": 6.0,
            "traction_efficiency": 0.8,
            "slip_ratio": 0.08,
            "speed_residual_sq": 0.09,
            "probe_angle": 7.0,
            "cmd_v": 0.1,
            "cmd_w": 0.0,
            "wheel_speed": 0.08,
            "ekf_speed": 0.1,
            "gps_velocity_odom_speed": 0.093,
            "gps_vel_speed": 0.094,
            "gps_fix_status": 2,
        },
    ]

    result = module.estimate_odom_cov_params(
        drive_samples,
        drive_samples,
        "normal",
        run_args,
        [],
    )

    manual = result["manual_reference"]
    rec = result["recommendations"]["odom_covariance"]
    assert manual["reference"]["elapsed_sec"] == 5.0
    assert manual["reference"]["speed_mps"] == 0.1
    assert manual["reference_uncertainty"]["time_uncertainty_sec"] == 0.1
    assert manual["reference_uncertainty"]["reference_speed_min_mps"] == 0.098039
    assert manual["reference_uncertainty"]["reference_speed_max_mps"] == 0.102041
    assert manual["gps_fix_status_counts"] == {2: 3}
    assert manual["signals"]["wheel_odom_speed"]["median_error_mps"] == 0.0
    assert manual["signals"]["wheel_odom_speed"][
        "median_consistent_with_stopwatch_range"
    ]
    assert manual["signals"]["gps_velocity_odom_speed"]["median_error_mps"] == -0.005
    assert manual["signals"]["gps_vel_speed"]["median_error_mps"] == -0.004
    assert rec["base_cov_candidate_from_manual_reference"] == 0.0004
    assert rec["base_cov_candidate_from_manual_reference_source"] == (
        "p90((wheel_odom_speed - manual_reference_speed)^2)"
    )


def test_ekf_process_mode_prefers_gps_velocity_for_vx_even_with_markers():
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
        ],
        "odom": [
            {"t": 1.0, "x": 0.0, "y": 0.0, "yaw": 0.0, "wheel_v": 0.3, "wheel_speed": 0.3, "yaw_rate": 0.1},
            {"t": 9.0, "x": 2.0, "y": 0.0, "yaw": 0.2, "wheel_v": 0.3, "wheel_speed": 0.3, "yaw_rate": 0.1},
        ],
        "gps_velocity_odom": [
            {"t": 1.0, "gps_velocity_odom_v": 0.29},
            {"t": 9.0, "gps_velocity_odom_v": 0.29},
        ],
        "imu": [
            {"t": 1.0, "av_z": 0.08},
            {"t": 9.0, "av_z": 0.09},
        ],
        "ekf": [],
        "odom_gps": [],
    }

    result = module.estimate_ekf_process_params(records, args("straight"), [])

    vx = result["recommendations"]["process_noise_covariance"][
        "diagonal_candidates"
    ]["vx"]
    assert vx["source"] == "wheel_odom_vx_minus_gps_velocity_odom_vx"
    assert vx["candidate"] == 0.0


def test_ekf_process_mode_uses_gps_velocity_when_reference_marker_is_missing():
    module = load_module()
    records = {
        "odom": [
            {"t": 0.0, "x": 0.0, "y": 0.0, "yaw": 0.0, "wheel_v": 1.0, "wheel_speed": 1.0, "yaw_rate": 0.1},
            {"t": 1.0, "x": 1.0, "y": 0.0, "yaw": 0.1, "wheel_v": 1.1, "wheel_speed": 1.1, "yaw_rate": 0.1},
            {"t": 2.0, "x": 2.0, "y": 0.0, "yaw": 0.2, "wheel_v": 0.9, "wheel_speed": 0.9, "yaw_rate": 0.1},
        ],
        "gps_velocity_odom": [
            {"t": 0.0, "gps_velocity_odom_v": 0.8},
            {"t": 1.0, "gps_velocity_odom_v": 0.9},
            {"t": 2.0, "gps_velocity_odom_v": 0.7},
        ],
        "imu": [
            {"t": 0.0, "av_z": 0.08},
            {"t": 1.0, "av_z": 0.09},
            {"t": 2.0, "av_z": 0.1},
        ],
        "ekf": [],
        "odom_gps": [],
    }

    result = module.estimate_ekf_process_params(records, args("straight"), [])

    vx = result["recommendations"]["process_noise_covariance"][
        "diagonal_candidates"
    ]["vx"]
    assert vx["source"] == "wheel_odom_vx_minus_gps_velocity_odom_vx"
    assert vx["candidate"] is not None


def test_steady_speed_mode_selects_constant_cmd_after_skip():
    module = load_module()
    run_args = args("straight")
    run_args.manual_reference = {
        "source": "manual_reference_elapsed_sec",
        "distance_m": 0.5,
        "elapsed_sec": 2.5,
        "speed_mps": 0.2,
    }
    records = {
        "cmd_vel": [
            {"t": 0.0, "cmd_v": 0.0, "cmd_w": 0.0},
            {"t": 0.5, "cmd_v": 0.12, "cmd_w": 0.0},
            {"t": 1.0, "cmd_v": 0.2, "cmd_w": 0.0},
        ],
        "odom": [
            {
                "t": 0.5,
                "wheel_v": 0.08,
                "wheel_speed": 0.08,
                "twist_cov_x": 0.0018,
            },
            {
                "t": 1.2,
                "wheel_v": 0.12,
                "wheel_speed": 0.12,
                "twist_cov_x": 0.0018,
            },
            {
                "t": 2.0,
                "wheel_v": 0.18,
                "wheel_speed": 0.18,
                "twist_cov_x": 0.0018,
            },
            {
                "t": 3.0,
                "wheel_v": 0.19,
                "wheel_speed": 0.19,
                "twist_cov_x": 0.0018,
            },
            {
                "t": 4.0,
                "wheel_v": 0.20,
                "wheel_speed": 0.20,
                "twist_cov_x": 0.0018,
            },
        ],
        "ekf": [
            {"t": 2.0, "ekf_speed": 0.17},
            {"t": 3.0, "ekf_speed": 0.18},
            {"t": 4.0, "ekf_speed": 0.19},
        ],
        "gps_vel": [
            {"t": 2.0, "gps_speed": 0.16},
            {"t": 3.0, "gps_speed": 0.17},
            {"t": 4.0, "gps_speed": 0.18},
        ],
        "gps_velocity_odom": [
            {"t": 2.0, "gps_velocity_odom_speed": 0.175},
            {"t": 3.0, "gps_velocity_odom_speed": 0.185},
            {"t": 4.0, "gps_velocity_odom_speed": 0.195},
        ],
        "gps_fix": [
            {"t": 2.0, "status": 2},
            {"t": 3.0, "status": 2},
            {"t": 4.0, "status": 2},
        ],
        "current": [
            {"t": 2.0, "current_l": 10.0, "current_r": 12.0},
            {"t": 3.0, "current_l": 12.0, "current_r": 14.0},
            {"t": 4.0, "current_l": 14.0, "current_r": 16.0},
        ],
    }

    result = module.estimate_steady_speed_params(records, run_args, [])

    assert result["status"] == "ok"
    assert result["steady_window"]["accel_exclusion_mode"] == "auto"
    assert result["steady_window"]["target_cmd_v"] == 0.2
    assert result["steady_window"]["used_samples"] == 3
    assert result["steady_window"]["steady_detection"]["status"] == "ok"
    assert result["steady_window"]["window_start_sec"] == 2.0
    assert result["signals"]["wheel_odom_speed"]["mean"] == 0.19
    assert result["signals"]["wheel_odom_speed"]["mean_error_mps"] == -0.01
    assert result["signals"]["gps_velocity_odom_speed"]["mean"] == 0.185
    assert result["current"]["current_abs_mean"]["mean"] == 13.0
    assert result["current"]["current_std"]["mean"] == 1.138071
    assert result["gps_fix_status_counts"] == {2: 3}
