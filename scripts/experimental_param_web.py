#!/usr/bin/env python3
"""Local web UI for TARS experimental parameter estimation."""

from __future__ import annotations

import argparse
import base64
import html
import io
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from rosbag_data_calculator import calculator_metadata, calculate_bag, discover_bag_schema


ESTIMATOR_SCRIPT = PROJECT_ROOT / "scripts" / "estimate_experimental_params.py"
REDESIGNED_HTML_PATH = PROJECT_ROOT / "scripts" / "experimental_param_web.html"
DEFAULT_PYTHONPATH = PROJECT_ROOT / "src" / "eclipse_pkg"
DEFAULT_DISTANCE_M = 0.5
VALID_MODES = {
    "odom_cov",
    "gps",
    "reference_speed",
    "steady_speed",
    "imu",
    "ekf_process",
    "probe",
    "all",
    "height",
    "heading",
}
VALID_SCENARIOS = {"normal", "mud", "slip", "straight", "static", "hard", "soft", "contact"}


def json_response(handler, status, payload):
    body = json.dumps(payload, ensure_ascii=False, indent=2).encode("utf-8")
    handler.send_response(status)
    handler.send_header("Content-Type", "application/json; charset=utf-8")
    handler.send_header("Content-Length", str(len(body)))
    handler.end_headers()
    handler.wfile.write(body)


def html_response(handler, body):
    data = body.encode("utf-8")
    handler.send_response(200)
    handler.send_header("Content-Type", "text/html; charset=utf-8")
    handler.send_header("Content-Length", str(len(data)))
    handler.end_headers()
    handler.wfile.write(data)


def parse_positive_float(value):
    try:
        parsed = float(str(value).strip())
    except (TypeError, ValueError):
        return None
    if not math.isfinite(parsed) or parsed <= 0.0:
        return None
    return parsed


def parse_finite_float(value):
    try:
        parsed = float(str(value).strip())
    except (TypeError, ValueError):
        return None
    if not math.isfinite(parsed):
        return None
    return parsed


def parse_nonnegative_float(value):
    try:
        parsed = float(str(value).strip())
    except (TypeError, ValueError):
        return None
    if not math.isfinite(parsed) or parsed < 0.0:
        return None
    return parsed


def detect_elapsed_candidates(bag_path):
    path = Path(str(bag_path)).expanduser()
    if path.is_file():
        path = path.parent
    if not path.exists() or not path.is_dir():
        return []

    candidates = []
    for child in sorted(path.iterdir(), key=lambda item: item.name):
        if not child.is_dir():
            continue
        value = parse_positive_float(child.name)
        if value is not None:
            candidates.append({"name": child.name, "elapsed_sec": value})
    return candidates


def auto_elapsed_sec(bag_path):
    candidates = detect_elapsed_candidates(bag_path)
    if len(candidates) == 1:
        return candidates[0]["elapsed_sec"]
    return None


def validate_bag_path(raw_path):
    if not raw_path:
        return None, {"error": "bag_path is required"}

    path = Path(str(raw_path)).expanduser()
    if not path.exists():
        return None, {"error": f"bag_path does not exist: {path}"}

    if path.is_dir():
        metadata = path / "metadata.yaml"
        if not metadata.exists():
            return None, {
                "error": "rosbag directory must contain metadata.yaml",
                "bag_path": str(path),
            }
        return path, {"normalized_bag_path": str(path), "input_kind": "rosbag_directory"}

    if path.is_file() and path.suffix == ".db3":
        metadata = path.parent / "metadata.yaml"
        if not metadata.exists():
            return None, {
                "error": ".db3 input requires a sibling metadata.yaml file",
                "bag_path": str(path),
            }
        return path.parent, {
            "normalized_bag_path": str(path.parent),
            "input_kind": "db3_with_metadata",
            "db3_path": str(path),
        }

    return None, {
        "error": "bag_path must be a rosbag directory or a .db3 file",
        "bag_path": str(path),
    }


def recursive_find(data, key):
    if isinstance(data, dict):
        if key in data:
            return data[key]
        for value in data.values():
            found = recursive_find(value, key)
            if found is not None:
                return found
    elif isinstance(data, list):
        for value in data:
            found = recursive_find(value, key)
            if found is not None:
                return found
    return None


def nested_get(data, path):
    current = data
    for item in path:
        if not isinstance(current, dict) or item not in current:
            return None
        current = current[item]
    return current


def compact_value(value):
    if value is None:
        return None
    if isinstance(value, float):
        return round(value, 6)
    if isinstance(value, dict):
        if "candidate" in value:
            return value["candidate"]
        return value
    return value


def add_card(cards, key, label, value, unit="", include_missing=False):
    compact = compact_value(value)
    if compact is None:
        if not include_missing:
            return
        compact = "값 없음"
    cards.append({"key": key, "label": label, "value": compact, "unit": unit})


def finite_numbers(values):
    numbers = []
    for value in values:
        try:
            parsed = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(parsed):
            numbers.append(parsed)
    return numbers


def mean_std(values):
    clean = finite_numbers(values)
    if not clean:
        return {"count": 0, "mean": None, "std": None, "min": None, "max": None}
    mean_value = sum(clean) / len(clean)
    if len(clean) > 1:
        variance = sum((value - mean_value) ** 2 for value in clean) / (len(clean) - 1)
        std_value = math.sqrt(max(variance, 0.0))
    else:
        std_value = 0.0
    return {
        "count": len(clean),
        "mean": round(mean_value, 6),
        "std": round(std_value, 6),
        "min": round(min(clean), 6),
        "max": round(max(clean), 6),
    }


def finite_or_nan(value):
    parsed = parse_finite_float(value)
    return parsed if parsed is not None else float("nan")


def extract_cards(result):
    cards = []
    mode = nested_get(result, ["metadata", "mode"])
    if mode == "steady_speed":
        steady = nested_get(result, ["steady_window"]) or {}
        manual = nested_get(result, ["manual_reference", "reference"]) or {}
        signals = nested_get(result, ["signals"]) or {}
        add_card(cards, "steady_status", "steady 상태", result.get("status"))
        add_card(cards, "accel_exclusion_mode", "가속 제외 방식", steady.get("accel_exclusion_mode"))
        add_card(cards, "steady_start_sec", "steady 시작 시간", steady.get("window_start_sec"), "sec")
        add_card(cards, "target_cmd_v", "target cmd_vel", steady.get("target_cmd_v"), "m/s")
        add_card(cards, "used_steady_samples", "steady sample", steady.get("used_samples"), "samples")
        add_card(cards, "window_duration_sec", "steady window", steady.get("window_duration_sec"), "sec")
        add_card(cards, "stopwatch_speed", "스톱워치 속도", manual.get("speed_mps"), "m/s")
        add_card(
            cards,
            "wheel_odom_mean",
            "wheel odom 평균",
            nested_get(signals, ["wheel_odom_speed", "mean"]),
            "m/s",
            include_missing=True,
        )
        add_card(
            cards,
            "wheel_odom_mean_error",
            "wheel odom 평균 오차",
            nested_get(signals, ["wheel_odom_speed", "mean_error_mps"]),
            "m/s",
            include_missing=True,
        )
        add_card(
            cards,
            "gps_velocity_odom_mean",
            "GPS 평균",
            nested_get(signals, ["gps_velocity_odom_speed", "mean"]),
            "m/s",
            include_missing=True,
        )
        add_card(
            cards,
            "ekf_mean",
            "EKF 평균",
            nested_get(signals, ["ekf_speed", "mean"]),
            "m/s",
            include_missing=True,
        )
        current = nested_get(result, ["current"]) or {}
        add_card(
            cards,
            "current_abs_mean",
            "전류 abs 평균",
            nested_get(current, ["current_abs_mean", "mean"]),
            "raw",
            include_missing=True,
        )
        add_card(
            cards,
            "current_std_mean",
            "전류 std 평균",
            nested_get(current, ["current_std", "mean"]),
            "raw std",
            include_missing=True,
        )
        return cards

    include_odom_missing = mode == "odom_cov"
    odom_rec = nested_get(result, ["recommendations", "odom_covariance"]) or {}
    manual_rec = nested_get(result, ["manual_reference", "recommendations"]) or {}

    add_card(
        cards,
        "manual_reference_status",
        "manual reference 상태",
        nested_get(result, ["manual_reference", "status"]),
    )
    add_card(
        cards,
        "manual_reference_used_drive_samples",
        "manual reference drive sample",
        nested_get(result, ["manual_reference", "used_drive_samples"]),
        "samples",
    )
    add_card(
        cards,
        "manual_reference_speed_mps",
        "실제 속도",
        nested_get(result, ["manual_reference", "reference", "speed_mps"]),
        "m/s",
    )
    add_card(
        cards,
        "base_cov_candidate_from_manual_reference",
        "BASE_COV 후보",
        manual_rec.get(
            "base_cov_candidate_from_manual_reference",
            odom_rec.get("base_cov_candidate_from_manual_reference"),
        ),
        "(m/s)^2",
        include_missing=include_odom_missing,
    )
    add_card(
        cards,
        "normal_current_std",
        "NORMAL_STD 후보",
        odom_rec.get("normal_current_std"),
        "raw current std",
        include_missing=include_odom_missing,
    )
    add_card(
        cards,
        "gps_velocity_speed_variance",
        "GPS speed variance 후보",
        recursive_find(result, "gps_velocity_speed_variance"),
        "(m/s)^2",
    )
    add_card(
        cards,
        "continuous_max_cov_candidate",
        "CONTINUOUS_TERRAIN_MAX_COV 후보",
        odom_rec.get("continuous_max_cov_candidate"),
        "(m/s)^2",
        include_missing=include_odom_missing,
    )
    add_card(
        cards,
        "cov_gain_candidate_low_confidence",
        "COV_GAIN 후보",
        odom_rec.get("cov_gain_candidate_low_confidence"),
        "(m/s)^2/current_std^2",
        include_missing=include_odom_missing,
    )
    add_card(
        cards,
        "wheel_odom_median_error_mps",
        "wheel odom 중앙 오차",
        manual_rec.get("wheel_odom_median_error_mps"),
        "m/s",
        include_missing=include_odom_missing,
    )
    add_card(
        cards,
        "ekf_median_error_mps",
        "EKF 중앙 오차",
        manual_rec.get("ekf_median_error_mps"),
        "m/s",
        include_missing=include_odom_missing,
    )
    return cards


def extract_batch_cards(result):
    cards = []
    aggregate = result.get("aggregate", {})
    summary = result.get("summary", {})
    add_card(cards, "batch_status", "batch 상태", result.get("status"))
    add_card(cards, "batch_total_bags", "전체 bag", summary.get("total_bags"), "bags")
    add_card(cards, "batch_ok_bags", "성공 bag", summary.get("ok_bags"), "bags")
    add_card(cards, "batch_failed_bags", "실패 bag", summary.get("failed_bags"), "bags")
    for key, label in (
        ("stopwatch_speed", "스톱워치 평균"),
        ("cmd_vel_mean", "cmd_vel 평균"),
        ("wheel_odom_mean", "wheel odom 평균"),
        ("gps_velocity_odom_mean", "GPS 평균"),
        ("ekf_mean", "EKF 평균"),
        ("wheel_odom_mean_error", "wheel odom 오차 평균"),
        ("gps_velocity_odom_mean_error", "GPS 오차 평균"),
        ("ekf_mean_error", "EKF 오차 평균"),
        ("current_abs_mean", "전류 abs 평균"),
        ("current_l_mean", "왼쪽 전류 평균"),
        ("current_r_mean", "오른쪽 전류 평균"),
        ("current_std_mean", "전류 std 평균"),
    ):
        item = aggregate.get(key, {})
        unit = "raw" if key.startswith("current") else "m/s"
        add_card(cards, f"batch_{key}", label, item.get("mean"), unit, include_missing=True)
        if item.get("count", 0) > 1 and key in {
            "wheel_odom_mean",
            "gps_velocity_odom_mean",
            "ekf_mean",
            "current_abs_mean",
            "current_std_mean",
        }:
            add_card(cards, f"batch_{key}_std", f"{label} 표준편차", item.get("std"), unit)
    return cards


def extract_calculator_cards(result):
    cards = []
    signals = result.get("signals", [])
    source_signals = [signal for signal in signals if signal.get("kind") != "derived"]
    derived_signals = [signal for signal in signals if signal.get("kind") == "derived"]
    for signal in derived_signals:
        stats_result = signal.get("stats", {})
        alias = signal.get("alias") or "계산 결과"
        unit = signal.get("unit", "")
        if nested_get(signal, ["recipe", "preset"]) == "integrate_speed":
            add_card(cards, "derived_delta", f"{alias} 누적값", stats_result.get("delta"), unit, include_missing=True)
            add_card(cards, "derived_max", f"{alias} 최댓값", stats_result.get("max"), unit, include_missing=True)
            add_card(cards, "derived_count", f"{alias} 계산 표본", stats_result.get("count"), "samples", include_missing=True)
        else:
            add_card(cards, "derived_mean", f"{alias} 평균", stats_result.get("mean"), unit, include_missing=True)
            add_card(cards, "derived_std", f"{alias} 표준편차", stats_result.get("std"), unit, include_missing=True)
            add_card(cards, "derived_delta", f"{alias} 변화량", stats_result.get("delta"), unit, include_missing=True)
        add_card(
            cards,
            "derived_skipped",
            f"{alias} 제외 표본",
            signal.get("skipped_sample_count", 0),
            "samples",
            include_missing=True,
        )

    steady = result.get("steady_window") or {}
    if steady.get("status") == "ok":
        mode_label = "자동" if steady.get("effective_mode") == "auto" else "직접"
        start_value = steady.get("start_time_sec")
        end_value = steady.get("end_time_sec")
        add_card(
            cards,
            "steady_interval",
            f"{mode_label} 정속구간",
            f"{compact_value(start_value)} - {compact_value(end_value)}",
            "bag sec",
            include_missing=True,
        )
        add_card(
            cards,
            "steady_duration",
            "정속구간 길이",
            steady.get("duration_sec"),
            "s",
            include_missing=True,
        )
        if steady.get("slope") is not None:
            reference_unit = nested_get(steady, ["reference", "unit"]) or "value"
            slope_unit = "m/s²" if reference_unit == "m/s" else f"{reference_unit}/s"
            add_card(
                cards,
                "steady_slope",
                "정속구간 기울기",
                steady.get("slope"),
                slope_unit,
            )

    comparing = len(source_signals) == 2
    for signal in source_signals:
        stats_result = signal.get("stats", {})
        alias = signal.get("alias") or signal.get("field") or signal.get("key")
        key_prefix = signal.get("key", "signal")
        unit = signal.get("unit", "")
        add_card(cards, f"{key_prefix}_mean", f"{alias} 평균", stats_result.get("mean"), unit, include_missing=True)
        add_card(cards, f"{key_prefix}_std", f"{alias} 표준편차", stats_result.get("std"), unit, include_missing=True)
        if not comparing:
            add_card(cards, f"{key_prefix}_median", f"{alias} 중앙값", stats_result.get("median"), unit, include_missing=True)
            add_card(cards, f"{key_prefix}_count", f"{alias} 표본 수", stats_result.get("count"), "samples", include_missing=True)

    comparison = result.get("comparison") or {}
    if comparison:
        unit = comparison.get("unit", "")
        add_card(cards, "comparison_bias", "B - A 평균", comparison.get("bias"), unit, include_missing=True)
        add_card(cards, "comparison_mae", "평균 절대 오차", comparison.get("mae"), unit, include_missing=True)
        add_card(cards, "comparison_rmse", "RMSE", comparison.get("rmse"), unit, include_missing=True)
        add_card(cards, "comparison_correlation", "상관계수", comparison.get("correlation"), include_missing=True)
    return cards


def missing_topics(result):
    found = recursive_find(result, "missing_topics")
    if isinstance(found, list):
        return found
    return []


def yaml_load(path):
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required because the existing estimator writes YAML") from exc

    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def build_estimator_shell_command(
    bag_path,
    mode,
    scenario,
    distance_m,
    elapsed_sec=None,
    start=None,
    end=None,
    steady_accel_mode=None,
    steady_skip_sec=None,
    steady_stability_window_sec=None,
    steady_slope_threshold=None,
    cmd_hold_tolerance=None,
    steady_target_cmd_v=None,
    output_yaml=None,
    output_plot=None,
):
    args = [
        "python3",
        str(ESTIMATOR_SCRIPT),
        "--bag",
        str(bag_path),
        "--mode",
        mode,
        "--scenario",
        scenario,
        "--manual-reference-distance-m",
        str(distance_m),
    ]
    if elapsed_sec is not None:
        args.extend(["--manual-reference-elapsed-sec", str(elapsed_sec)])
    if start is not None:
        args.extend(["--start", str(start)])
    if end is not None:
        args.extend(["--end", str(end)])
    if steady_accel_mode is not None:
        args.extend(["--steady-accel-mode", str(steady_accel_mode)])
    if steady_skip_sec is not None:
        args.extend(["--steady-skip-sec", str(steady_skip_sec)])
    if steady_stability_window_sec is not None:
        args.extend(["--steady-stability-window-sec", str(steady_stability_window_sec)])
    if steady_slope_threshold is not None:
        args.extend(["--steady-slope-threshold", str(steady_slope_threshold)])
    if cmd_hold_tolerance is not None:
        args.extend(["--cmd-hold-tolerance", str(cmd_hold_tolerance)])
    if steady_target_cmd_v is not None:
        args.extend(["--steady-target-cmd-v", str(steady_target_cmd_v)])
    if output_yaml is not None:
        args.extend(["--output-yaml", str(output_yaml)])
    if output_plot is not None:
        args.extend(["--output-plot", str(output_plot)])

    command = " ".join(shlex.quote(item) for item in args)
    return (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(PROJECT_ROOT / 'install' / 'setup.bash'))} && "
        f"PYTHONPATH={shlex.quote(str(DEFAULT_PYTHONPATH))}:$PYTHONPATH "
        f"{command}"
    )


def steady_result_row(result, bag_info, elapsed_sec, elapsed_source):
    signals = nested_get(result, ["signals"]) or {}
    current = nested_get(result, ["current"]) or {}
    return {
        "ok": True,
        "name": Path(str(nested_get(result, ["metadata", "bag"]) or bag_info.get("normalized_bag_path"))).name,
        "bag_path": bag_info.get("normalized_bag_path"),
        "elapsed_sec": elapsed_sec,
        "elapsed_source": elapsed_source,
        "status": result.get("status"),
        "target_cmd_v": nested_get(result, ["steady_window", "target_cmd_v"]),
        "used_samples": nested_get(result, ["steady_window", "used_samples"]),
        "window_start_sec": nested_get(result, ["steady_window", "window_start_sec"]),
        "window_duration_sec": nested_get(result, ["steady_window", "window_duration_sec"]),
        "stopwatch_speed": nested_get(result, ["manual_reference", "reference", "speed_mps"]),
        "cmd_vel_mean": nested_get(signals, ["cmd_vel_abs", "mean"]),
        "wheel_odom_mean": nested_get(signals, ["wheel_odom_speed", "mean"]),
        "gps_velocity_odom_mean": nested_get(signals, ["gps_velocity_odom_speed", "mean"]),
        "ekf_mean": nested_get(signals, ["ekf_speed", "mean"]),
        "wheel_odom_mean_error": nested_get(signals, ["wheel_odom_speed", "mean_error_mps"]),
        "gps_velocity_odom_mean_error": nested_get(
            signals,
            ["gps_velocity_odom_speed", "mean_error_mps"],
        ),
        "ekf_mean_error": nested_get(signals, ["ekf_speed", "mean_error_mps"]),
        "current_l_mean": nested_get(current, ["current_l", "mean"]),
        "current_r_mean": nested_get(current, ["current_r", "mean"]),
        "current_abs_mean": nested_get(current, ["current_abs_mean", "mean"]),
        "current_signed_mean": nested_get(current, ["current_signed_mean", "mean"]),
        "current_std_mean": nested_get(current, ["current_std", "mean"]),
    }


def aggregate_batch_rows(rows):
    signal_keys = (
        "stopwatch_speed",
        "cmd_vel_mean",
        "wheel_odom_mean",
        "gps_velocity_odom_mean",
        "ekf_mean",
        "wheel_odom_mean_error",
        "gps_velocity_odom_mean_error",
        "ekf_mean_error",
        "current_l_mean",
        "current_r_mean",
        "current_abs_mean",
        "current_signed_mean",
        "current_std_mean",
    )
    return {
        key: mean_std(row.get(key) for row in rows if row.get("ok"))
        for key in signal_keys
    }


def batch_plot_image_data_url(rows, aggregate):
    ok_rows = [row for row in rows if row.get("ok")]
    if not ok_rows:
        return None
    plot_signals = (
        ("stopwatch_speed", "stopwatch", "#111111"),
        ("cmd_vel_mean", "cmd_vel", "#4c78a8"),
        ("wheel_odom_mean", "wheel_odom", "#f58518"),
        ("gps_velocity_odom_mean", "gps", "#e45756"),
        ("ekf_mean", "ekf", "#54a24b"),
    )
    current_signals = (
        ("current_abs_mean", "current abs", "#b279a2"),
        ("current_std_mean", "current std", "#9d755d"),
    )
    has_current = any(
        math.isfinite(finite_or_nan(row.get(key)))
        for row in ok_rows
        for key, _, _ in current_signals
    )
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None

    labels = [row["name"] for row in ok_rows]
    x_values = list(range(len(ok_rows)))
    width = min(0.16, 0.78 / len(plot_signals))
    fig_width = max(10.0, min(18.0, 1.5 * len(ok_rows) + 5.0))
    if has_current:
        fig, (speed_ax, current_ax) = plt.subplots(
            2,
            1,
            figsize=(fig_width, 8.4),
            gridspec_kw={"height_ratios": [2.2, 1.2]},
        )
    else:
        fig, speed_ax = plt.subplots(figsize=(fig_width, 6.2))
        current_ax = None
    for index, (key, label, color) in enumerate(plot_signals):
        offset = (index - (len(plot_signals) - 1) / 2.0) * width
        values = [finite_or_nan(row.get(key)) for row in ok_rows]
        speed_ax.bar(
            [x_value + offset for x_value in x_values],
            values,
            width=width,
            label=label,
            color=color,
            alpha=0.82,
        )
        mean_value = nested_get(aggregate, [key, "mean"])
        if math.isfinite(finite_or_nan(mean_value)):
            speed_ax.axhline(
                mean_value,
                color=color,
                linestyle="--",
                linewidth=1.0,
                alpha=0.55,
            )

    speed_ax.set_title("Mean speed comparison across selected rosbags")
    speed_ax.set_ylabel("mean speed (m/s)")
    speed_ax.set_xticks(x_values)
    speed_ax.set_xticklabels([] if current_ax is not None else labels, rotation=25, ha="right")
    speed_ax.grid(True, axis="y", alpha=0.3)
    speed_ax.legend(loc="best", ncol=min(5, len(plot_signals)))

    if current_ax is not None:
        current_width = min(0.28, 0.78 / len(current_signals))
        for index, (key, label, color) in enumerate(current_signals):
            offset = (index - (len(current_signals) - 1) / 2.0) * current_width
            values = [finite_or_nan(row.get(key)) for row in ok_rows]
            current_ax.bar(
                [x_value + offset for x_value in x_values],
                values,
                width=current_width,
                label=label,
                color=color,
                alpha=0.82,
            )
            mean_value = nested_get(aggregate, [key, "mean"])
            if math.isfinite(finite_or_nan(mean_value)):
                current_ax.axhline(
                    mean_value,
                    color=color,
                    linestyle="--",
                    linewidth=1.0,
                    alpha=0.55,
                )
        current_ax.set_title("Mean current over selected steady windows")
        current_ax.set_ylabel("current (raw)")
        current_ax.set_xticks(x_values)
        current_ax.set_xticklabels(labels, rotation=25, ha="right")
        current_ax.grid(True, axis="y", alpha=0.3)
        current_ax.legend(loc="best", ncol=min(2, len(current_signals)))
    fig.tight_layout()
    stream = io.BytesIO()
    fig.savefig(stream, format="png", dpi=140)
    plt.close(fig)
    encoded = base64.b64encode(stream.getvalue()).decode("ascii")
    return f"data:image/png;base64,{encoded}"


def run_estimator(request):
    mode = request.get("mode", "odom_cov")
    scenario = request.get("scenario", "normal")
    if mode not in VALID_MODES:
        return {"ok": False, "error": f"unsupported mode: {mode}"}, 400
    if scenario not in VALID_SCENARIOS:
        return {"ok": False, "error": f"unsupported scenario: {scenario}"}, 400

    normalized_bag, bag_info = validate_bag_path(request.get("bag_path"))
    if normalized_bag is None:
        return {"ok": False, **bag_info}, 400

    distance_m = parse_positive_float(request.get("distance_m", DEFAULT_DISTANCE_M))
    if distance_m is None:
        return {"ok": False, "error": "distance_m must be a positive number"}, 400

    elapsed_sec = parse_positive_float(request.get("elapsed_sec"))
    elapsed_source = "request"
    if elapsed_sec is None and request.get("auto_detect_elapsed", True):
        elapsed_sec = auto_elapsed_sec(normalized_bag)
        elapsed_source = "folder_name" if elapsed_sec is not None else "none"

    start = request.get("start")
    end = request.get("end")
    start = None if start in (None, "") else parse_nonnegative_float(start)
    end = None if end in (None, "") else parse_nonnegative_float(end)
    steady_accel_mode = request.get("steady_accel_mode", "auto")
    if steady_accel_mode not in ("auto", "manual"):
        return {"ok": False, "error": "steady_accel_mode must be auto or manual"}, 400
    steady_skip_sec = parse_nonnegative_float(request.get("steady_skip_sec", 1.0))
    if steady_skip_sec is None:
        return {"ok": False, "error": "steady_skip_sec must be >= 0"}, 400
    steady_stability_window_sec = parse_positive_float(
        request.get("steady_stability_window_sec", 1.0)
    )
    if steady_stability_window_sec is None:
        return {"ok": False, "error": "steady_stability_window_sec must be > 0"}, 400
    steady_slope_threshold = parse_positive_float(
        request.get("steady_slope_threshold", 0.02)
    )
    if steady_slope_threshold is None:
        return {"ok": False, "error": "steady_slope_threshold must be > 0"}, 400
    cmd_hold_tolerance = parse_positive_float(request.get("cmd_hold_tolerance", 0.01))
    if cmd_hold_tolerance is None:
        return {"ok": False, "error": "cmd_hold_tolerance must be > 0"}, 400
    steady_target_cmd_v = request.get("steady_target_cmd_v")
    steady_target_cmd_v = (
        None
        if steady_target_cmd_v in (None, "")
        else parse_finite_float(steady_target_cmd_v)
    )

    with tempfile.NamedTemporaryFile(prefix="tars-param-", suffix=".yaml", delete=False) as tmp:
        output_yaml = Path(tmp.name)
    output_plot = None
    if mode == "steady_speed" and request.get("include_plot", True):
        with tempfile.NamedTemporaryFile(prefix="tars-steady-", suffix=".png", delete=False) as tmp:
            output_plot = Path(tmp.name)

    shell_command = build_estimator_shell_command(
        normalized_bag,
        mode,
        scenario,
        distance_m,
        elapsed_sec=elapsed_sec,
        start=start,
        end=end,
        steady_accel_mode=steady_accel_mode,
        steady_skip_sec=steady_skip_sec,
        steady_stability_window_sec=steady_stability_window_sec,
        steady_slope_threshold=steady_slope_threshold,
        cmd_hold_tolerance=cmd_hold_tolerance,
        steady_target_cmd_v=steady_target_cmd_v,
        output_yaml=output_yaml,
        output_plot=output_plot,
    )
    try:
        completed = subprocess.run(
            ["bash", "-lc", shell_command],
            cwd=str(PROJECT_ROOT),
            text=True,
            capture_output=True,
            timeout=float(request.get("timeout_sec", 120.0)),
            check=False,
        )
        if completed.returncode != 0:
            return {
                "ok": False,
                "error": "estimator failed",
                "returncode": completed.returncode,
                "stdout": completed.stdout,
                "stderr": completed.stderr,
                "command": shell_command,
            }, 500
        result = yaml_load(output_yaml)
        plot_image_data_url = None
        if output_plot is not None and output_plot.exists() and output_plot.stat().st_size > 0:
            encoded = base64.b64encode(output_plot.read_bytes()).decode("ascii")
            plot_image_data_url = f"data:image/png;base64,{encoded}"
    finally:
        try:
            output_yaml.unlink()
        except FileNotFoundError:
            pass
        if output_plot is not None:
            try:
                output_plot.unlink()
            except FileNotFoundError:
                pass

    response = {
        "ok": True,
        "bag": {
            **bag_info,
            "elapsed_candidates": detect_elapsed_candidates(normalized_bag),
            "elapsed_sec": elapsed_sec,
            "elapsed_source": elapsed_source,
            "distance_m": distance_m,
        },
        "mode": mode,
        "scenario": scenario,
        "cards": extract_cards(result),
        "missing_topics": missing_topics(result),
        "plot_image_data_url": plot_image_data_url,
        "result": result,
        "stdout": completed.stdout,
        "stderr": completed.stderr,
    }
    return response, 200


def run_batch_estimator(request):
    mode = request.get("mode", "steady_speed")
    if mode != "steady_speed":
        return {"ok": False, "error": "batch analysis currently supports steady_speed only"}, 400

    bag_paths = request.get("bag_paths", [])
    if not isinstance(bag_paths, list):
        return {"ok": False, "error": "bag_paths must be a list"}, 400
    bag_paths = [str(path).strip() for path in bag_paths if str(path).strip()]
    if not bag_paths:
        return {"ok": False, "error": "select at least one rosbag for batch analysis"}, 400

    common_elapsed_sec = parse_positive_float(request.get("elapsed_sec"))
    rows = []
    raw_results = []
    for raw_path in bag_paths:
        normalized_bag, bag_info = validate_bag_path(raw_path)
        if normalized_bag is None:
            rows.append(
                {
                    "ok": False,
                    "name": Path(raw_path).name,
                    "bag_path": raw_path,
                    "error": bag_info.get("error", "invalid bag"),
                }
            )
            continue

        elapsed_sec = auto_elapsed_sec(normalized_bag)
        elapsed_source = "folder_name" if elapsed_sec is not None else "none"
        if elapsed_sec is None and common_elapsed_sec is not None:
            elapsed_sec = common_elapsed_sec
            elapsed_source = "common_request"

        single_request = dict(request)
        single_request.update(
            {
                "bag_path": str(normalized_bag),
                "mode": "steady_speed",
                "elapsed_sec": elapsed_sec if elapsed_sec is not None else "",
                "auto_detect_elapsed": False,
                "include_plot": False,
            }
        )
        payload, status = run_estimator(single_request)
        if status != 200 or not payload.get("ok"):
            rows.append(
                {
                    "ok": False,
                    "name": normalized_bag.name,
                    "bag_path": str(normalized_bag),
                    "elapsed_sec": elapsed_sec,
                    "elapsed_source": elapsed_source,
                    "error": payload.get("error", "estimator failed"),
                    "returncode": payload.get("returncode"),
                    "stderr": payload.get("stderr"),
                }
            )
            raw_results.append(payload)
            continue

        row = steady_result_row(
            payload["result"],
            payload["bag"],
            elapsed_sec,
            elapsed_source,
        )
        rows.append(row)
        raw_results.append(payload["result"])

    aggregate = aggregate_batch_rows(rows)
    ok_bags = sum(1 for row in rows if row.get("ok"))
    failed_bags = len(rows) - ok_bags
    result = {
        "metadata": {
            "mode": "steady_speed_batch",
            "scenario": request.get("scenario", "normal"),
            "distance_m": parse_positive_float(request.get("distance_m", DEFAULT_DISTANCE_M)),
        },
        "status": "ok" if ok_bags else "failed",
        "summary": {
            "total_bags": len(rows),
            "ok_bags": ok_bags,
            "failed_bags": failed_bags,
        },
        "aggregate": aggregate,
        "bags": rows,
    }
    plot_image_data_url = batch_plot_image_data_url(rows, aggregate)
    return {
        "ok": ok_bags > 0,
        "mode": "steady_speed_batch",
        "scenario": request.get("scenario", "normal"),
        "cards": extract_batch_cards(result),
        "plot_image_data_url": plot_image_data_url,
        "result": result,
        "raw_results": raw_results,
    }, 200 if ok_bags else 500


def run_bag_schema(raw_path):
    normalized_bag, bag_info = validate_bag_path(raw_path)
    if normalized_bag is None:
        return {"ok": False, **bag_info}, 400
    try:
        schema = discover_bag_schema(normalized_bag)
    except (RuntimeError, ValueError) as exc:
        return {"ok": False, "error": str(exc)}, 500
    return {
        "ok": True,
        "bag": bag_info,
        "schema": schema,
    }, 200


def run_data_calculator(request):
    normalized_bag, bag_info = validate_bag_path(request.get("bag_path"))
    if normalized_bag is None:
        return {"ok": False, **bag_info}, 400

    start = request.get("start")
    end = request.get("end")
    start = None if start in (None, "") else parse_nonnegative_float(start)
    end = None if end in (None, "") else parse_nonnegative_float(end)
    if request.get("start") not in (None, "") and start is None:
        return {"ok": False, "error": "start must be a finite number >= 0"}, 400
    if request.get("end") not in (None, "") and end is None:
        return {"ok": False, "error": "end must be a finite number >= 0"}, 400
    if start is not None and end is not None and end <= start:
        return {"ok": False, "error": "end must be greater than start"}, 400

    signals = request.get("signals")
    if not isinstance(signals, list):
        return {"ok": False, "error": "signals must be a list"}, 400
    condition = request.get("condition")
    if condition in (None, "", {}):
        condition = None
    elif not isinstance(condition, dict):
        return {"ok": False, "error": "condition must be an object"}, 400
    derivation = request.get("derivation")
    if derivation in (None, "", {}):
        derivation = None
    elif not isinstance(derivation, dict):
        return {"ok": False, "error": "derivation must be an object"}, 400
    steady = request.get("steady")
    if steady in (None, "", {}):
        steady = None
    elif not isinstance(steady, dict):
        return {"ok": False, "error": "steady must be an object"}, 400
    else:
        mode = str(steady.get("mode", "auto")).strip() or "auto"
        if mode not in {"auto", "manual"}:
            return {"ok": False, "error": "steady mode must be auto or manual"}, 400
        if mode == "manual":
            steady_start = parse_nonnegative_float(steady.get("start"))
            steady_end = parse_nonnegative_float(steady.get("end"))
            if steady_start is None or steady_end is None:
                return {
                    "ok": False,
                    "error": "manual steady mode requires start and end values >= 0",
                }, 400
            if steady_end <= steady_start:
                return {"ok": False, "error": "manual steady end must be greater than start"}, 400
            steady = {"mode": "manual", "start": steady_start, "end": steady_end}
        else:
            reference = steady.get("reference") or {}
            if not isinstance(reference, dict):
                return {"ok": False, "error": "steady reference must be an object"}, 400
            if not str(reference.get("topic", "")).strip() or not str(reference.get("field", "")).strip():
                return {
                    "ok": False,
                    "error": "auto steady mode requires a reference topic and field",
                }, 400
            window_sec = parse_positive_float(steady.get("window_sec", 1.0))
            slope_threshold = parse_nonnegative_float(steady.get("slope_threshold", 0.02))
            min_abs_value = parse_nonnegative_float(steady.get("min_abs_value", 0.01))
            range_threshold = parse_nonnegative_float(steady.get("range_threshold", 0.05))
            if None in (window_sec, slope_threshold, min_abs_value, range_threshold):
                return {
                    "ok": False,
                    "error": "auto steady thresholds must be finite nonnegative numbers and window_sec must be > 0",
                }, 400
            steady = {
                "mode": "auto",
                "reference": {
                    "topic": str(reference["topic"]).strip(),
                    "field": str(reference["field"]).strip(),
                    "alias": str(reference.get("alias", "정속 기준 속도")).strip(),
                    "unit": str(reference.get("unit", "m/s")).strip() or "m/s",
                },
                "window_sec": window_sec,
                "slope_threshold": slope_threshold,
                "min_abs_value": min_abs_value,
                "range_threshold": range_threshold,
            }

    try:
        result = calculate_bag(
            normalized_bag,
            signals,
            start=start,
            end=end,
            condition=condition,
            derivation=derivation,
            steady=steady,
        )
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 400
    except RuntimeError as exc:
        return {"ok": False, "error": str(exc)}, 500

    plot_image_data_url = result.get("plot_image_data_url")
    result_without_plot = dict(result)
    result_without_plot.pop("plot_image_data_url", None)
    return {
        "ok": True,
        "mode": "data_calculator",
        "bag": bag_info,
        "cards": extract_calculator_cards(result),
        "plot_image_data_url": plot_image_data_url,
        "result": result_without_plot,
    }, 200


def sample_rosbags(limit=20):
    items = []
    for path in sorted(PROJECT_ROOT.glob("rosbag2_*"))[-limit:]:
        if not path.is_dir() or not (path / "metadata.yaml").exists():
            continue
        items.append(
            {
                "path": str(path),
                "name": path.name,
                "elapsed_candidates": detect_elapsed_candidates(path),
            }
        )
    return items


LEGACY_INDEX_HTML = r"""<!doctype html>
<html lang="ko">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>TARS rosbag Parameter Analyzer</title>
  <style>
    :root { color-scheme: light; --line: #d6dde7; --ink: #17202a; --muted: #5d6b7a; --panel: #f7f9fc; --accent: #1264a3; }
    * { box-sizing: border-box; }
    body { margin: 0; font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif; color: var(--ink); background: #ffffff; }
    header { padding: 18px 24px; border-bottom: 1px solid var(--line); background: #f3f6fa; }
    h1 { margin: 0 0 6px; font-size: 22px; font-weight: 750; letter-spacing: 0; }
    main { display: grid; grid-template-columns: minmax(300px, 420px) 1fr; gap: 18px; padding: 18px 24px 28px; }
    section { min-width: 0; }
    .panel { border: 1px solid var(--line); border-radius: 8px; background: var(--panel); padding: 14px; }
    .field { margin-bottom: 12px; }
    label { display: block; font-size: 13px; font-weight: 700; margin-bottom: 5px; }
    input, select, button, textarea { width: 100%; font: inherit; border: 1px solid #b9c3cf; border-radius: 6px; padding: 9px 10px; background: #fff; }
    button { background: var(--accent); color: #fff; border-color: var(--accent); cursor: pointer; font-weight: 700; }
    button.secondary { background: #fff; color: var(--accent); }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
    .hint, .status { color: var(--muted); font-size: 13px; line-height: 1.45; }
    .cards { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 12px; }
    .card { border: 1px solid var(--line); border-radius: 8px; padding: 12px; background: #fff; min-height: 96px; }
    .card .label { color: var(--muted); font-size: 13px; margin-bottom: 8px; }
    .card .value { font-size: 22px; font-weight: 780; overflow-wrap: anywhere; }
    .card .unit { color: var(--muted); font-size: 12px; margin-top: 4px; }
    .samples { display: grid; gap: 6px; margin: 10px 0; }
    .sample { border: 1px solid var(--line); border-radius: 6px; padding: 8px; background: #fff; cursor: pointer; font-size: 12px; overflow-wrap: anywhere; }
    .sample-head { display: grid; grid-template-columns: auto 1fr; gap: 8px; align-items: start; }
    .sample input { width: auto; margin-top: 2px; }
    .batch-only { display: none; }
    body.batch-mode .batch-only { display: block; }
    .batch-table { margin: 14px 0; overflow: auto; }
    .batch-table table { width: 100%; border-collapse: collapse; background: #fff; border: 1px solid var(--line); border-radius: 8px; }
    .batch-table th, .batch-table td { padding: 8px 10px; border-bottom: 1px solid var(--line); text-align: right; white-space: nowrap; }
    .batch-table th:first-child, .batch-table td:first-child { text-align: left; }
    .batch-table tr:last-child td { border-bottom: 0; }
    pre { overflow: auto; background: #0f1720; color: #e6edf3; padding: 12px; border-radius: 8px; max-height: 420px; }
    .plot { margin: 14px 0; border: 1px solid var(--line); border-radius: 8px; background: #fff; padding: 10px; }
    .plot button { display: block; width: 100%; border: 0; background: transparent; color: inherit; padding: 0; cursor: zoom-in; }
    .plot button:focus-visible { outline: 3px solid var(--accent); outline-offset: 3px; }
    .plot img { display: block; width: 100%; height: auto; }
    .plot-modal { position: fixed; inset: 0; z-index: 50; display: grid; place-items: center; padding: 24px; background: rgba(10, 16, 24, 0.82); }
    .plot-modal[hidden] { display: none; }
    .plot-modal-inner { position: relative; width: min(96vw, 1500px); max-height: 94vh; }
    .plot-modal img { display: block; width: 100%; max-height: 90vh; object-fit: contain; border-radius: 8px; background: #fff; }
    .plot-modal-close { position: absolute; top: 8px; right: 8px; width: auto; padding: 8px 12px; background: #fff; color: var(--ink); border-color: #fff; box-shadow: 0 1px 8px rgba(0, 0, 0, 0.25); }
    details { margin-top: 14px; }
    .error { border: 1px solid #e58b8b; background: #fff5f5; color: #7c1f1f; padding: 10px; border-radius: 8px; white-space: pre-wrap; }
    @media (max-width: 880px) { main { grid-template-columns: 1fr; padding: 12px; } }
  </style>
</head>
<body>
  <header>
    <h1>TARS rosbag Parameter Analyzer</h1>
    <div class="hint">기존 <code>estimate_experimental_params.py</code>를 실행해 추천값만 보기 쉽게 정리합니다.</div>
  </header>
  <main>
    <section class="panel">
      <div class="field">
        <label for="analysis_kind">분석 방식</label>
        <select id="analysis_kind">
          <option value="single" selected>단일 rosbag 분석</option>
          <option value="batch">여러 rosbag 평균</option>
        </select>
      </div>
      <div class="field">
        <label for="bag_select">최근 rosbag 선택</label>
        <select id="bag_select">
          <option value="">불러오는 중...</option>
        </select>
      </div>
      <div class="field">
        <label for="bag_path">rosbag 폴더 또는 .db3 경로</label>
        <input id="bag_path" value="/home/lee/eclipse-v3/rosbag2_2026_07_06-22_41_14">
      </div>
      <div class="grid">
        <div class="field">
          <label for="mode">분석 모드</label>
          <select id="mode">
            <option value="steady_speed" selected>직진 속도 비교</option>
            <option value="odom_cov">전류/odom 공분산</option>
            <option value="gps">GPS 분산</option>
            <option value="reference_speed">수동 마커 속도</option>
            <option value="imu">IMU 분산</option>
            <option value="ekf_process">EKF process 분석</option>
            <option value="probe">탐침 각도</option>
            <option value="all">전체 분석</option>
          </select>
        </div>
        <div class="field">
          <label for="scenario">시나리오</label>
          <select id="scenario">
            <option value="normal">일반 주행</option>
            <option value="mud">진흙</option>
            <option value="slip">슬립</option>
            <option value="straight">직진</option>
            <option value="static">정지</option>
            <option value="hard">단단한 지면</option>
            <option value="soft">무른 지면</option>
            <option value="contact">탐침 접촉</option>
          </select>
        </div>
      </div>
      <div class="grid">
        <div class="field">
          <label for="distance_m">측정 거리(m)</label>
          <input id="distance_m" type="number" min="0.001" step="0.01" value="0.5">
        </div>
        <div class="field">
          <label for="elapsed_sec">스톱워치 시간(초)</label>
          <select id="elapsed_select">
            <option value="">직접 입력 또는 자동 감지</option>
          </select>
          <input id="elapsed_sec" type="number" min="0.001" step="0.01" placeholder="폴더명에서 자동 감지">
        </div>
      </div>
      <div class="grid">
        <div class="field">
          <label for="start">시작 시간(초)</label>
          <input id="start" type="number" min="0" step="0.1" placeholder="선택 사항">
        </div>
        <div class="field">
          <label for="end">끝 시간(초)</label>
          <input id="end" type="number" min="0" step="0.1" placeholder="선택 사항">
        </div>
      </div>
      <div class="grid">
        <div class="field">
          <label for="steady_accel_mode">가속 제외 방식</label>
          <select id="steady_accel_mode">
            <option value="auto" selected>자동 감지</option>
            <option value="manual">직접 초 지정</option>
          </select>
        </div>
        <div class="field">
          <label for="steady_skip_sec">가속 제외 시간(초)</label>
          <input id="steady_skip_sec" type="number" min="0" step="0.1" value="1.0">
        </div>
      </div>
      <div class="grid">
        <div class="field">
          <label for="steady_stability_window_sec">안정 판단 시간(초)</label>
          <input id="steady_stability_window_sec" type="number" min="0.1" step="0.1" value="1.0">
        </div>
        <div class="field">
          <label for="steady_slope_threshold">속도 변화율 기준</label>
          <input id="steady_slope_threshold" type="number" min="0.001" step="0.001" value="0.02">
        </div>
      </div>
      <div class="grid">
        <div class="field">
          <label for="cmd_hold_tolerance">cmd 허용 오차</label>
          <input id="cmd_hold_tolerance" type="number" min="0.001" step="0.001" value="0.01">
        </div>
      </div>
      <div class="field">
        <label for="steady_target_cmd_v">목표 cmd_vel(m/s)</label>
        <input id="steady_target_cmd_v" type="number" step="0.01" placeholder="자동으로 가장 긴 cmd_vel 선택">
      </div>
      <div class="grid">
        <button id="detect" class="secondary" type="button">초 자동 감지</button>
        <button id="run" type="button">분석 실행</button>
      </div>
      <p class="status" id="status">대기 중</p>
      <p class="status batch-only" id="batch_status">체크한 rosbag만 평균 분석에 사용됩니다.</p>
      <h3>최근 rosbag</h3>
      <div class="samples" id="samples"></div>
    </section>
    <section>
      <div id="error"></div>
      <div class="cards" id="cards"></div>
      <div class="batch-table" id="batch_table"></div>
      <div class="plot" id="plot" hidden></div>
      <details open>
        <summary>원문 JSON</summary>
        <pre id="raw">{}</pre>
      </details>
    </section>
  </main>
  <div class="plot-modal" id="plot_modal" hidden>
    <div class="plot-modal-inner">
      <button class="plot-modal-close" id="plot_modal_close" type="button">닫기</button>
      <img id="plot_modal_img" src="" alt="확대된 그래프">
    </div>
  </div>
<script>
const $ = (id) => document.getElementById(id);
let sampleBags = [];
function escapeHtml(value) {
  return String(value ?? "").replace(/[&<>"']/g, (char) => ({
    "&": "&amp;",
    "<": "&lt;",
    ">": "&gt;",
    '"': "&quot;",
    "'": "&#39;"
  }[char]));
}
function selectedBagPaths() {
  return Array.from(document.querySelectorAll(".bag-check:checked")).map(node => node.value);
}
function payload() {
  return {
    analysis_kind: $("analysis_kind").value,
    bag_path: $("bag_path").value.trim(),
    bag_paths: selectedBagPaths(),
    mode: $("mode").value,
    scenario: $("scenario").value,
    distance_m: $("distance_m").value,
    elapsed_sec: $("elapsed_sec").value,
    start: $("start").value,
    end: $("end").value,
    steady_accel_mode: $("steady_accel_mode").value,
    steady_skip_sec: $("steady_skip_sec").value,
    steady_stability_window_sec: $("steady_stability_window_sec").value,
    steady_slope_threshold: $("steady_slope_threshold").value,
    cmd_hold_tolerance: $("cmd_hold_tolerance").value,
    steady_target_cmd_v: $("steady_target_cmd_v").value,
    auto_detect_elapsed: true
  };
}
function renderError(message) {
  $("error").innerHTML = message ? `<div class="error">${message}</div>` : "";
}
function renderCards(cards) {
  $("cards").innerHTML = (cards || []).map(card => `
    <article class="card">
      <div class="label">${card.label}</div>
      <div class="value">${JSON.stringify(card.value).replace(/^"|"$/g, "")}</div>
      <div class="unit">${card.key} · ${card.unit || ""}</div>
    </article>`).join("");
}
function renderBatchTable(result) {
  const rows = result?.bags || [];
  if (!rows.length) {
    $("batch_table").innerHTML = "";
    return;
  }
  const cell = (value) => {
    if (value === null || value === undefined || value === "") return "";
    if (typeof value === "number") return Number.isFinite(value) ? value.toFixed(3) : "";
    return escapeHtml(value);
  };
  $("batch_table").innerHTML = `
    <table>
      <thead>
        <tr>
          <th>rosbag</th>
          <th>상태</th>
          <th>stopwatch</th>
          <th>cmd</th>
          <th>wheel</th>
          <th>GPS</th>
          <th>EKF</th>
          <th>current abs</th>
          <th>current std</th>
          <th>samples</th>
        </tr>
      </thead>
      <tbody>
        ${rows.map(row => `
          <tr>
            <td>${escapeHtml(row.name || row.bag_path)}</td>
            <td>${escapeHtml(row.ok ? row.status : row.error)}</td>
            <td>${cell(row.stopwatch_speed)}</td>
            <td>${cell(row.cmd_vel_mean)}</td>
            <td>${cell(row.wheel_odom_mean)}</td>
            <td>${cell(row.gps_velocity_odom_mean)}</td>
            <td>${cell(row.ekf_mean)}</td>
            <td>${cell(row.current_abs_mean)}</td>
            <td>${cell(row.current_std_mean)}</td>
            <td>${cell(row.used_samples)}</td>
          </tr>`).join("")}
      </tbody>
    </table>`;
}
function renderPlot(dataUrl) {
  if (!dataUrl) {
    $("plot").hidden = true;
    $("plot").innerHTML = "";
    return;
  }
  $("plot").hidden = false;
  $("plot").innerHTML = `
    <button id="plot_zoom" type="button" aria-label="그래프 확대">
      <img src="${dataUrl}" alt="steady speed comparison plot">
    </button>`;
  $("plot_zoom").addEventListener("click", () => openPlotModal(dataUrl));
}
function openPlotModal(dataUrl) {
  $("plot_modal_img").src = dataUrl;
  $("plot_modal").hidden = false;
  $("plot_modal_close").focus();
}
function closePlotModal() {
  $("plot_modal").hidden = true;
  $("plot_modal_img").src = "";
}
function setElapsedCandidates(candidates) {
  const items = candidates || [];
  $("elapsed_select").innerHTML = [
    `<option value="">직접 입력 또는 자동 감지</option>`,
    ...items.map(item => `<option value="${item.elapsed_sec}">${item.name}초</option>`)
  ].join("");
  if (items.length === 1) {
    $("elapsed_select").value = String(items[0].elapsed_sec);
    $("elapsed_sec").value = items[0].elapsed_sec;
  }
}
function selectBag(path) {
  const item = sampleBags.find(entry => entry.path === path);
  $("bag_path").value = path;
  setElapsedCandidates(item ? item.elapsed_candidates : []);
}
function updateAnalysisKind() {
  const isBatch = $("analysis_kind").value === "batch";
  document.body.classList.toggle("batch-mode", isBatch);
  $("run").textContent = isBatch ? "평균 분석 실행" : "분석 실행";
  if (isBatch) $("mode").value = "steady_speed";
  $("mode").disabled = isBatch;
}
async function loadSamples() {
  const res = await fetch("/api/sample-bags");
  const data = await res.json();
  sampleBags = data.items || [];
  $("bag_select").innerHTML = [
    `<option value="">최근 rosbag에서 선택</option>`,
    ...sampleBags.map(item => `<option value="${item.path}">${item.name}</option>`)
  ].join("");
  $("samples").innerHTML = sampleBags.map(item => {
    const elapsed = item.elapsed_candidates.map(c => c.name).join(", ") || "no elapsed";
    return `<div class="sample" data-path="${item.path}" data-elapsed="${elapsed}">
      <div class="sample-head">
        <input class="bag-check" type="checkbox" value="${escapeHtml(item.path)}" aria-label="${escapeHtml(item.name)} 평균 포함">
        <div><strong>${escapeHtml(item.name)}</strong><br><span class="hint">${escapeHtml(elapsed)}</span></div>
      </div>
    </div>`;
  }).join("");
  if (sampleBags.length > 0) {
    const currentPath = $("bag_path").value.trim();
    const matched = sampleBags.find(item => item.path === currentPath);
    if (matched) {
      $("bag_select").value = matched.path;
      setElapsedCandidates(matched.elapsed_candidates);
    }
  }
  document.querySelectorAll(".bag-check").forEach(node => {
    node.addEventListener("click", (event) => event.stopPropagation());
  });
  document.querySelectorAll(".sample").forEach(node => {
    node.addEventListener("click", () => {
      $("bag_select").value = node.dataset.path;
      selectBag(node.dataset.path);
    });
  });
}
async function detectElapsed() {
  $("status").textContent = "초 감지 중...";
  const qs = new URLSearchParams({bag_path: $("bag_path").value.trim()});
  const res = await fetch(`/api/detect-elapsed?${qs}`);
  const data = await res.json();
  $("raw").textContent = JSON.stringify(data, null, 2);
  if (!data.ok) { renderError(data.error); $("status").textContent = "감지 실패"; return; }
  renderError("");
  setElapsedCandidates(data.candidates);
  if (data.auto_elapsed_sec) $("elapsed_sec").value = data.auto_elapsed_sec;
  $("status").textContent = `감지 후보: ${data.candidates.map(c => c.name).join(", ") || "없음"}`;
}
async function runAnalysis() {
  renderError("");
  renderCards([]);
  renderBatchTable(null);
  renderPlot(null);
  $("status").textContent = "분석 실행 중...";
  const endpoint = $("analysis_kind").value === "batch" ? "/api/analyze-batch" : "/api/analyze";
  const res = await fetch(endpoint, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(payload())});
  const data = await res.json();
  $("raw").textContent = JSON.stringify(data, null, 2);
  if (!data.ok) {
    renderError(data.error || JSON.stringify(data));
    $("status").textContent = "분석 실패";
    return;
  }
  renderCards(data.cards);
  if ($("analysis_kind").value === "batch") renderBatchTable(data.result);
  renderPlot(data.plot_image_data_url);
  if ($("analysis_kind").value === "batch") {
    $("status").textContent = `완료: ${data.result.summary.ok_bags}/${data.result.summary.total_bags} bags`;
  } else {
    $("status").textContent = `완료: ${data.bag.normalized_bag_path} / elapsed=${data.bag.elapsed_sec ?? "none"}`;
  }
}
$("detect").addEventListener("click", detectElapsed);
$("run").addEventListener("click", runAnalysis);
$("analysis_kind").addEventListener("change", updateAnalysisKind);
$("bag_select").addEventListener("change", () => {
  if ($("bag_select").value) selectBag($("bag_select").value);
});
$("elapsed_select").addEventListener("change", () => {
  if ($("elapsed_select").value) $("elapsed_sec").value = $("elapsed_select").value;
});
$("plot_modal_close").addEventListener("click", closePlotModal);
$("plot_modal").addEventListener("click", (event) => {
  if (event.target === $("plot_modal")) closePlotModal();
});
document.addEventListener("keydown", (event) => {
  if (event.key === "Escape" && !$("plot_modal").hidden) closePlotModal();
});
updateAnalysisKind();
loadSamples();
</script>
</body>
</html>
"""


INDEX_HTML = (
    REDESIGNED_HTML_PATH.read_text(encoding="utf-8")
    if REDESIGNED_HTML_PATH.exists()
    else LEGACY_INDEX_HTML
)


class ParamAnalyzerHandler(BaseHTTPRequestHandler):
    server_version = "TARSParamAnalyzer/0.1"

    def log_message(self, fmt, *args):
        print(f"{self.address_string()} - {fmt % args}")

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/":
            html_response(self, INDEX_HTML)
            return
        if parsed.path == "/api/health":
            json_response(self, 200, {"ok": True, "project_root": str(PROJECT_ROOT)})
            return
        if parsed.path == "/api/sample-bags":
            json_response(self, 200, {"ok": True, "items": sample_rosbags()})
            return
        if parsed.path == "/api/calculator-metadata":
            json_response(self, 200, {"ok": True, **calculator_metadata()})
            return
        if parsed.path == "/api/detect-elapsed":
            params = parse_qs(parsed.query)
            bag_path = params.get("bag_path", [""])[0]
            candidates = detect_elapsed_candidates(bag_path)
            json_response(
                self,
                200,
                {
                    "ok": True,
                    "bag_path": bag_path,
                    "candidates": candidates,
                    "auto_elapsed_sec": candidates[0]["elapsed_sec"] if len(candidates) == 1 else None,
                },
            )
            return
        if parsed.path == "/api/bag-schema":
            params = parse_qs(parsed.query)
            bag_path = params.get("bag_path", [""])[0]
            payload, status = run_bag_schema(bag_path)
            json_response(self, status, payload)
            return
        json_response(self, 404, {"ok": False, "error": "not found"})

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path not in ("/api/analyze", "/api/analyze-batch", "/api/calculate"):
            json_response(self, 404, {"ok": False, "error": "not found"})
            return

        length = int(self.headers.get("Content-Length", "0"))
        try:
            request = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
        except json.JSONDecodeError as exc:
            json_response(self, 400, {"ok": False, "error": f"invalid JSON: {exc}"})
            return

        if parsed.path == "/api/analyze-batch":
            payload, status = run_batch_estimator(request)
        elif parsed.path == "/api/calculate":
            payload, status = run_data_calculator(request)
        else:
            payload, status = run_estimator(request)
        json_response(self, status, payload)


def main():
    parser = argparse.ArgumentParser(description="Run the local TARS rosbag parameter web analyzer.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), ParamAnalyzerHandler)
    print(f"Serving TARS parameter analyzer at http://{args.host}:{args.port}")
    server.serve_forever()


if __name__ == "__main__":
    main()
