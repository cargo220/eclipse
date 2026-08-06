#!/usr/bin/env python3
"""
Estimate TARS experimental parameters from a rosbag2 recording.

This script is intentionally offline-only. Controllers should consume the
estimated values later, but should not estimate gains while driving.
"""

import argparse
import bisect
import datetime as dt
import json
import math
import os
import sys
from collections import defaultdict, deque


DEFAULT_TOPICS = {
    "cmd_vel": "/cmd_vel",
    "current": "/present_current",
    "odom": "/odom",
    "ekf": "/odometry/filtered",
    "probe": "/probe/angle",
    "imu": "/imu/data",
    "gps_fix": "/gps/fix",
    "gps_vel": "/gps/vel",
    "odom_gps": "/odometry/gps",
    "gps_velocity_odom": "/odometry/gps_velocity",
    "reference_marker": "/reference/marker",
}

MODES = (
    "odom_cov",
    "probe",
    "height",
    "heading",
    "imu",
    "gps",
    "ekf_process",
    "reference_speed",
    "steady_speed",
    "all",
)

MODE_TOPIC_KEYS = {
    "odom_cov": (
        "cmd_vel",
        "current",
        "odom",
        "ekf",
        "probe",
        "gps_fix",
        "gps_vel",
        "gps_velocity_odom",
    ),
    "probe": ("probe",),
    "height": ("cmd_vel", "current", "odom", "ekf", "probe"),
    "heading": ("cmd_vel", "odom", "imu"),
    "imu": ("imu",),
    "gps": ("gps_fix", "gps_vel", "odom_gps", "gps_velocity_odom"),
    "ekf_process": (
        "cmd_vel",
        "odom",
        "ekf",
        "imu",
        "odom_gps",
        "gps_velocity_odom",
    ),
    "reference_speed": (
        "cmd_vel",
        "odom",
        "ekf",
        "gps_vel",
        "gps_velocity_odom",
        "reference_marker",
    ),
    "steady_speed": (
        "cmd_vel",
        "current",
        "odom",
        "ekf",
        "gps_fix",
        "gps_vel",
        "gps_velocity_odom",
    ),
}

MODE_PLANS = {
    "height": {
        "status": "not_implemented",
        "reason": "height motor position/state is not published as a topic yet.",
        "planned_estimates": [
            "HEIGHT_INITIAL_POS",
            "CONTACT_STEP",
            "STEP_INIT",
            "STEP_MIN",
            "MEASURE_TIME",
            "TRACK_STEP",
        ],
        "required_next_topics": [
            "/height/target_position",
            "/height/present_position",
            "/height/state",
            "/traction_efficiency or /odom + /odometry/filtered",
        ],
    },
    "heading": {
        "status": "not_implemented",
        "reason": "heading hold needs logged target yaw/correction or a controlled yaw disturbance segment.",
        "planned_estimates": [
            "HEADING_HOLD_KP",
            "HEADING_HOLD_MAX_W",
            "HEADING_HOLD_CMD_W_THRESHOLD",
        ],
        "required_next_topics": [
            "/cmd_vel",
            "/imu/data",
            "/odom",
            "/heading_hold/error",
            "/heading_hold/correction",
        ],
    },
}


def clamp(value, min_value, max_value):
    return max(min_value, min(value, max_value))


def mean(values):
    return sum(values) / len(values) if values else float("nan")


def variance(values):
    if len(values) < 2:
        return float("nan")
    avg = mean(values)
    return sum((value - avg) ** 2 for value in values) / (len(values) - 1)


def percentile(values, q):
    if not values:
        return float("nan")
    ordered = sorted(values)
    if len(ordered) == 1:
        return float(ordered[0])
    rank = (len(ordered) - 1) * q
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(ordered[lo])
    weight = rank - lo
    return float(ordered[lo] * (1.0 - weight) + ordered[hi] * weight)


def stats(values):
    clean = [float(value) for value in values if math.isfinite(value)]
    return {
        "count": len(clean),
        "mean": mean(clean),
        "std": math.sqrt(variance(clean)) if len(clean) > 1 else 0.0,
        "min": min(clean) if clean else float("nan"),
        "p05": percentile(clean, 0.05),
        "p10": percentile(clean, 0.10),
        "median": percentile(clean, 0.50),
        "p90": percentile(clean, 0.90),
        "p95": percentile(clean, 0.95),
        "max": max(clean) if clean else float("nan"),
    }


def rolling_std(records, key, window_size):
    window = deque(maxlen=window_size)
    result = []
    for record in records:
        window.append(record[key])
        if len(window) < 2:
            std = 0.0
        else:
            std = math.sqrt(variance(list(window)))
        result.append({"t": record["t"], f"{key}_std": std})
    return result


def interp_series(records, key, target_times):
    if not records:
        return [float("nan")] * len(target_times)
    if len(records) == 1:
        return [float(records[0][key])] * len(target_times)

    times = [record["t"] for record in records]
    values = [float(record[key]) for record in records]
    out = []
    for target in target_times:
        idx = bisect.bisect_left(times, target)
        if idx <= 0:
            out.append(values[0])
        elif idx >= len(times):
            out.append(values[-1])
        else:
            t0 = times[idx - 1]
            t1 = times[idx]
            v0 = values[idx - 1]
            v1 = values[idx]
            if t1 == t0:
                out.append(v1)
            else:
                ratio = (target - t0) / (t1 - t0)
                out.append(v0 + (v1 - v0) * ratio)
    return out


def hold_series(records, key, target_times):
    if not records:
        return [float("nan")] * len(target_times)

    ordered = sorted(records, key=lambda record: record["t"])
    times = [record["t"] for record in ordered]
    values = [float(record[key]) for record in ordered]
    out = []
    for target in target_times:
        idx = bisect.bisect_right(times, target) - 1
        if idx < 0:
            out.append(float("nan"))
        else:
            out.append(values[idx])
    return out


def import_rosbag_modules():
    try:
        from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise RuntimeError(
            "ROS2 Python modules are not available. Run this after sourcing "
            "the ROS2 and workspace setup files."
        ) from exc
    return StorageOptions, ConverterOptions, SequentialReader, deserialize_message, get_message


def get_rosbag_options(path, storage_id="sqlite3"):
    StorageOptions, ConverterOptions, _, _, _ = import_rosbag_modules()
    return StorageOptions(uri=path, storage_id=storage_id), ConverterOptions("", "")


def read_bag(path, topics):
    (
        StorageOptions,
        ConverterOptions,
        SequentialReader,
        deserialize_message,
        get_message,
    ) = import_rosbag_modules()

    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id="sqlite3"), ConverterOptions("", ""))
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    selected_topics = set(topics.values())
    msg_types = {}
    for topic, topic_type in topic_types.items():
        if topic not in selected_topics:
            continue
        try:
            msg_types[topic] = get_message(topic_type)
        except (AttributeError, ModuleNotFoundError, ValueError) as exc:
            raise RuntimeError(
                f"Cannot load message type '{topic_type}' for topic '{topic}'. "
                "Source ROS2 and this workspace first, for example: "
                "'source /opt/ros/humble/setup.bash' and 'source install/setup.bash'."
            ) from exc

    records = defaultdict(list)
    missing = sorted(selected_topics - set(msg_types.keys()))
    first_stamp = None

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in msg_types:
            continue
        if first_stamp is None:
            first_stamp = stamp
        rel_time = (stamp - first_stamp) * 1e-9
        msg = deserialize_message(data, msg_types[topic])

        if topic == topics.get("cmd_vel"):
            records["cmd_vel"].append(
                {"t": rel_time, "cmd_v": msg.linear.x, "cmd_w": msg.angular.z}
            )
        elif topic == topics.get("current"):
            records["current"].append(
                {"t": rel_time, "current_l": msg.data1, "current_r": msg.data2}
            )
        elif topic == topics.get("odom"):
            q = msg.pose.pose.orientation
            records["odom"].append(
                {
                    "t": rel_time,
                    "x": msg.pose.pose.position.x,
                    "y": msg.pose.pose.position.y,
                    "yaw": quaternion_to_yaw(q),
                    "wheel_v": msg.twist.twist.linear.x,
                    "wheel_speed": abs(msg.twist.twist.linear.x),
                    "yaw_rate": msg.twist.twist.angular.z,
                    "twist_cov_x": msg.twist.covariance[0],
                    "twist_cov_yaw": msg.twist.covariance[35],
                }
            )
        elif topic == topics.get("ekf"):
            q = msg.pose.pose.orientation
            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            records["ekf"].append(
                {
                    "t": rel_time,
                    "x": msg.pose.pose.position.x,
                    "y": msg.pose.pose.position.y,
                    "yaw": quaternion_to_yaw(q),
                    "ekf_vx": vx,
                    "ekf_vy": vy,
                    "ekf_speed": math.sqrt(vx**2 + vy**2),
                    "yaw_rate": msg.twist.twist.angular.z,
                }
            )
        elif topic == topics.get("probe"):
            records["probe"].append({"t": rel_time, "probe_angle": float(msg.data)})
        elif topic == topics.get("imu"):
            q = msg.orientation
            records["imu"].append(
                {
                    "t": rel_time,
                    "av_x": msg.angular_velocity.x,
                    "av_y": msg.angular_velocity.y,
                    "av_z": msg.angular_velocity.z,
                    "la_x": msg.linear_acceleration.x,
                    "la_y": msg.linear_acceleration.y,
                    "la_z": msg.linear_acceleration.z,
                    "quat_norm": math.sqrt(q.w**2 + q.x**2 + q.y**2 + q.z**2),
                }
            )
        elif topic == topics.get("gps_fix"):
            records["gps_fix"].append(
                {
                    "t": rel_time,
                    "latitude": msg.latitude,
                    "longitude": msg.longitude,
                    "altitude": msg.altitude,
                    "status": msg.status.status,
                    "cov_x": msg.position_covariance[0],
                    "cov_y": msg.position_covariance[4],
                    "cov_z": msg.position_covariance[8],
                }
            )
        elif topic == topics.get("gps_vel"):
            vx = msg.twist.linear.x
            vy = msg.twist.linear.y
            records["gps_vel"].append(
                {"t": rel_time, "gps_speed": math.sqrt(vx**2 + vy**2)}
            )
        elif topic == topics.get("odom_gps"):
            q = msg.pose.pose.orientation
            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            records["odom_gps"].append(
                {
                    "t": rel_time,
                    "x": msg.pose.pose.position.x,
                    "y": msg.pose.pose.position.y,
                    "yaw": quaternion_to_yaw(q),
                    "odom_gps_speed": math.sqrt(vx**2 + vy**2),
                    "pose_cov_x": msg.pose.covariance[0],
                    "pose_cov_y": msg.pose.covariance[7],
                }
            )
        elif topic == topics.get("gps_velocity_odom"):
            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            records["gps_velocity_odom"].append(
                {
                    "t": rel_time,
                    "gps_velocity_odom_v": vx,
                    "gps_velocity_odom_speed": math.sqrt(vx**2 + vy**2),
                    "twist_cov_x": msg.twist.covariance[0],
                }
            )
        elif topic == topics.get("reference_marker"):
            try:
                payload = json.loads(msg.data)
            except (TypeError, json.JSONDecodeError):
                payload = {}
            records["reference_marker"].append(
                {
                    "t": rel_time,
                    "raw": msg.data,
                    "payload": payload,
                    "sequence": payload.get("sequence"),
                    "event": payload.get("event"),
                    "label": payload.get("label"),
                    "position_m": safe_float(payload.get("position_m")),
                    "target_sequence": payload.get("target_sequence"),
                }
            )

    return records, missing


def cut_records(records, start_time, end_time):
    if start_time is None and end_time is None:
        return records
    cut = defaultdict(list)
    for name, topic_records in records.items():
        last_before_start = None
        for record in topic_records:
            if start_time is not None and record["t"] < start_time:
                last_before_start = record
                continue
            if end_time is not None and record["t"] > end_time:
                continue
            cut[name].append(record)
        if name == "cmd_vel" and start_time is not None and last_before_start is not None:
            cut[name].insert(0, last_before_start)
    return cut


def build_aligned_samples(records, args):
    odom_records = records.get("odom", [])
    if not odom_records:
        return []

    target_times = [record["t"] for record in odom_records]
    wheel_speed = [record["wheel_speed"] for record in odom_records]
    wheel_v = [record["wheel_v"] for record in odom_records]
    odom_cov_x = [record["twist_cov_x"] for record in odom_records]

    ekf_speed = interp_series(records.get("ekf", []), "ekf_speed", target_times)
    gps_vel_speed = interp_series(records.get("gps_vel", []), "gps_speed", target_times)
    gps_velocity_odom_speed = interp_series(
        records.get("gps_velocity_odom", []),
        "gps_velocity_odom_speed",
        target_times,
    )
    gps_fix_status = hold_series(records.get("gps_fix", []), "status", target_times)
    probe_angle = interp_series(records.get("probe", []), "probe_angle", target_times)
    cmd_v = hold_series(records.get("cmd_vel", []), "cmd_v", target_times)
    cmd_w = hold_series(records.get("cmd_vel", []), "cmd_w", target_times)

    current_l_std = rolling_std(records.get("current", []), "current_l", args.current_window)
    current_r_std = rolling_std(records.get("current", []), "current_r", args.current_window)
    current_l = interp_series(records.get("current", []), "current_l", target_times)
    current_r = interp_series(records.get("current", []), "current_r", target_times)
    interp_l_std = interp_series(current_l_std, "current_l_std", target_times)
    interp_r_std = interp_series(current_r_std, "current_r_std", target_times)

    samples = []
    for index, stamp in enumerate(target_times):
        speed = wheel_speed[index]
        ekf = ekf_speed[index]
        if not math.isfinite(speed) or speed < args.min_wheel_speed:
            traction = float("nan")
            slip_ratio = 0.0
        elif not math.isfinite(ekf):
            traction = float("nan")
            slip_ratio = 0.0
        else:
            traction = ekf / speed
            slip_ratio = clamp(1.0 - traction, 0.0, 1.0)

        current_std = mean([interp_l_std[index], interp_r_std[index]])
        current_pair = [
            value
            for value in (current_l[index], current_r[index])
            if math.isfinite(value)
        ]
        current_abs_mean = (
            mean([abs(value) for value in current_pair])
            if current_pair
            else float("nan")
        )
        current_signed_mean = mean(current_pair) if current_pair else float("nan")
        residual = max(0.0, speed - ekf) if math.isfinite(ekf) else float("nan")

        sample = {
            "t": stamp,
            "wheel_v": wheel_v[index],
            "wheel_speed": speed,
            "ekf_speed": ekf,
            "gps_vel_speed": gps_vel_speed[index],
            "gps_velocity_odom_speed": gps_velocity_odom_speed[index],
            "gps_fix_status": gps_fix_status[index],
            "traction_efficiency": traction,
            "slip_ratio": slip_ratio,
            "speed_residual": residual,
            "speed_residual_sq": residual**2 if math.isfinite(residual) else float("nan"),
            "probe_angle": probe_angle[index],
            "cmd_v": cmd_v[index],
            "cmd_w": cmd_w[index],
            "current_l": current_l[index],
            "current_r": current_r[index],
            "current_abs_mean": current_abs_mean,
            "current_signed_mean": current_signed_mean,
            "current_std": current_std,
            "odom_cov_x": odom_cov_x[index],
        }
        samples.append(sample)
    return samples


def filter_drive_samples(samples, args):
    filtered = []
    for sample in samples:
        if sample["wheel_speed"] < args.min_wheel_speed:
            continue
        if args.drive_source == "cmd_hold":
            if not math.isfinite(sample["cmd_v"]) or abs(sample["cmd_v"]) < args.min_cmd_v:
                continue
            if math.isfinite(sample["cmd_w"]) and abs(sample["cmd_w"]) > args.max_abs_cmd_w:
                continue
        filtered.append(sample)
    return filtered


def compact_stats(stat_dict):
    compact = {}
    for key, value in stat_dict.items():
        if key == "count":
            compact[key] = int(value)
        else:
            compact[key] = None if not math.isfinite(value) else round(float(value), 6)
    return compact


def safe_float(value, default=float("nan")):
    try:
        out = float(value)
    except (TypeError, ValueError):
        return default
    return out if math.isfinite(out) else default


def parse_manual_reference_prompt(value, distance_m):
    text = value.strip().lower()
    if not text:
        return None

    elapsed_suffixes = ("s", "sec", "secs", "second", "seconds")
    for suffix in elapsed_suffixes:
        if text.endswith(suffix):
            text = text[: -len(suffix)].strip()
            break

    elapsed_sec = safe_float(text)
    if elapsed_sec <= 0.0:
        raise ValueError("manual reference elapsed time must be > 0")
    return {
        "source": "prompt_elapsed_sec",
        "distance_m": round(distance_m, 6),
        "elapsed_sec": round(elapsed_sec, 6),
        "speed_mps": round(distance_m / elapsed_sec, 6),
    }


def resolve_manual_reference(args):
    distance_m = safe_float(getattr(args, "manual_reference_distance_m", 0.5), 0.5)
    if distance_m <= 0.0:
        raise SystemExit("--manual-reference-distance-m must be > 0")

    elapsed_sec = safe_float(getattr(args, "manual_reference_elapsed_sec", None))

    if math.isfinite(elapsed_sec):
        if elapsed_sec <= 0.0:
            raise SystemExit("--manual-reference-elapsed-sec must be > 0")
        return {
            "source": "manual_reference_elapsed_sec",
            "distance_m": round(distance_m, 6),
            "elapsed_sec": round(elapsed_sec, 6),
            "speed_mps": round(distance_m / elapsed_sec, 6),
        }

    if not getattr(args, "prompt_manual_reference", False):
        return None

    prompt = (
        f"Manual reference for {distance_m:.3f} m. "
        "Enter stopwatch elapsed seconds, or blank to skip: "
    )
    try:
        entered = input(prompt)
    except EOFError:
        return None
    try:
        return parse_manual_reference_prompt(entered, distance_m)
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
    return math.atan2(siny_cosp, cosy_cosp)


def finite_values(values):
    clean = []
    for value in values:
        try:
            number = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(number):
            clean.append(number)
    return clean


def sample_variance_candidate(values):
    clean = finite_values(values)
    if len(clean) < 2:
        return None
    return round(max(variance(clean), 0.0), 9)


def squared_residual_candidate(values, quantile=0.90):
    clean = finite_values(values)
    if not clean:
        return None
    squared = [value**2 for value in clean]
    return round(percentile(squared, quantile), 9)


def confidence_from_count(count, high=100, medium=30, low=5):
    if count >= high:
        return "high"
    if count >= medium:
        return "medium"
    if count >= low:
        return "low"
    return "insufficient"


def median_centered(values):
    clean = finite_values(values)
    if not clean:
        return []
    center = percentile(clean, 0.50)
    return [value - center for value in clean]


def candidate_block(candidate, source, samples, unit, confidence=None, note=None):
    block = {
        "candidate": candidate,
        "source": source,
        "samples": samples,
        "unit": unit,
        "confidence": confidence or confidence_from_count(samples),
    }
    if note:
        block["note"] = note
    return block


def quantile_label(q):
    return f"p{int(round(q * 100)):02d}"


def import_current_covariance_helpers():
    try:
        from eclipse_pkg.current_covariance import (
            CurrentCovarianceConfig,
            CurrentCovarianceState,
            calculate_current_covariance,
        )
    except ImportError as exc:
        raise RuntimeError(
            "Cannot import eclipse_pkg.current_covariance. Source this workspace "
            "or set PYTHONPATH=src/eclipse_pkg before running current covariance replay."
        ) from exc
    return CurrentCovarianceConfig, CurrentCovarianceState, calculate_current_covariance


def current_covariance_config_from_args(args):
    CurrentCovarianceConfig, _, _ = import_current_covariance_helpers()
    return CurrentCovarianceConfig(
        normal_std=args.normal_std,
        cov_gain=args.cov_gain,
        terrain_samples=args.terrain_samples,
        continuous_max_cov=args.continuous_max_cov,
        baseline_alpha=args.baseline_alpha,
        baseline_margin=args.baseline_margin,
        baseline_max_std=args.baseline_max_std,
        baseline_std_step_limit=args.baseline_std_step_limit,
        baseline_min_cmd_v=args.baseline_min_cmd_v,
        baseline_max_cmd_w=args.baseline_max_cmd_w,
        baseline_min_wheel_speed=args.baseline_min_wheel_speed,
        shock_std_step=args.shock_std_step,
        shock_ratio=args.shock_ratio,
        base_cov=args.base_cov,
        max_cov=args.max_cov,
    )


def replay_current_covariance(drive_samples, args):
    _, CurrentCovarianceState, calculate_current_covariance = import_current_covariance_helpers()
    config = current_covariance_config_from_args(args)
    state = CurrentCovarianceState(
        baseline=args.normal_std,
        exceed_count=0,
        rough_count=0,
        shock_active=False,
        prev_avg_std=None,
        baseline_sample_count=0,
    )

    rows = []
    for index, sample in enumerate(drive_samples):
        avg_std = safe_float(sample.get("current_std"))
        if not math.isfinite(avg_std):
            continue
        result = calculate_current_covariance(
            avg_std=avg_std,
            state=state,
            config=config,
            samples_ready=index + 1 >= args.current_window,
            cmd_v=safe_float(sample.get("cmd_v"), 0.0),
            cmd_w=safe_float(sample.get("cmd_w"), 0.0),
            wheel_odom_speed=safe_float(sample.get("wheel_speed"), 0.0),
        )
        state = result.state
        rows.append(
            {
                "t": sample["t"],
                "current_mode": result.current_mode,
                "dynamic_cov": result.dynamic_cov,
                "current_delta": result.current_delta,
                "current_raw_delta": result.current_raw_delta,
                "effective_normal_std": result.effective_normal_std,
                "baseline": state.baseline,
                "baseline_updated": result.baseline_updated,
                "baseline_update_reason": result.baseline_update_reason,
            }
        )

    mode_counts = defaultdict(int)
    mode_durations = defaultdict(float)
    baseline_update_reasons = defaultdict(int)
    for index, row in enumerate(rows):
        mode = row["current_mode"]
        mode_counts[mode] += 1
        baseline_update_reasons[row["baseline_update_reason"]] += 1
        if index + 1 < len(rows):
            mode_durations[mode] += max(rows[index + 1]["t"] - row["t"], 0.0)

    dynamic_cov_values = [row["dynamic_cov"] for row in rows]
    current_delta_values = [row["current_delta"] for row in rows]
    current_raw_delta_values = [row["current_raw_delta"] for row in rows]
    effective_normal_values = [row["effective_normal_std"] for row in rows]

    return {
        "config": {
            "normal_std": args.normal_std,
            "cov_gain": args.cov_gain,
            "terrain_samples": args.terrain_samples,
            "continuous_max_cov": args.continuous_max_cov,
            "baseline_alpha": args.baseline_alpha,
            "baseline_margin": args.baseline_margin,
            "baseline_max_std": args.baseline_max_std,
            "baseline_std_step_limit": args.baseline_std_step_limit,
            "shock_std_step": args.shock_std_step,
            "shock_ratio": args.shock_ratio,
            "base_cov": args.base_cov,
            "max_cov": args.max_cov,
            "samples_ready_rule": f"sample_index + 1 >= current_window({args.current_window})",
        },
        "summary": {
            "replay_samples": len(rows),
            "mode_counts": dict(sorted(mode_counts.items())),
            "mode_durations_sec": {
                key: round(value, 6) for key, value in sorted(mode_durations.items())
            },
            "baseline_update_reasons": dict(sorted(baseline_update_reasons.items())),
            "final_state": {
                "baseline": round(state.baseline, 6),
                "exceed_count": state.exceed_count,
                "rough_count": state.rough_count,
                "shock_active": state.shock_active,
                "baseline_sample_count": state.baseline_sample_count,
            },
        },
        "statistics": {
            "dynamic_cov": compact_stats(stats(dynamic_cov_values)),
            "current_delta": compact_stats(stats(current_delta_values)),
            "current_raw_delta": compact_stats(stats(current_raw_delta_values)),
            "effective_normal_std": compact_stats(stats(effective_normal_values)),
        },
        "notes": [
            "This is an offline replay of current_covariance.py over filtered drive samples.",
            "Synthetic bags validate the path, but real thresholds still need real driving bags.",
        ],
    }


def manual_reference_analysis(drive_samples, args):
    reference = getattr(args, "manual_reference", None)
    if not reference:
        return None

    reference_speed = safe_float(reference.get("speed_mps"))
    if reference_speed <= 0.0:
        return {
            "status": "invalid_reference",
            "reference": reference,
            "reason": "manual reference speed must be > 0",
        }

    signal_fields = {
        "cmd_vel_abs": "cmd_v",
        "wheel_odom_speed": "wheel_speed",
        "ekf_speed": "ekf_speed",
        "gps_velocity_odom_speed": "gps_velocity_odom_speed",
        "gps_vel_speed": "gps_vel_speed",
    }
    signal_values = {}
    for signal_name, field_name in signal_fields.items():
        values = []
        for sample in drive_samples:
            value = safe_float(sample.get(field_name))
            if not math.isfinite(value):
                continue
            if signal_name == "cmd_vel_abs":
                value = abs(value)
            values.append(value)
        signal_values[signal_name] = values

    signal_comparison = {
        signal_name: comparison_stats(values, reference_speed)
        for signal_name, values in signal_values.items()
    }
    uncertainty = manual_reference_uncertainty(
        reference,
        getattr(args, "manual_reference_time_uncertainty_sec", 0.1),
    )
    signal_comparison = add_reference_uncertainty_to_comparison(
        signal_comparison,
        uncertainty,
    )
    wheel_error_sq = [
        (value - reference_speed) ** 2
        for value in signal_values["wheel_odom_speed"]
    ]
    ekf_error_sq = [
        (value - reference_speed) ** 2
        for value in signal_values["ekf_speed"]
    ]
    gps_velocity_odom_error_sq = [
        (value - reference_speed) ** 2
        for value in signal_values["gps_velocity_odom_speed"]
    ]
    gps_vel_error_sq = [
        (value - reference_speed) ** 2
        for value in signal_values["gps_vel_speed"]
    ]
    wheel_error_stats = compact_stats(stats(wheel_error_sq))
    ekf_error_stats = compact_stats(stats(ekf_error_sq))
    gps_velocity_odom_error_stats = compact_stats(stats(gps_velocity_odom_error_sq))
    gps_vel_error_stats = compact_stats(stats(gps_vel_error_sq))
    gps_fix_status_counts = defaultdict(int)
    for sample in drive_samples:
        status = safe_float(sample.get("gps_fix_status"))
        if math.isfinite(status):
            gps_fix_status_counts[int(status)] += 1

    return {
        "status": "ok" if drive_samples else "insufficient_drive_samples",
        "reference": reference,
        "reference_uncertainty": uncertainty,
        "comparison_window_source": "filtered_drive_samples",
        "used_drive_samples": len(drive_samples),
        "gps_fix_status_counts": dict(sorted(gps_fix_status_counts.items())),
        "signals": signal_comparison,
        "error_sq_statistics": {
            "wheel_odom_speed_error_sq": wheel_error_stats,
            "ekf_speed_error_sq": ekf_error_stats,
            "gps_velocity_odom_speed_error_sq": gps_velocity_odom_error_stats,
            "gps_vel_speed_error_sq": gps_vel_error_stats,
        },
        "recommendations": {
            "base_cov_candidate_from_manual_reference": wheel_error_stats["p90"],
            "base_cov_candidate_unit": "(m/s)^2",
            "base_cov_candidate_source": (
                "p90((wheel_odom_speed - manual_reference_speed)^2)"
            ),
            "wheel_odom_median_error_mps": signal_comparison[
                "wheel_odom_speed"
            ]["median_error_mps"],
            "ekf_median_error_mps": signal_comparison[
                "ekf_speed"
            ]["median_error_mps"],
            "gps_velocity_odom_median_error_mps": signal_comparison[
                "gps_velocity_odom_speed"
            ]["median_error_mps"],
            "gps_vel_median_error_mps": signal_comparison[
                "gps_vel_speed"
            ]["median_error_mps"],
            "note": (
                "Use this candidate only when the selected bag/window covers "
                "the same physical segment measured by stopwatch."
            ),
        },
    }


def local_xy_from_gps_fix(records):
    valid = [
        record
        for record in records
        if math.isfinite(safe_float(record.get("latitude")))
        and math.isfinite(safe_float(record.get("longitude")))
    ]
    if not valid:
        return []

    lat0 = valid[0]["latitude"]
    lon0 = valid[0]["longitude"]
    meters_per_deg_lat = 111_320.0
    meters_per_deg_lon = 111_320.0 * math.cos(math.radians(lat0))
    return [
        {
            "t": record["t"],
            "x": (record["longitude"] - lon0) * meters_per_deg_lon,
            "y": (record["latitude"] - lat0) * meters_per_deg_lat,
        }
        for record in valid
    ]


def active_reference_markers(records):
    markers = []
    for record in sorted(records.get("reference_marker", []), key=lambda item: item["t"]):
        event_name = record.get("event")
        if event_name == "line_cross":
            position_m = safe_float(record.get("position_m"))
            if not math.isfinite(position_m):
                continue
            markers.append(
                {
                    "t": record["t"],
                    "sequence": record.get("sequence"),
                    "label": record.get("label"),
                    "position_m": position_m,
                }
            )
        elif event_name == "undo":
            target_sequence = record.get("target_sequence")
            if target_sequence is None:
                if markers:
                    markers.pop()
                continue
            markers = [
                marker
                for marker in markers
                if marker.get("sequence") != target_sequence
            ]
    return markers


def reference_marker_windows(records):
    markers = active_reference_markers(records)
    windows = []
    for index, (start, end) in enumerate(zip(markers, markers[1:]), start=1):
        distance = end["position_m"] - start["position_m"]
        elapsed = end["t"] - start["t"]
        if distance <= 0.0 or elapsed <= 0.0:
            continue
        reference_speed = distance / elapsed
        windows.append(
            {
                "window_index": index,
                "source": "manual_marker",
                "start_label": start.get("label"),
                "end_label": end.get("label"),
                "start_position_m": round(start["position_m"], 6),
                "end_position_m": round(end["position_m"], 6),
                "distance_m": round(distance, 6),
                "elapsed_sec": round(elapsed, 6),
                "reference_speed_mps": round(reference_speed, 6),
                "window_start_sec": round(start["t"], 6),
                "window_end_sec": round(end["t"], 6),
            }
        )
    return windows


def values_in_window(records, key, field, start_time, end_time):
    values = []
    for record in records.get(key, []):
        if start_time <= record["t"] <= end_time:
            value = safe_float(record.get(field))
            if math.isfinite(value):
                values.append(value)
    return values


def target_times_for_window(records, start_time, end_time):
    for key in ("odom", "ekf", "gps_velocity_odom", "gps_vel"):
        times = [
            record["t"]
            for record in records.get(key, [])
            if start_time <= record["t"] <= end_time
        ]
        if times:
            return times
    return [(start_time + end_time) * 0.5]


def comparison_stats(values, reference_speed):
    item = compact_stats(stats(values))
    median = item["median"]
    mean_value = item["mean"]
    if median is None or not math.isfinite(reference_speed) or reference_speed == 0.0:
        item["median_error_mps"] = None
        item["median_ratio_to_reference"] = None
    else:
        item["median_error_mps"] = round(float(median) - reference_speed, 6)
        item["median_ratio_to_reference"] = round(float(median) / reference_speed, 6)
    if mean_value is None or not math.isfinite(reference_speed) or reference_speed == 0.0:
        item["mean_error_mps"] = None
    else:
        item["mean_error_mps"] = round(float(mean_value) - reference_speed, 6)
    return item


def manual_reference_uncertainty(reference, time_uncertainty_sec):
    distance = safe_float(reference.get("distance_m"))
    elapsed = safe_float(reference.get("elapsed_sec"))
    uncertainty = max(safe_float(time_uncertainty_sec, 0.0), 0.0)
    if distance <= 0.0 or elapsed <= 0.0 or uncertainty <= 0.0:
        return None

    min_elapsed = max(elapsed - uncertainty, 1e-6)
    max_elapsed = elapsed + uncertainty
    speed_min = distance / max_elapsed
    speed_max = distance / min_elapsed
    nominal = distance / elapsed
    return {
        "time_uncertainty_sec": round(uncertainty, 6),
        "reference_speed_min_mps": round(speed_min, 6),
        "reference_speed_max_mps": round(speed_max, 6),
        "reference_speed_minus_mps": round(nominal - speed_min, 6),
        "reference_speed_plus_mps": round(speed_max - nominal, 6),
        "note": (
            "Manual stopwatch speed is treated as a range because human button "
            "timing can shift the elapsed time."
        ),
    }


def add_reference_uncertainty_to_comparison(signal_comparison, uncertainty):
    if not uncertainty:
        return signal_comparison

    speed_min = uncertainty["reference_speed_min_mps"]
    speed_max = uncertainty["reference_speed_max_mps"]
    for item in signal_comparison.values():
        median = item.get("median")
        if median is None:
            item["median_error_range_mps"] = None
            item["median_consistent_with_stopwatch_range"] = None
            continue
        low_error = round(float(median) - speed_max, 6)
        high_error = round(float(median) - speed_min, 6)
        item["median_error_range_mps"] = {
            "min": low_error,
            "max": high_error,
        }
        item["median_consistent_with_stopwatch_range"] = (
            low_error <= 0.0 <= high_error
        )
    return signal_comparison


def speed_signal_stats_for_window(records, start_time, end_time, reference_speed):
    target_times = target_times_for_window(records, start_time, end_time)
    cmd_values = [
        value
        for value in hold_series(records.get("cmd_vel", []), "cmd_v", target_times)
        if math.isfinite(value)
    ]
    return {
        "cmd_vel_linear_x": comparison_stats(cmd_values, reference_speed),
        "wheel_odom_linear_x": comparison_stats(
            values_in_window(records, "odom", "wheel_v", start_time, end_time),
            reference_speed,
        ),
        "wheel_odom_speed": comparison_stats(
            values_in_window(records, "odom", "wheel_speed", start_time, end_time),
            reference_speed,
        ),
        "ekf_speed": comparison_stats(
            values_in_window(records, "ekf", "ekf_speed", start_time, end_time),
            reference_speed,
        ),
        "gps_vel_speed": comparison_stats(
            values_in_window(records, "gps_vel", "gps_speed", start_time, end_time),
            reference_speed,
        ),
        "gps_velocity_odom_speed": comparison_stats(
            values_in_window(records, "gps_velocity_odom", "gps_velocity_odom_speed", start_time, end_time),
            reference_speed,
        ),
    }


def downsample_series(rows, max_points=1000):
    if len(rows) <= max_points:
        return rows
    if max_points <= 1:
        return rows[:1]
    step = (len(rows) - 1) / float(max_points - 1)
    out = []
    used = set()
    for index in range(max_points):
        source_index = int(round(index * step))
        if source_index in used:
            continue
        used.add(source_index)
        out.append(rows[source_index])
    return out


def dominant_cmd_v(samples, tolerance):
    counts = defaultdict(int)
    values = defaultdict(list)
    bin_width = max(tolerance, 1e-6)
    for sample in samples:
        cmd_v = safe_float(sample.get("cmd_v"))
        if not math.isfinite(cmd_v):
            continue
        bucket = int(round(cmd_v / bin_width))
        counts[bucket] += 1
        values[bucket].append(cmd_v)
    if not counts:
        return None
    bucket = max(counts, key=lambda item: (counts[item], abs(mean(values[item]))))
    return mean(values[bucket])


def linear_slope(records, key):
    points = [
        (safe_float(record.get("t")), safe_float(record.get(key)))
        for record in records
    ]
    points = [
        (time_value, value)
        for time_value, value in points
        if math.isfinite(time_value) and math.isfinite(value)
    ]
    if len(points) < 2:
        return None

    avg_t = mean([item[0] for item in points])
    avg_v = mean([item[1] for item in points])
    denominator = sum((item[0] - avg_t) ** 2 for item in points)
    if denominator <= 0.0:
        return None
    numerator = sum((item[0] - avg_t) * (item[1] - avg_v) for item in points)
    return numerator / denominator


def detect_steady_start_time(samples, args):
    window_sec = max(args.steady_stability_window_sec, 1e-6)
    for sample in samples:
        start_t = sample["t"]
        window = [
            item
            for item in samples
            if start_t <= item["t"] <= start_t + window_sec
        ]
        if len(window) < 2:
            continue
        slope = linear_slope(window, "wheel_speed")
        if slope is None:
            continue
        if abs(slope) <= args.steady_slope_threshold:
            return {
                "status": "ok",
                "start_time_sec": start_t,
                "window_sec": window_sec,
                "slope_mps2": slope,
                "samples": len(window),
                "threshold_mps2": args.steady_slope_threshold,
                "signal": "wheel_odom_speed",
            }
    return {
        "status": "not_found",
        "reason": "No wheel_odom_speed window met the steady slope threshold.",
        "window_sec": window_sec,
        "threshold_mps2": args.steady_slope_threshold,
        "signal": "wheel_odom_speed",
    }


def steady_speed_samples(samples, args):
    candidates = []
    for sample in samples:
        cmd_v = safe_float(sample.get("cmd_v"))
        cmd_w = safe_float(sample.get("cmd_w"), 0.0)
        wheel_speed = safe_float(sample.get("wheel_speed"))
        if not math.isfinite(cmd_v):
            continue
        if abs(cmd_v) < args.min_cmd_v:
            continue
        if math.isfinite(cmd_w) and abs(cmd_w) > args.max_abs_cmd_w:
            continue
        if not math.isfinite(wheel_speed) or wheel_speed < args.min_wheel_speed:
            continue
        candidates.append(sample)

    if not candidates:
        return [], {
            "status": "insufficient_drive_samples",
            "reason": "No samples passed min_cmd_v, max_abs_cmd_w, and min_wheel_speed filters.",
            "candidate_samples": 0,
        }

    target_cmd_v = safe_float(args.steady_target_cmd_v)
    target_source = "argument"
    if not math.isfinite(target_cmd_v):
        target_cmd_v = dominant_cmd_v(candidates, args.cmd_hold_tolerance)
        target_source = "dominant_cmd_vel_bin"
    if target_cmd_v is None or not math.isfinite(target_cmd_v):
        return [], {
            "status": "missing_target_cmd_v",
            "reason": "Could not infer a steady command velocity.",
            "candidate_samples": len(candidates),
        }

    cmd_steady_candidates = [
        sample
        for sample in candidates
        if abs(safe_float(sample.get("cmd_v")) - target_cmd_v)
        <= args.cmd_hold_tolerance
    ]
    if not cmd_steady_candidates:
        return [], {
            "status": "insufficient_steady_samples",
            "reason": "No samples matched the inferred steady cmd_vel target.",
            "candidate_samples": len(candidates),
            "target_cmd_v": round(target_cmd_v, 6),
            "target_source": target_source,
            "cmd_hold_tolerance": args.cmd_hold_tolerance,
        }

    first_drive_t = candidates[0]["t"]
    manual_skip_until = first_drive_t + max(args.steady_skip_sec, 0.0)
    accel_mode = args.steady_accel_mode
    detection = None
    if args.steady_accel_mode == "auto":
        detection = detect_steady_start_time(cmd_steady_candidates, args)
        if detection["status"] == "ok":
            skip_until = detection["start_time_sec"]
            accel_mode = "auto"
        else:
            skip_until = manual_skip_until
            accel_mode = "auto_fallback_manual"
    else:
        skip_until = manual_skip_until
        accel_mode = "manual"

    steady = [
        sample for sample in cmd_steady_candidates if sample["t"] >= skip_until
    ]
    if not steady:
        return [], {
            "status": "insufficient_after_accel_exclusion",
            "reason": "No samples remained after acceleration exclusion.",
            "candidate_samples": len(candidates),
            "cmd_steady_candidate_samples": len(cmd_steady_candidates),
            "target_cmd_v": round(target_cmd_v, 6),
            "target_source": target_source,
            "cmd_hold_tolerance": args.cmd_hold_tolerance,
            "first_drive_time_sec": round(first_drive_t, 6),
            "skip_until_sec": round(skip_until, 6),
            "accel_exclusion_mode": accel_mode,
            "steady_detection": detection,
        }

    return steady, {
        "status": "ok",
        "candidate_samples": len(candidates),
        "cmd_steady_candidate_samples": len(cmd_steady_candidates),
        "used_samples": len(steady),
        "first_drive_time_sec": round(first_drive_t, 6),
        "skip_until_sec": round(skip_until, 6),
        "window_start_sec": round(steady[0]["t"], 6),
        "window_end_sec": round(steady[-1]["t"], 6),
        "window_duration_sec": round(max(steady[-1]["t"] - steady[0]["t"], 0.0), 6),
        "target_cmd_v": round(target_cmd_v, 6),
        "target_source": target_source,
        "cmd_hold_tolerance": args.cmd_hold_tolerance,
        "accel_exclusion_mode": accel_mode,
        "steady_skip_sec": args.steady_skip_sec,
        "steady_detection": detection,
        "steady_stability_window_sec": args.steady_stability_window_sec,
        "steady_slope_threshold": args.steady_slope_threshold,
        "min_cmd_v": args.min_cmd_v,
        "max_abs_cmd_w": args.max_abs_cmd_w,
        "min_wheel_speed": args.min_wheel_speed,
    }


def signal_comparison_from_samples(samples, reference_speed):
    signal_fields = {
        "cmd_vel_linear_x": ("cmd_v", None),
        "cmd_vel_abs": ("cmd_v", abs),
        "wheel_odom_linear_x": ("wheel_v", None),
        "wheel_odom_speed": ("wheel_speed", None),
        "ekf_speed": ("ekf_speed", None),
        "gps_vel_speed": ("gps_vel_speed", None),
        "gps_velocity_odom_speed": ("gps_velocity_odom_speed", None),
    }
    comparison = {}
    for signal_name, (field_name, transform) in signal_fields.items():
        values = []
        for sample in samples:
            value = safe_float(sample.get(field_name))
            if not math.isfinite(value):
                continue
            if transform is not None:
                value = transform(value)
            values.append(value)
        comparison[signal_name] = comparison_stats(values, reference_speed)
    return comparison


def current_statistics_from_samples(samples):
    current_fields = {
        "current_l": "current_l",
        "current_r": "current_r",
        "current_abs_mean": "current_abs_mean",
        "current_signed_mean": "current_signed_mean",
        "current_std": "current_std",
    }
    out = {}
    for name, field in current_fields.items():
        values = [
            safe_float(sample.get(field))
            for sample in samples
            if math.isfinite(safe_float(sample.get(field)))
        ]
        out[name] = compact_stats(stats(values))
    return out


def steady_plot_series(samples, max_points=1000):
    rows = []
    for sample in samples:
        rows.append(
            {
                "t": round(sample["t"], 6),
                "cmd_vel": round(safe_float(sample.get("cmd_v")), 6)
                if math.isfinite(safe_float(sample.get("cmd_v")))
                else None,
                "wheel_odom": round(safe_float(sample.get("wheel_speed")), 6)
                if math.isfinite(safe_float(sample.get("wheel_speed")))
                else None,
                "ekf": round(safe_float(sample.get("ekf_speed")), 6)
                if math.isfinite(safe_float(sample.get("ekf_speed")))
                else None,
                "gps_vel": round(safe_float(sample.get("gps_vel_speed")), 6)
                if math.isfinite(safe_float(sample.get("gps_vel_speed")))
                else None,
                "gps_velocity_odom": round(
                    safe_float(sample.get("gps_velocity_odom_speed")), 6
                )
                if math.isfinite(safe_float(sample.get("gps_velocity_odom_speed")))
                else None,
            }
        )
    return downsample_series(rows, max_points=max_points)


def estimate_steady_speed_params(records, args, missing_topics):
    samples = build_aligned_samples(records, args)
    steady_samples, window = steady_speed_samples(samples, args)
    reference = getattr(args, "manual_reference", None)
    reference_speed = safe_float(reference.get("speed_mps")) if reference else float("nan")
    signal_comparison = signal_comparison_from_samples(steady_samples, reference_speed)
    uncertainty = manual_reference_uncertainty(
        reference,
        getattr(args, "manual_reference_time_uncertainty_sec", 0.1),
    ) if reference else None
    signal_comparison = add_reference_uncertainty_to_comparison(
        signal_comparison,
        uncertainty,
    )

    all_times = [
        record["t"]
        for values in records.values()
        for record in values
        if isinstance(record, dict) and "t" in record
    ]
    duration = max(all_times) - min(all_times) if all_times else 0.0
    gps_fix_status_counts = defaultdict(int)
    for sample in steady_samples:
        status = safe_float(sample.get("gps_fix_status"))
        if math.isfinite(status):
            gps_fix_status_counts[int(status)] += 1

    result = {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "steady_speed",
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "missing_topics": missing_topics,
        },
        "status": "ok" if steady_samples else window.get("status", "insufficient_data"),
        "steady_window": window,
        "manual_reference": {
            "status": "ok" if reference else "not_provided",
            "reference": reference,
            "reference_uncertainty": uncertainty,
        },
        "sample_counts": {
            "aligned_odom_samples": len(samples),
            "used_steady_samples": len(steady_samples),
            "cmd_vel": len(records.get("cmd_vel", [])),
            "odom": len(records.get("odom", [])),
            "ekf": len(records.get("ekf", [])),
            "gps_fix": len(records.get("gps_fix", [])),
            "gps_vel": len(records.get("gps_vel", [])),
            "gps_velocity_odom": len(records.get("gps_velocity_odom", [])),
            "current": len(records.get("current", [])),
        },
        "gps_fix_status_counts": dict(sorted(gps_fix_status_counts.items())),
        "signals": signal_comparison,
        "current": current_statistics_from_samples(steady_samples),
        "plot_series": steady_plot_series(steady_samples),
        "notes": [
            "Steady samples are selected after steady_skip_sec and near the dominant /cmd_vel.linear.x level.",
            "Wheel odom, EKF, GPS velocity, and cmd_vel are compared on the /odom timestamp axis.",
            "Use --start/--end when a bag contains multiple physical runs.",
        ],
    }
    if not steady_samples:
        result["reason"] = window.get("reason", "No steady samples selected.")
    return result


def estimate_reference_speed_params(records, args, missing_topics):
    windows = reference_marker_windows(records)
    for window in windows:
        window["signals"] = speed_signal_stats_for_window(
            records,
            window["window_start_sec"],
            window["window_end_sec"],
            window["reference_speed_mps"],
        )

    all_times = [
        record["t"]
        for values in records.values()
        for record in values
        if isinstance(record, dict) and "t" in record
    ]
    duration = max(all_times) - min(all_times) if all_times else 0.0
    result = {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "reference_speed",
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "missing_topics": missing_topics,
        },
        "reference_configuration": {
            "marker_topic": args.topic_reference_marker,
            "accepted_keys": {
                "1": "0.5m",
                "2": "1.0m",
                "3": "1.5m",
                "4": "2.0m",
                "5": "2.5m",
                "6": "3.0m",
                "7": "3.5m",
                "8": "4.0m",
                "u": "undo last marker",
                "q": "quit marker terminal",
            },
            "time_alignment": "Manual marker events are recorded directly on the rosbag timeline.",
        },
        "sample_counts": {
            "reference_marker": len(records.get("reference_marker", [])),
            "active_reference_marker": len(active_reference_markers(records)),
            "cmd_vel": len(records.get("cmd_vel", [])),
            "odom": len(records.get("odom", [])),
            "ekf": len(records.get("ekf", [])),
            "gps_vel": len(records.get("gps_vel", [])),
            "gps_velocity_odom": len(records.get("gps_velocity_odom", [])),
        },
        "windows": windows,
    }
    if windows:
        result["status"] = "ok"
        result["summary"] = {
            "reference_speed_mps": compact_stats(
                stats([item["reference_speed_mps"] for item in windows])
            ),
            "ekf_median_error_mps": compact_stats(
                stats(
                    [
                        item["signals"]["ekf_speed"]["median_error_mps"]
                        for item in windows
                        if item["signals"]["ekf_speed"]["median_error_mps"] is not None
                    ]
                )
            ),
            "gps_velocity_odom_median_error_mps": compact_stats(
                stats(
                    [
                        item["signals"]["gps_velocity_odom_speed"]["median_error_mps"]
                        for item in windows
                        if item["signals"]["gps_velocity_odom_speed"]["median_error_mps"] is not None
                    ]
                )
            ),
            "wheel_odom_median_error_mps": compact_stats(
                stats(
                    [
                        item["signals"]["wheel_odom_speed"]["median_error_mps"]
                        for item in windows
                        if item["signals"]["wheel_odom_speed"]["median_error_mps"] is not None
                    ]
                )
            ),
        }
    else:
        result["status"] = "insufficient_data"
        result["reason"] = (
            "No complete manual reference marker windows were found. Record "
            "/reference/marker together with /odom and /odometry/filtered."
        )
    return result


def estimate_odom_cov_params(samples, drive_samples, scenario, args, missing_topics):
    current_values = [sample["current_std"] for sample in drive_samples]
    traction_values = [
        sample["traction_efficiency"]
        for sample in drive_samples
        if math.isfinite(sample["traction_efficiency"])
    ]
    slip_values = [sample["slip_ratio"] for sample in drive_samples]
    residual_sq_values = [
        sample["speed_residual_sq"]
        for sample in drive_samples
        if math.isfinite(sample["speed_residual_sq"])
    ]
    probe_values = [
        sample["probe_angle"]
        for sample in drive_samples
        if math.isfinite(sample["probe_angle"])
    ]
    slip_scale_candidates = [
        sample["speed_residual_sq"] / sample["slip_ratio"]
        for sample in drive_samples
        if sample["slip_ratio"] >= args.min_slip_for_scale
        and math.isfinite(sample["speed_residual_sq"])
    ]
    current_excess_values = [
        max(0.0, sample["current_std"] - args.normal_std)
        for sample in drive_samples
        if math.isfinite(sample["current_std"])
    ]
    cov_gain_candidates = []
    for sample in drive_samples:
        current_std = sample["current_std"]
        speed_residual_sq = sample["speed_residual_sq"]
        if not math.isfinite(current_std) or not math.isfinite(speed_residual_sq):
            continue
        excess_std = current_std - args.normal_std
        if excess_std <= 0.0:
            continue
        target_delta = max(speed_residual_sq - args.base_cov, 0.0)
        if target_delta <= 0.0:
            continue
        cov_gain_candidates.append(target_delta / (excess_std**2))

    start_time = samples[0]["t"] if samples else None
    end_time = samples[-1]["t"] if samples else None
    duration = (end_time - start_time) if start_time is not None and end_time is not None else 0.0
    current_stats = compact_stats(stats(current_values))
    traction_stats = compact_stats(stats(traction_values))
    slip_stats = compact_stats(stats(slip_values))
    speed_residual_stats = compact_stats(stats(residual_sq_values))
    probe_stats = compact_stats(stats(probe_values))
    slip_scale_stats = compact_stats(stats(slip_scale_candidates))
    current_excess_stats = compact_stats(stats(current_excess_values))
    cov_gain_stats = compact_stats(stats(cov_gain_candidates))
    rough_quantile_label = quantile_label(args.rough_quantile)
    continuous_max_cov_candidate = None
    if residual_sq_values:
        continuous_max_cov_candidate = round(
            max(
                args.base_cov,
                percentile(residual_sq_values, args.rough_quantile),
            ),
            6,
        )
    current_covariance_replay = replay_current_covariance(drive_samples, args)
    manual_reference = manual_reference_analysis(drive_samples, args)

    result = {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "odom_cov",
            "bag": args.bag,
            "scenario": scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "total_odom_samples": len(samples),
            "used_drive_samples": len(drive_samples),
            "missing_topics": missing_topics,
        },
        "filters": {
            "drive_source": args.drive_source,
            "cmd_vel_interpolation": "zero_order_hold",
            "min_cmd_v": args.min_cmd_v,
            "max_abs_cmd_w": args.max_abs_cmd_w,
            "min_wheel_speed": args.min_wheel_speed,
            "current_window": args.current_window,
            "min_slip_for_scale": args.min_slip_for_scale,
            "base_cov": args.base_cov,
            "normal_std": args.normal_std,
            "rough_quantile": args.rough_quantile,
        },
        "statistics": {
            "current_std": current_stats,
            "current_excess_std": current_excess_stats,
            "traction_efficiency": traction_stats,
            "slip_ratio": slip_stats,
            "speed_residual_sq": speed_residual_stats,
            "probe_angle_deg": probe_stats,
            "slip_cov_scale_candidates": slip_scale_stats,
            "cov_gain_candidates": cov_gain_stats,
        },
        "recommendations": {
            "odom_covariance": {
                "base_cov_candidate": speed_residual_stats["p90"],
                "base_cov_candidate_unit": "(m/s)^2",
                "base_cov_candidate_source": "speed_residual_sq_p90",
                "normal_current_std": current_stats["p95"],
                "normal_traction_efficiency_p10": traction_stats["p10"],
                "continuous_max_cov_candidate": continuous_max_cov_candidate,
                "continuous_max_cov_candidate_unit": "(m/s)^2",
                "continuous_max_cov_candidate_source": (
                    f"speed_residual_sq_{rough_quantile_label}"
                ),
                "cov_gain_candidate_low_confidence": cov_gain_stats["median"],
                "cov_gain_candidate_unit": "(m/s)^2/current_std^2",
                "cov_gain_candidate_source": (
                    "median((speed_residual_sq - base_cov) / "
                    "(current_std - normal_std)^2)"
                ),
                "cov_gain_fit_warning": (
                    "Current covariance uses +1.0 raw_delta bias and continuous "
                    "mode clamps at continuous_max_cov; treat this as a sweep seed."
                ),
                "slip_cov_scale_candidate": slip_scale_stats["p90"],
            },
            "probe": {},
        },
        "current_covariance_replay": current_covariance_replay,
    }
    if manual_reference:
        result["manual_reference"] = manual_reference
        manual_rec = manual_reference.get("recommendations", {})
        if manual_rec:
            result["recommendations"]["odom_covariance"][
                "base_cov_candidate_from_manual_reference"
            ] = manual_rec.get("base_cov_candidate_from_manual_reference")
            result["recommendations"]["odom_covariance"][
                "base_cov_candidate_from_manual_reference_source"
            ] = manual_rec.get("base_cov_candidate_source")

    probe_median = compact_stats(stats(probe_values))["median"]
    if scenario in ("normal", "hard"):
        result["recommendations"]["probe"]["hard_angle_deg"] = probe_median
    elif scenario in ("soft", "mud", "mudflat"):
        result["recommendations"]["probe"]["soft_angle_deg"] = probe_median
    elif scenario == "contact":
        result["recommendations"]["probe"]["contact_angle_deg"] = probe_median

    return result


def estimate_probe_params(records, scenario, args, missing_topics):
    probe_records = records.get("probe", [])
    probe_values = [
        record["probe_angle"]
        for record in probe_records
        if math.isfinite(record["probe_angle"])
    ]
    probe_stats = compact_stats(stats(probe_values))
    start_time = probe_records[0]["t"] if probe_records else None
    end_time = probe_records[-1]["t"] if probe_records else None
    duration = (end_time - start_time) if start_time is not None and end_time is not None else 0.0

    result = {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "probe",
            "bag": args.bag,
            "scenario": scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "total_probe_samples": len(probe_records),
            "missing_topics": missing_topics,
        },
        "statistics": {
            "probe_angle_deg": probe_stats,
        },
        "recommendations": {
            "probe": {},
        },
    }

    probe_median = probe_stats["median"]
    if scenario in ("normal", "hard"):
        result["recommendations"]["probe"]["hard_angle_deg"] = probe_median
    elif scenario in ("soft", "mud", "mudflat"):
        result["recommendations"]["probe"]["soft_angle_deg"] = probe_median
    elif scenario == "contact":
        result["recommendations"]["probe"]["contact_angle_deg"] = probe_median

    return result


def estimate_imu_params(records, args, missing_topics):
    imu_records = records.get("imu", [])
    duration = (
        imu_records[-1]["t"] - imu_records[0]["t"]
        if len(imu_records) >= 2
        else 0.0
    )
    angular_fields = ("av_x", "av_y", "av_z")
    linear_fields = ("la_x", "la_y", "la_z")

    angular_stats = {
        field: compact_stats(stats([record[field] for record in imu_records]))
        for field in angular_fields
    }
    linear_stats = {
        field: compact_stats(stats([record[field] for record in imu_records]))
        for field in linear_fields
    }
    quat_norm_stats = compact_stats(
        stats([record["quat_norm"] for record in imu_records])
    )
    angular_covariance = [
        sample_variance_candidate([record[field] for record in imu_records])
        for field in angular_fields
    ]
    linear_acceleration_covariance = [
        sample_variance_candidate([record[field] for record in imu_records])
        for field in linear_fields
    ]
    confidence = confidence_from_count(len(imu_records))
    if args.scenario not in ("static", "rotation"):
        confidence = "low" if confidence != "insufficient" else confidence

    return {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "imu",
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "total_imu_samples": len(imu_records),
            "missing_topics": missing_topics,
        },
        "status": "ok" if len(imu_records) >= 2 else "insufficient_data",
        "statistics": {
            "angular_velocity_radps": angular_stats,
            "linear_acceleration_mps2": linear_stats,
            "orientation_quaternion_norm": quat_norm_stats,
        },
        "recommendations": {
            "imu_measurement_covariance": {
                "angular_velocity_covariance": candidate_block(
                    angular_covariance,
                    "sample_variance_of_imu_angular_velocity",
                    len(imu_records),
                    "rad^2/s^2",
                    confidence,
                    "Use static bags for noise and rotation-labeled bags for yaw-rate validation.",
                ),
                "ekf_used_yaw_rate_covariance_z": candidate_block(
                    angular_covariance[2],
                    "sample_variance_of_imu_angular_velocity_z",
                    len(imu_records),
                    "rad^2/s^2",
                    confidence,
                ),
                "linear_acceleration_covariance": candidate_block(
                    linear_acceleration_covariance,
                    "sample_variance_of_imu_linear_acceleration",
                    len(imu_records),
                    "m^2/s^4",
                    confidence,
                    "Current ekf.yaml does not fuse linear acceleration.",
                ),
            },
        },
        "notes": [
            "The current EKF config fuses only IMU yaw angular velocity.",
            "Do not replace orientation covariance from this mode unless EKF orientation fusion is enabled.",
        ],
    }


def estimate_gps_params(records, args, missing_topics):
    gps_fix_records = records.get("gps_fix", [])
    gps_vel_records = records.get("gps_vel", [])
    gps_velocity_odom_records = records.get("gps_velocity_odom", [])
    odom_gps_records = records.get("odom_gps", [])
    all_times = [
        record["t"]
        for group in (
            gps_fix_records,
            gps_vel_records,
            gps_velocity_odom_records,
            odom_gps_records,
        )
        for record in group
    ]
    duration = max(all_times) - min(all_times) if all_times else 0.0

    gps_local = local_xy_from_gps_fix(gps_fix_records)
    local_x = [record["x"] for record in gps_local]
    local_y = [record["y"] for record in gps_local]
    receiver_cov_x = [record["cov_x"] for record in gps_fix_records]
    receiver_cov_y = [record["cov_y"] for record in gps_fix_records]
    receiver_cov_z = [record["cov_z"] for record in gps_fix_records]
    gps_speed = [record["gps_speed"] for record in gps_vel_records]
    gps_velocity_odom_v = [
        record["gps_velocity_odom_v"] for record in gps_velocity_odom_records
    ]
    gps_velocity_odom_cov = [
        record["twist_cov_x"] for record in gps_velocity_odom_records
    ]
    odom_gps_x = [record["x"] for record in odom_gps_records]
    odom_gps_y = [record["y"] for record in odom_gps_records]

    static_position_confidence = confidence_from_count(len(gps_local))
    if args.scenario != "static":
        static_position_confidence = (
            "low"
            if static_position_confidence != "insufficient"
            else static_position_confidence
        )

    speed_source = "sample_variance_of_gps_velocity_odom_vx"
    speed_values = gps_velocity_odom_v
    if len(speed_values) < 2:
        speed_source = "sample_variance_of_raw_gps_speed"
        speed_values = gps_speed

    return {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "gps",
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "missing_topics": missing_topics,
        },
        "status": "ok" if all_times else "insufficient_data",
        "sample_counts": {
            "gps_fix": len(gps_fix_records),
            "gps_vel": len(gps_vel_records),
            "gps_velocity_odom": len(gps_velocity_odom_records),
            "odom_gps": len(odom_gps_records),
        },
        "statistics": {
            "navsatfix_position_covariance": {
                "x": compact_stats(stats(receiver_cov_x)),
                "y": compact_stats(stats(receiver_cov_y)),
                "z": compact_stats(stats(receiver_cov_z)),
            },
            "gps_fix_local_position_m": {
                "x": compact_stats(stats(local_x)),
                "y": compact_stats(stats(local_y)),
            },
            "odometry_gps_position_m": {
                "x": compact_stats(stats(odom_gps_x)),
                "y": compact_stats(stats(odom_gps_y)),
            },
            "gps_speed_mps": compact_stats(stats(gps_speed)),
            "gps_velocity_odom_vx_mps": compact_stats(stats(gps_velocity_odom_v)),
            "gps_velocity_odom_twist_cov_x": compact_stats(
                stats(gps_velocity_odom_cov)
            ),
        },
        "recommendations": {
            "gps_measurement_covariance": {
                "navsatfix_observed_static_position_covariance_xy": candidate_block(
                    [
                        sample_variance_candidate(local_x),
                        sample_variance_candidate(local_y),
                    ],
                    "sample_variance_of_gps_fix_localized_lat_lon",
                    len(gps_local),
                    "m^2",
                    static_position_confidence,
                    "Best interpreted from static bags with stable fix status.",
                ),
                "navsatfix_receiver_covariance_xy_median": candidate_block(
                    [
                        compact_stats(stats(receiver_cov_x))["median"],
                        compact_stats(stats(receiver_cov_y))["median"],
                    ],
                    "median_of_navsatfix_position_covariance",
                    len(gps_fix_records),
                    "m^2",
                    confidence_from_count(len(gps_fix_records)),
                ),
                "gps_velocity_speed_variance": candidate_block(
                    sample_variance_candidate(speed_values),
                    speed_source,
                    len(speed_values),
                    "m^2/s^2",
                    confidence_from_count(len(speed_values)),
                    "Use a static or steady selected window before changing speed_variance.",
                ),
            },
        },
        "notes": [
            "For moving bags, raw variation mixes sensor noise with real acceleration.",
            "Use --start/--end to isolate static or steady-speed windows.",
        ],
    }


def aligned_residuals(records, left_key, left_field, right_key, right_field):
    left_records = records.get(left_key, [])
    right_records = records.get(right_key, [])
    if not left_records or not right_records:
        return []
    target_times = [record["t"] for record in left_records]
    right_values = interp_series(right_records, right_field, target_times)
    residuals = []
    for record, right_value in zip(left_records, right_values):
        left_value = safe_float(record.get(left_field))
        if math.isfinite(left_value) and math.isfinite(right_value):
            residuals.append(left_value - right_value)
    return residuals


def process_candidate_from_residuals(residuals, source, unit, confidence=None):
    samples = len(finite_values(residuals))
    candidate = sample_variance_candidate(residuals)
    if candidate is None:
        candidate = squared_residual_candidate(residuals)
    return candidate_block(
        candidate,
        source,
        samples,
        unit,
        confidence or confidence_from_count(samples),
    )


def estimate_ekf_process_params(records, args, missing_topics):
    odom_records = records.get("odom", [])
    ekf_records = records.get("ekf", [])
    duration = (
        odom_records[-1]["t"] - odom_records[0]["t"]
        if len(odom_records) >= 2
        else 0.0
    )

    vx_residuals = aligned_residuals(
        records,
        "odom",
        "wheel_v",
        "gps_velocity_odom",
        "gps_velocity_odom_v",
    )
    vx_source = "wheel_odom_vx_minus_gps_velocity_odom_vx"
    vx_confidence = (
        "medium"
        if len(vx_residuals) >= 30
        else confidence_from_count(len(vx_residuals))
    )
    if not vx_residuals:
        vx_residuals = aligned_residuals(
            records,
            "odom",
            "wheel_speed",
            "ekf",
            "ekf_speed",
        )
        vx_source = "wheel_odom_speed_minus_ekf_speed_low_confidence"
        vx_confidence = "low" if vx_residuals else "insufficient"

    vyaw_residuals = aligned_residuals(records, "odom", "yaw_rate", "imu", "av_z")
    position_x_residuals = median_centered(
        aligned_residuals(records, "odom", "x", "odom_gps", "x")
    )
    position_y_residuals = median_centered(
        aligned_residuals(records, "odom", "y", "odom_gps", "y")
    )
    yaw_residuals = median_centered(
        aligned_residuals(records, "odom", "yaw", "ekf", "yaw")
    )

    return {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "ekf_process",
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "duration_sec": round(duration, 6),
            "missing_topics": missing_topics,
        },
        "status": "ok" if odom_records else "insufficient_data",
        "sample_counts": {
            "odom": len(odom_records),
            "ekf": len(ekf_records),
            "imu": len(records.get("imu", [])),
            "odom_gps": len(records.get("odom_gps", [])),
            "gps_velocity_odom": len(records.get("gps_velocity_odom", [])),
        },
        "statistics": {
            "vx_residual_mps": compact_stats(stats(vx_residuals)),
            "vyaw_residual_radps": compact_stats(stats(vyaw_residuals)),
            "position_x_residual_m_centered": compact_stats(stats(position_x_residuals)),
            "position_y_residual_m_centered": compact_stats(stats(position_y_residuals)),
            "yaw_residual_rad_centered": compact_stats(stats(yaw_residuals)),
        },
        "recommendations": {
            "process_noise_covariance": {
                "state_order": [
                    "x",
                    "y",
                    "z",
                    "roll",
                    "pitch",
                    "yaw",
                    "vx",
                    "vy",
                    "vz",
                    "vroll",
                    "vpitch",
                    "vyaw",
                    "ax",
                    "ay",
                    "az",
                ],
                "diagonal_candidates": {
                    "x": process_candidate_from_residuals(
                        position_x_residuals,
                        "centered_wheel_odom_x_minus_odometry_gps_x",
                        "m^2",
                    ),
                    "y": process_candidate_from_residuals(
                        position_y_residuals,
                        "centered_wheel_odom_y_minus_odometry_gps_y",
                        "m^2",
                    ),
                    "yaw": process_candidate_from_residuals(
                        yaw_residuals,
                        "centered_wheel_odom_yaw_minus_ekf_yaw_low_confidence",
                        "rad^2",
                        "low" if yaw_residuals else "insufficient",
                    ),
                    "vx": process_candidate_from_residuals(
                        vx_residuals,
                        vx_source,
                        "m^2/s^2",
                        vx_confidence,
                    ),
                    "vyaw": process_candidate_from_residuals(
                        vyaw_residuals,
                        "wheel_odom_yaw_rate_minus_imu_yaw_rate",
                        "rad^2/s^2",
                    ),
                },
            },
        },
        "notes": [
            "These candidates estimate model mismatch; they are not sensor measurement covariance.",
            "GPS velocity gives the primary vx reference when a steady selected window is available.",
            "Centered position residuals remove constant frame offset before variance calculation.",
        ],
    }


def estimate_placeholder_params(mode, records, args, missing_topics):
    plan = MODE_PLANS[mode]
    sample_counts = {name: len(values) for name, values in sorted(records.items())}
    return {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": mode,
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "missing_topics": missing_topics,
        },
        "status": plan["status"],
        "reason": plan["reason"],
        "sample_counts": sample_counts,
        "planned_estimates": plan["planned_estimates"],
        "required_next_topics": plan["required_next_topics"],
    }


def topic_keys_for_mode(mode, args):
    keys = list(MODE_TOPIC_KEYS[mode])
    if mode == "odom_cov" and args.drive_source == "odom":
        keys = [key for key in keys if key != "cmd_vel"]
    return tuple(keys)


def mode_topics(mode, args):
    if mode == "all":
        keys = []
        for mode_name in MODE_TOPIC_KEYS:
            keys.extend(topic_keys_for_mode(mode_name, args))
        topic_keys = tuple(dict.fromkeys(keys))
    else:
        topic_keys = topic_keys_for_mode(mode, args)

    topic_values = all_topic_values(args)
    return {key: topic_values[key] for key in topic_keys}


def all_topic_values(args):
    return {
        "cmd_vel": args.topic_cmd_vel,
        "current": args.topic_current,
        "odom": args.topic_odom,
        "ekf": args.topic_ekf,
        "probe": args.topic_probe,
        "imu": args.topic_imu,
        "gps_fix": args.topic_gps_fix,
        "gps_vel": args.topic_gps_vel,
        "odom_gps": args.topic_odom_gps,
        "gps_velocity_odom": args.topic_gps_velocity_odom,
        "reference_marker": args.topic_reference_marker,
    }


def mode_missing_topics(mode, topics, missing_topics, args):
    if mode == "all":
        return missing_topics
    expected = {topics[key] for key in topic_keys_for_mode(mode, args) if key in topics}
    return sorted(expected.intersection(missing_topics))


def estimate_for_mode(mode, records, args, topics, missing_topics):
    missing_for_mode = mode_missing_topics(mode, topics, missing_topics, args)
    if mode == "odom_cov":
        samples = build_aligned_samples(records, args)
        drive_samples = filter_drive_samples(samples, args)
        return estimate_odom_cov_params(
            samples,
            drive_samples,
            args.scenario,
            args,
            missing_for_mode,
        )
    if mode == "probe":
        return estimate_probe_params(records, args.scenario, args, missing_for_mode)
    if mode == "imu":
        return estimate_imu_params(records, args, missing_for_mode)
    if mode == "gps":
        return estimate_gps_params(records, args, missing_for_mode)
    if mode == "ekf_process":
        return estimate_ekf_process_params(records, args, missing_for_mode)
    if mode == "reference_speed":
        return estimate_reference_speed_params(records, args, missing_for_mode)
    if mode == "steady_speed":
        return estimate_steady_speed_params(records, args, missing_for_mode)
    return estimate_placeholder_params(mode, records, args, missing_for_mode)


def estimate_all_modes(records, args, topics, missing_topics):
    result = {
        "metadata": {
            "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
            "mode": "all",
            "bag": args.bag,
            "scenario": args.scenario,
            "start_time_sec": args.start,
            "end_time_sec": args.end,
            "missing_topics": missing_topics,
        },
        "modes": {},
    }
    for mode in MODE_TOPIC_KEYS:
        result["modes"][mode] = estimate_for_mode(mode, records, args, topics, missing_topics)
    return result


def write_yaml(path, data):
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required to write YAML output.") from exc
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump(data, stream, allow_unicode=True, sort_keys=False)


def format_value(value):
    if value is None:
        return "unknown"
    if isinstance(value, float):
        if not math.isfinite(value):
            return "unknown"
        return f"{value:.6g}"
    return str(value)


def write_markdown(path, result):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if "modes" in result:
        lines = [
            "# Experimental Parameter Estimate",
            "",
            "## Run Metadata",
            "",
            f"- bag: `{result['metadata']['bag']}`",
            f"- mode: `{result['metadata']['mode']}`",
            f"- scenario: `{result['metadata']['scenario']}`",
            f"- missing_topics: `{', '.join(result['metadata']['missing_topics']) or 'none'}`",
            "",
        ]
        for mode, mode_result in result["modes"].items():
            lines.extend(markdown_lines_for_result(mode_result, title=f"Mode: {mode}", level=2))
            lines.append("")
        with open(path, "w", encoding="utf-8") as stream:
            stream.write("\n".join(lines).rstrip() + "\n")
        return

    lines = markdown_lines_for_result(result, title="Experimental Parameter Estimate", level=1)
    with open(path, "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")


def attach_steady_speed_plot(result, output_plot):
    if not output_plot:
        return result
    if result.get("metadata", {}).get("mode") != "steady_speed":
        result["plot"] = {
            "status": "unsupported_mode",
            "reason": "output_plot is currently implemented for steady_speed mode only.",
        }
        return result

    series = result.get("plot_series", [])
    if not series:
        result["plot"] = {
            "status": "no_plot_data",
            "path": output_plot,
        }
        return result

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        result["plot"] = {
            "status": "matplotlib_unavailable",
            "path": output_plot,
            "reason": str(exc),
        }
        return result

    os.makedirs(os.path.dirname(os.path.abspath(output_plot)), exist_ok=True)
    time_values = [row["t"] for row in series]
    lines = {
        "cmd_vel": [row.get("cmd_vel") for row in series],
        "wheel_odom": [row.get("wheel_odom") for row in series],
        "ekf": [row.get("ekf") for row in series],
        "gps_velocity_odom": [row.get("gps_velocity_odom") for row in series],
    }

    fig, (series_ax, mean_ax) = plt.subplots(
        2,
        1,
        figsize=(10, 7),
        gridspec_kw={"height_ratios": [3, 1.4]},
    )
    for label, values in lines.items():
        finite_pairs = [
            (t, value)
            for t, value in zip(time_values, values)
            if value is not None and math.isfinite(float(value))
        ]
        if not finite_pairs:
            continue
        series_ax.plot(
            [item[0] for item in finite_pairs],
            [item[1] for item in finite_pairs],
            label=label,
            linewidth=1.7,
        )

    reference = result.get("manual_reference", {}).get("reference")
    reference_speed = safe_float(reference.get("speed_mps")) if reference else float("nan")
    if math.isfinite(reference_speed):
        series_ax.axhline(
            reference_speed,
            linestyle="--",
            color="#111111",
            linewidth=1.2,
            label="stopwatch_reference",
        )

    window = result.get("steady_window", {})
    series_ax.set_title(
        "TARS steady speed comparison"
        f" (target cmd {format_value(window.get('target_cmd_v'))} m/s)"
    )
    series_ax.set_xlabel("bag time (sec)")
    series_ax.set_ylabel("speed (m/s)")
    series_ax.grid(True, alpha=0.3)
    series_ax.legend(loc="best")

    signals = result.get("signals", {})
    mean_items = []
    if math.isfinite(reference_speed):
        mean_items.append(("stopwatch", reference_speed))
    for label, key in (
        ("cmd_vel", "cmd_vel_abs"),
        ("wheel_odom", "wheel_odom_speed"),
        ("gps", "gps_velocity_odom_speed"),
        ("ekf", "ekf_speed"),
    ):
        value = safe_float(signals.get(key, {}).get("mean"))
        if math.isfinite(value):
            mean_items.append((label, value))

    if mean_items:
        labels = [item[0] for item in mean_items]
        values = [item[1] for item in mean_items]
        colors = [
            "#111111" if label == "stopwatch" else "#4c78a8"
            for label in labels
        ]
        bars = mean_ax.bar(labels, values, color=colors)
        mean_ax.set_title("Mean speed over selected steady window")
        mean_ax.set_ylabel("mean speed (m/s)")
        mean_ax.grid(True, axis="y", alpha=0.3)
        top = max(values) if values else 0.0
        mean_ax.set_ylim(0.0, top * 1.20 if top > 0.0 else 1.0)
        for bar, value in zip(bars, values):
            mean_ax.text(
                bar.get_x() + bar.get_width() / 2.0,
                bar.get_height(),
                f"{value:.3f}",
                ha="center",
                va="bottom",
                fontsize=9,
            )
    else:
        mean_ax.text(0.5, 0.5, "No mean values", ha="center", va="center")
        mean_ax.set_axis_off()

    fig.tight_layout()
    fig.savefig(output_plot, dpi=140)
    plt.close(fig)
    result["plot"] = {
        "status": "ok",
        "path": output_plot,
    }
    return result


def format_speed_comparison_cell(item):
    median = item.get("median")
    error = item.get("median_error_mps")
    if median is None:
        return "unknown"
    return f"{format_value(median)} / {format_value(error)}"


def markdown_nested_lines(data, indent=0):
    lines = []
    prefix = "  " * indent
    if isinstance(data, dict):
        for key, value in data.items():
            if isinstance(value, dict):
                lines.append(f"{prefix}- {key}:")
                lines.extend(markdown_nested_lines(value, indent + 1))
            else:
                lines.append(f"{prefix}- {key}: `{format_value(value)}`")
    elif isinstance(data, list):
        lines.append(f"{prefix}- `{format_value(data)}`")
    else:
        lines.append(f"{prefix}- `{format_value(data)}`")
    return lines


def markdown_lines_for_covariance_result(result, title, level):
    prefix = "#" * level
    metadata = result["metadata"]
    lines = [
        f"{prefix} {title}",
        "",
        "## Run Metadata" if level == 1 else f"{prefix}# Run Metadata",
        "",
        f"- bag: `{metadata['bag']}`",
        f"- mode: `{metadata['mode']}`",
        f"- scenario: `{metadata['scenario']}`",
        f"- duration_sec: `{format_value(metadata.get('duration_sec'))}`",
        f"- status: `{result.get('status', 'ok')}`",
        f"- missing_topics: `{', '.join(metadata['missing_topics']) or 'none'}`",
        "",
    ]
    if result.get("sample_counts"):
        lines.extend(
            [
                "## Sample Counts" if level == 1 else f"{prefix}# Sample Counts",
                "",
            ]
        )
        lines.extend(markdown_nested_lines(result["sample_counts"]))
        lines.append("")

    lines.extend(
        [
            "## Recommendations" if level == 1 else f"{prefix}# Recommendations",
            "",
        ]
    )
    lines.extend(markdown_nested_lines(result.get("recommendations", {})))

    if result.get("statistics"):
        lines.extend(
            [
                "",
                "## Statistics" if level == 1 else f"{prefix}# Statistics",
                "",
            ]
        )
        lines.extend(markdown_nested_lines(result["statistics"]))

    notes = result.get("notes", [])
    if notes:
        lines.extend(
            [
                "",
                "## Notes" if level == 1 else f"{prefix}# Notes",
                "",
            ]
        )
        lines.extend(f"- {note}" for note in notes)
    return lines


def markdown_lines_for_reference_speed_result(result, title, level):
    prefix = "#" * level
    metadata = result["metadata"]
    lines = [
        f"{prefix} {title}",
        "",
        "## Run Metadata" if level == 1 else f"{prefix}# Run Metadata",
        "",
        f"- bag: `{metadata['bag']}`",
        f"- mode: `{metadata['mode']}`",
        f"- scenario: `{metadata['scenario']}`",
        f"- duration_sec: `{format_value(metadata['duration_sec'])}`",
        f"- missing_topics: `{', '.join(metadata['missing_topics']) or 'none'}`",
        f"- status: `{result['status']}`",
        "",
        "## Reference Configuration" if level == 1 else f"{prefix}# Reference Configuration",
        "",
        f"- marker_topic: `{result['reference_configuration']['marker_topic']}`",
        f"- accepted_keys: `{result['reference_configuration']['accepted_keys']}`",
        f"- time_alignment: {result['reference_configuration']['time_alignment']}",
        "",
    ]

    if result["status"] != "ok":
        lines.extend(
            [
                "## Reason" if level == 1 else f"{prefix}# Reason",
                "",
                f"- {result.get('reason', 'insufficient data')}",
            ]
        )
        return lines

    lines.extend(
        [
            "## Summary" if level == 1 else f"{prefix}# Summary",
            "",
            f"- reference_speed_mps_median: `{format_value(result['summary']['reference_speed_mps']['median'])}`",
            f"- ekf_median_error_mps_median: `{format_value(result['summary']['ekf_median_error_mps']['median'])}`",
            (
                "- gps_velocity_odom_median_error_mps_median: "
                f"`{format_value(result['summary']['gps_velocity_odom_median_error_mps']['median'])}`"
            ),
            f"- wheel_odom_median_error_mps_median: `{format_value(result['summary']['wheel_odom_median_error_mps']['median'])}`",
            "",
            "## Window Comparison" if level == 1 else f"{prefix}# Window Comparison",
            "",
            "Signal cells show `median / median_error_mps` relative to manual marker speed.",
            "",
            "| window | segment | distance_m | elapsed_sec | reference_speed_mps | cmd_vel | wheel_odom | ekf | gps_velocity_odom |",
            "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for item in result["windows"]:
        signals = item["signals"]
        lines.append(
            f"| {item['window_index']} | {item['start_label']}->{item['end_label']} | "
            f"{format_value(item['distance_m'])} | {format_value(item['elapsed_sec'])} | "
            f"{format_value(item['reference_speed_mps'])} | "
            f"{format_speed_comparison_cell(signals['cmd_vel_linear_x'])} | "
            f"{format_speed_comparison_cell(signals['wheel_odom_speed'])} | "
            f"{format_speed_comparison_cell(signals['ekf_speed'])} | "
            f"{format_speed_comparison_cell(signals['gps_velocity_odom_speed'])} |"
        )

    lines.extend(
        [
            "",
            "## Notes" if level == 1 else f"{prefix}# Notes",
            "",
            "- Reference speed is the distance between two manual line markers divided by rosbag timestamp difference.",
            "- EKF speed is `/odometry/filtered` speed over the same anchored window.",
            "- Use repeated runs before changing EKF covariance values.",
        ]
    )
    return lines


def markdown_lines_for_steady_speed_result(result, title, level):
    prefix = "#" * level
    metadata = result["metadata"]
    lines = [
        f"{prefix} {title}",
        "",
        "## Run Metadata" if level == 1 else f"{prefix}# Run Metadata",
        "",
        f"- bag: `{metadata['bag']}`",
        f"- mode: `{metadata['mode']}`",
        f"- scenario: `{metadata['scenario']}`",
        f"- duration_sec: `{format_value(metadata['duration_sec'])}`",
        f"- missing_topics: `{', '.join(metadata['missing_topics']) or 'none'}`",
        f"- status: `{result['status']}`",
        "",
        "## Steady Window" if level == 1 else f"{prefix}# Steady Window",
        "",
    ]
    lines.extend(markdown_nested_lines(result.get("steady_window", {})))

    reference = result.get("manual_reference", {})
    lines.extend(
        [
            "",
            "## Manual Stopwatch Reference" if level == 1 else f"{prefix}# Manual Stopwatch Reference",
            "",
        ]
    )
    lines.extend(markdown_nested_lines(reference))

    lines.extend(
        [
            "",
            "## Signal Comparison" if level == 1 else f"{prefix}# Signal Comparison",
            "",
            "Signal cells show `mean / median / mean_error_mps / median_error_mps` relative to stopwatch speed.",
            "",
            "| signal | count | mean | median | p10 | p90 | mean_error_mps | median_error_mps |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for name, item in result.get("signals", {}).items():
        lines.append(
            f"| {name} | {format_value(item.get('count'))} | "
            f"{format_value(item.get('mean'))} | {format_value(item.get('median'))} | "
            f"{format_value(item.get('p10'))} | {format_value(item.get('p90'))} | "
            f"{format_value(item.get('mean_error_mps'))} | "
            f"{format_value(item.get('median_error_mps'))} |"
        )

    plot = result.get("plot")
    if plot:
        lines.extend(
            [
                "",
                "## Plot" if level == 1 else f"{prefix}# Plot",
                "",
            ]
        )
        lines.extend(markdown_nested_lines(plot))

    notes = result.get("notes", [])
    if notes:
        lines.extend(
            [
                "",
                "## Notes" if level == 1 else f"{prefix}# Notes",
                "",
            ]
        )
        lines.extend(f"- {note}" for note in notes)
    return lines


def markdown_lines_for_result(result, title, level):
    prefix = "#" * level
    metadata = result["metadata"]

    if result.get("status") == "not_implemented":
        return [
            f"{prefix} {title}",
            "",
            "### Status" if level <= 2 else f"{prefix}# Status",
            "",
            f"- mode: `{metadata['mode']}`",
            f"- status: `{result['status']}`",
            f"- reason: {result['reason']}",
            f"- missing_topics: `{', '.join(metadata['missing_topics']) or 'none'}`",
            "",
            "### Planned Estimates" if level <= 2 else f"{prefix}# Planned Estimates",
            "",
            *[f"- `{item}`" for item in result["planned_estimates"]],
            "",
            "### Required Next Topics" if level <= 2 else f"{prefix}# Required Next Topics",
            "",
            *[f"- `{item}`" for item in result["required_next_topics"]],
        ]

    if metadata.get("mode") == "reference_speed":
        return markdown_lines_for_reference_speed_result(result, title, level)

    if metadata.get("mode") == "steady_speed":
        return markdown_lines_for_steady_speed_result(result, title, level)

    if metadata.get("mode") in ("imu", "gps", "ekf_process"):
        return markdown_lines_for_covariance_result(result, title, level)

    if metadata.get("mode") == "probe":
        item = result["statistics"]["probe_angle_deg"]
        lines = [
            f"{prefix} {title}",
            "",
            "## Run Metadata" if level == 1 else f"{prefix}# Run Metadata",
            "",
            f"- bag: `{metadata['bag']}`",
            f"- mode: `{metadata['mode']}`",
            f"- scenario: `{metadata['scenario']}`",
            f"- duration_sec: `{format_value(metadata['duration_sec'])}`",
            f"- total_probe_samples: `{metadata['total_probe_samples']}`",
            f"- missing_topics: `{', '.join(metadata['missing_topics']) or 'none'}`",
            "",
            "## Probe Angle Statistics" if level == 1 else f"{prefix}# Probe Angle Statistics",
            "",
            "| signal | count | median | p10 | p90 | p95 |",
            "| --- | ---: | ---: | ---: | ---: | ---: |",
            (
                f"| probe_angle_deg | {item['count']} | {format_value(item['median'])} | "
                f"{format_value(item['p10'])} | {format_value(item['p90'])} | "
                f"{format_value(item['p95'])} |"
            ),
            "",
            "## Recommendations" if level == 1 else f"{prefix}# Recommendations",
            "",
        ]
        for key, value in result["recommendations"]["probe"].items():
            lines.append(f"- {key}: `{format_value(value)}`")
        if not result["recommendations"]["probe"]:
            lines.append("- no scenario-specific probe recommendation")
        return lines

    stats_block = result["statistics"]
    rec = result["recommendations"]
    lines = [
        f"{prefix} {title}",
        "",
        "## Run Metadata" if level == 1 else f"{prefix}# Run Metadata",
        "",
        f"- bag: `{result['metadata']['bag']}`",
        f"- mode: `{result['metadata'].get('mode', 'odom_cov')}`",
        f"- scenario: `{result['metadata']['scenario']}`",
        f"- duration_sec: `{format_value(result['metadata']['duration_sec'])}`",
        f"- total_odom_samples: `{result['metadata']['total_odom_samples']}`",
        f"- used_drive_samples: `{result['metadata']['used_drive_samples']}`",
        f"- drive_source: `{result['filters']['drive_source']}`",
        f"- cmd_vel_interpolation: `{result['filters']['cmd_vel_interpolation']}`",
        f"- missing_topics: `{', '.join(result['metadata']['missing_topics']) or 'none'}`",
        "",
        "## Key Statistics" if level == 1 else f"{prefix}# Key Statistics",
        "",
        "| signal | count | median | p10 | p90 | p95 |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]

    for name in (
        "current_std",
        "current_excess_std",
        "traction_efficiency",
        "slip_ratio",
        "speed_residual_sq",
        "probe_angle_deg",
        "slip_cov_scale_candidates",
        "cov_gain_candidates",
    ):
        item = stats_block[name]
        lines.append(
            f"| {name} | {item['count']} | {format_value(item['median'])} | "
            f"{format_value(item['p10'])} | {format_value(item['p90'])} | "
            f"{format_value(item['p95'])} |"
        )

    lines.extend(
        [
            "",
            "## Recommendations" if level == 1 else f"{prefix}# Recommendations",
            "",
            f"- base_cov_candidate: `{format_value(rec['odom_covariance']['base_cov_candidate'])}`",
            f"- base_cov_candidate_unit: `{rec['odom_covariance']['base_cov_candidate_unit']}`",
            f"- base_cov_candidate_source: `{rec['odom_covariance']['base_cov_candidate_source']}`",
            f"- normal_current_std: `{format_value(rec['odom_covariance']['normal_current_std'])}`",
            f"- normal_traction_efficiency_p10: `{format_value(rec['odom_covariance']['normal_traction_efficiency_p10'])}`",
            f"- continuous_max_cov_candidate: `{format_value(rec['odom_covariance']['continuous_max_cov_candidate'])}`",
            f"- continuous_max_cov_candidate_unit: `{rec['odom_covariance']['continuous_max_cov_candidate_unit']}`",
            f"- continuous_max_cov_candidate_source: `{rec['odom_covariance']['continuous_max_cov_candidate_source']}`",
            f"- cov_gain_candidate_low_confidence: `{format_value(rec['odom_covariance']['cov_gain_candidate_low_confidence'])}`",
            f"- cov_gain_candidate_unit: `{rec['odom_covariance']['cov_gain_candidate_unit']}`",
            f"- cov_gain_candidate_source: `{rec['odom_covariance']['cov_gain_candidate_source']}`",
            f"- cov_gain_fit_warning: {rec['odom_covariance']['cov_gain_fit_warning']}",
            f"- slip_cov_scale_candidate: `{format_value(rec['odom_covariance']['slip_cov_scale_candidate'])}`",
        ]
    )
    for key, value in rec["probe"].items():
        lines.append(f"- {key}: `{format_value(value)}`")

    manual_reference = result.get("manual_reference")
    if manual_reference:
        manual_heading = (
            "## Manual Stopwatch Reference"
            if level == 1
            else f"{prefix}# Manual Stopwatch Reference"
        )
        lines.extend(
            [
                "",
                manual_heading,
                "",
            ]
        )
        lines.extend(markdown_nested_lines(manual_reference))

    replay = result.get("current_covariance_replay", {})
    replay_summary = replay.get("summary", {})
    replay_stats = replay.get("statistics", {})
    if replay_summary:
        dynamic_cov_stats = replay_stats.get("dynamic_cov", {})
        lines.extend(
            [
                "",
                "## Current Covariance Replay" if level == 1 else f"{prefix}# Current Covariance Replay",
                "",
                f"- replay_samples: `{replay_summary['replay_samples']}`",
                f"- mode_counts: `{replay_summary['mode_counts']}`",
                f"- mode_durations_sec: `{replay_summary['mode_durations_sec']}`",
                f"- baseline_update_reasons: `{replay_summary['baseline_update_reasons']}`",
                f"- final_state: `{replay_summary['final_state']}`",
                f"- dynamic_cov_max: `{format_value(dynamic_cov_stats.get('max'))}`",
            ]
        )

    lines.extend(
        [
            "",
            "## Notes" if level == 1 else f"{prefix}# Notes",
            "",
            "- Treat these values as candidates, not final controller constants.",
            "- Estimate hard/soft/contact probe angles from separate labeled bags.",
            "- Compare repeated runs before changing robot control parameters.",
        ]
    )

    return lines


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Estimate TARS experimental parameters from rosbag2 data."
    )
    parser.add_argument("--bag", required=True, help="rosbag2 URI or sqlite3 .db3 path")
    parser.add_argument(
        "--mode",
        default="odom_cov",
        choices=MODES,
        help="Estimator mode to run. Use 'all' to run every available mode.",
    )
    parser.add_argument(
        "--scenario",
        default="normal",
        choices=(
            "normal",
            "hard",
            "soft",
            "mud",
            "mudflat",
            "contact",
            "slip",
            "mixed",
            "static",
            "rotation",
            "straight",
        ),
        help="Label for the tested condition.",
    )
    parser.add_argument("--start", type=float, default=None, help="Start time in bag-relative seconds")
    parser.add_argument("--end", type=float, default=None, help="End time in bag-relative seconds")
    parser.add_argument("--output-yaml", default=None, help="Path for estimated YAML output")
    parser.add_argument("--output-md", default=None, help="Path for Markdown report output")
    parser.add_argument("--output-plot", default=None, help="Path for steady_speed PNG plot output")
    parser.add_argument("--min-cmd-v", type=float, default=0.05)
    parser.add_argument("--max-abs-cmd-w", type=float, default=0.03)
    parser.add_argument("--min-wheel-speed", type=float, default=0.02)
    parser.add_argument(
        "--steady-skip-sec",
        type=float,
        default=1.0,
        help="Seconds to skip after the first drive sample before steady_speed analysis.",
    )
    parser.add_argument(
        "--steady-accel-mode",
        choices=("auto", "manual"),
        default="auto",
        help="Acceleration exclusion mode for steady_speed analysis.",
    )
    parser.add_argument(
        "--steady-stability-window-sec",
        type=float,
        default=1.0,
        help="Window length used to detect stable wheel odom speed in auto mode.",
    )
    parser.add_argument(
        "--steady-slope-threshold",
        type=float,
        default=0.02,
        help="Maximum abs wheel speed slope in m/s^2 for auto steady detection.",
    )
    parser.add_argument(
        "--cmd-hold-tolerance",
        type=float,
        default=0.01,
        help="Allowed /cmd_vel.linear.x deviation from the steady target in m/s.",
    )
    parser.add_argument(
        "--steady-target-cmd-v",
        type=float,
        default=None,
        help="Optional target /cmd_vel.linear.x for steady_speed mode.",
    )
    parser.add_argument("--current-window", type=int, default=10)
    parser.add_argument("--min-slip-for-scale", type=float, default=0.05)
    parser.add_argument("--base-cov", type=float, default=0.0018)
    parser.add_argument("--normal-std", type=float, default=60.0)
    parser.add_argument("--rough-quantile", type=float, default=0.90)
    parser.add_argument("--cov-gain", type=float, default=5.0)
    parser.add_argument("--terrain-samples", type=int, default=4)
    parser.add_argument("--continuous-max-cov", type=float, default=0.5)
    parser.add_argument("--baseline-alpha", type=float, default=0.01)
    parser.add_argument("--baseline-margin", type=float, default=1.5)
    parser.add_argument("--baseline-max-std", type=float, default=120.0)
    parser.add_argument("--baseline-std-step-limit", type=float, default=2.0)
    parser.add_argument("--baseline-min-cmd-v", type=float, default=0.05)
    parser.add_argument("--baseline-max-cmd-w", type=float, default=0.03)
    parser.add_argument("--baseline-min-wheel-speed", type=float, default=0.03)
    parser.add_argument("--shock-std-step", type=float, default=3.0)
    parser.add_argument("--shock-ratio", type=float, default=1.8)
    parser.add_argument("--max-cov", type=float, default=99.0)
    parser.add_argument(
        "--manual-reference-distance-m",
        type=float,
        default=0.5,
        help="Stopwatch reference distance in meters. Default is 0.5.",
    )
    parser.add_argument(
        "--manual-reference-elapsed-sec",
        type=float,
        default=None,
        help=(
            "Stopwatch elapsed seconds for the manual reference distance. "
            "For 0.5 m in 3.2 s, pass 3.2."
        ),
    )
    parser.add_argument(
        "--manual-reference-time-uncertainty-sec",
        type=float,
        default=0.1,
        help="Estimated human stopwatch timing uncertainty in seconds.",
    )
    parser.add_argument(
        "--prompt-manual-reference",
        action="store_true",
        help=(
            "Prompt in the terminal for stopwatch elapsed seconds after the "
            "rosbag is read."
        ),
    )
    parser.add_argument(
        "--drive-source",
        choices=("cmd_hold", "odom"),
        default="cmd_hold",
        help=(
            "Drive segment filter source. 'cmd_hold' treats /cmd_vel as a latched "
            "command and excludes samples before the first recorded command. "
            "'odom' ignores /cmd_vel and filters only by wheel speed."
        ),
    )
    parser.add_argument("--topic-cmd-vel", default=DEFAULT_TOPICS["cmd_vel"])
    parser.add_argument("--topic-current", default=DEFAULT_TOPICS["current"])
    parser.add_argument("--topic-odom", default=DEFAULT_TOPICS["odom"])
    parser.add_argument("--topic-ekf", default=DEFAULT_TOPICS["ekf"])
    parser.add_argument("--topic-probe", default=DEFAULT_TOPICS["probe"])
    parser.add_argument("--topic-imu", default=DEFAULT_TOPICS["imu"])
    parser.add_argument("--topic-gps-fix", default=DEFAULT_TOPICS["gps_fix"])
    parser.add_argument("--topic-gps-vel", default=DEFAULT_TOPICS["gps_vel"])
    parser.add_argument("--topic-odom-gps", default=DEFAULT_TOPICS["odom_gps"])
    parser.add_argument("--topic-gps-velocity-odom", default=DEFAULT_TOPICS["gps_velocity_odom"])
    parser.add_argument("--topic-reference-marker", default=DEFAULT_TOPICS["reference_marker"])
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv or sys.argv[1:])
    if args.current_window < 2:
        raise SystemExit("--current-window must be >= 2")
    if args.terrain_samples < 1:
        raise SystemExit("--terrain-samples must be >= 1")
    if not 0.0 < args.rough_quantile <= 1.0:
        raise SystemExit("--rough-quantile must be in the range (0, 1]")
    if args.manual_reference_time_uncertainty_sec < 0.0:
        raise SystemExit("--manual-reference-time-uncertainty-sec must be >= 0")
    if args.steady_skip_sec < 0.0:
        raise SystemExit("--steady-skip-sec must be >= 0")
    if args.steady_stability_window_sec <= 0.0:
        raise SystemExit("--steady-stability-window-sec must be > 0")
    if args.steady_slope_threshold <= 0.0:
        raise SystemExit("--steady-slope-threshold must be > 0")
    if args.cmd_hold_tolerance <= 0.0:
        raise SystemExit("--cmd-hold-tolerance must be > 0")

    topics = mode_topics(args.mode, args)

    records, missing_topics = read_bag(args.bag, topics)
    records = cut_records(records, args.start, args.end)
    args.manual_reference = resolve_manual_reference(args)
    if args.mode == "all":
        result = estimate_all_modes(records, args, topics, missing_topics)
    else:
        result = estimate_for_mode(args.mode, records, args, topics, missing_topics)
    result = attach_steady_speed_plot(result, args.output_plot)

    if args.output_yaml:
        write_yaml(args.output_yaml, result)
    if args.output_md:
        write_markdown(args.output_md, result)

    if not args.output_yaml and not args.output_md:
        try:
            import yaml
        except ImportError:
            print(result)
        else:
            print(yaml.safe_dump(result, allow_unicode=True, sort_keys=False))


if __name__ == "__main__":
    main()
