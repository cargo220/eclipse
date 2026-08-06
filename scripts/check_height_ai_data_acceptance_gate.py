#!/usr/bin/env python3
"""Check whether aggregate height AI dataset reports pass a minimum data gate.

The gate consumes aggregate JSON reports from the existing audit -> converter
-> quality report -> split baseline flow. It does not read raw JSONL rows,
connect to ROS, touch robot hardware, train policies, or download assets.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


GATE_VERSION = "height-ai-data-acceptance-v0"
MIN_SPLIT_FRAME_COUNT = 2
MIN_EPISODE_COUNT = 1
WARN_MIN_TRAIN_FRAMES = 2
WARN_MIN_EVAL_FRAMES = 2
EXPECTED_SPLIT_RULE = "chronological_tail_holdout"

OUTCOME_TARGET_NAMES = [
    "delta_ekf_speed",
    "delta_wheel_odom_speed",
    "delta_traction_efficiency",
    "delta_current_std_avg",
    "delta_height_current_down_mm",
    "delta_probe_angle",
]

STATUS_RANK = {"pass": 0, "warning": 1, "fail": 2}


def json_safe_int(value: Any) -> int | None:
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, int):
        return value
    if isinstance(value, float) and math.isfinite(value):
        return int(value)
    return None


def json_safe_float(value: Any) -> float | None:
    if isinstance(value, bool):
        return float(value)
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def int_value(value: Any, default: int = 0) -> int:
    number = json_safe_int(value)
    return default if number is None else number


def dict_value(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}


def list_value(value: Any) -> list[Any]:
    return value if isinstance(value, list) else []


def finite_metric(report: dict[str, Any], key: str) -> bool:
    return json_safe_float(report.get(key)) is not None


def criterion(name: str, status: str, summary: str, evidence: dict[str, Any]) -> dict[str, Any]:
    if status not in STATUS_RANK:
        raise ValueError(f"unknown gate status: {status}")
    return {
        "name": name,
        "status": status,
        "summary": summary,
        "evidence": evidence,
    }


def combine_status(criteria: list[dict[str, Any]]) -> str:
    if not criteria:
        return "fail"
    rank = max(STATUS_RANK[str(item["status"])] for item in criteria)
    for status, status_rank in STATUS_RANK.items():
        if status_rank == rank:
            return status
    return "fail"


def status_counts_from_files(files: list[Any]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for item in files:
        if not isinstance(item, dict):
            counts["invalid"] = counts.get("invalid", 0) + 1
            continue
        status = str(item.get("status") or "missing")
        counts[status] = counts.get(status, 0) + 1
    return counts


def audit_readiness_criterion(audit_report: dict[str, Any]) -> dict[str, Any]:
    files = list_value(audit_report.get("files"))
    status_counts = status_counts_from_files(files)
    total_files = int_value(audit_report.get("total_files"), default=len(files))
    expected_frames = int_value(audit_report.get("total_expected_converted_frame_count"))
    blocked = status_counts.get("blocked", 0) + status_counts.get("fail", 0)
    warnings = status_counts.get("warning", 0)
    ready = status_counts.get("ready", 0)
    unknown = sum(
        count
        for status, count in status_counts.items()
        if status not in {"ready", "warning", "blocked", "fail"}
    )
    evidence = {
        "total_files": total_files,
        "status_counts": status_counts,
        "total_expected_converted_frame_count": expected_frames,
    }

    if total_files < 1 or not files:
        return criterion("audit_readiness", "fail", "no audited files were provided", evidence)
    if blocked or unknown:
        return criterion("audit_readiness", "fail", "one or more audit files are blocked or invalid", evidence)
    if expected_frames < 1:
        return criterion("audit_readiness", "fail", "audit found no conversion-ready result frames", evidence)
    if warnings:
        return criterion("audit_readiness", "warning", "audit is usable but reported warnings", evidence)
    if ready == total_files:
        return criterion("audit_readiness", "pass", "all audited files are ready", evidence)
    return criterion("audit_readiness", "fail", "audit statuses do not prove readiness", evidence)


def expected_frame_count_criterion(
    audit_report: dict[str, Any],
    conversion_report: dict[str, Any],
    quality_report: dict[str, Any],
    baseline_report: dict[str, Any],
) -> dict[str, Any]:
    audit_expected = int_value(audit_report.get("total_expected_converted_frame_count"))
    conversion_frames = int_value(conversion_report.get("total_frames"))
    quality_frames = int_value(quality_report.get("frame_count"))
    baseline_frames = json_safe_int(baseline_report.get("frame_count"))
    observed = {
        "audit_expected_converted_frames": audit_expected,
        "conversion_total_frames": conversion_frames,
        "quality_frame_count": quality_frames,
        "baseline_frame_count": baseline_frames,
    }
    frame_values = [audit_expected, conversion_frames, quality_frames]
    if baseline_frames is not None:
        frame_values.append(baseline_frames)
    if any(value < 1 for value in frame_values):
        return criterion("expected_converted_frame_count", "fail", "one or more aggregate reports have zero frames", observed)
    if len(set(frame_values)) != 1:
        return criterion("expected_converted_frame_count", "fail", "aggregate frame counts disagree", observed)
    return criterion("expected_converted_frame_count", "pass", "aggregate frame counts agree", observed)


def episode_metadata_criterion(
    conversion_report: dict[str, Any],
    quality_report: dict[str, Any],
) -> dict[str, Any]:
    conversion_episodes = int_value(conversion_report.get("total_episodes"))
    quality_episodes = int_value(quality_report.get("episode_count"))
    episode_sources = dict_value(conversion_report.get("episode_sources"))
    record_metadata_count = int_value(episode_sources.get("record_metadata"))
    fallback_count = int_value(episode_sources.get("input_file_fallback"))
    evidence = {
        "conversion_total_episodes": conversion_episodes,
        "quality_episode_count": quality_episodes,
        "episode_sources": episode_sources,
        "minimum_episode_count": MIN_EPISODE_COUNT,
    }

    if conversion_episodes < MIN_EPISODE_COUNT or quality_episodes < MIN_EPISODE_COUNT:
        return criterion("episode_metadata", "fail", "no converted episode metadata is available", evidence)
    if conversion_episodes != quality_episodes:
        return criterion("episode_metadata", "fail", "episode counts disagree across aggregate reports", evidence)
    if fallback_count and record_metadata_count == 0:
        return criterion(
            "episode_metadata",
            "warning",
            "episode metadata used input-file fallback instead of explicit record metadata",
            evidence,
        )
    return criterion("episode_metadata", "pass", "converted episode metadata is present", evidence)


def outcome_target_coverage_criterion(audit_report: dict[str, Any]) -> dict[str, Any]:
    files = [item for item in list_value(audit_report.get("files")) if isinstance(item, dict)]
    missing_all: dict[str, int] = {name: 0 for name in OUTCOME_TARGET_NAMES}
    partial: dict[str, int] = {name: 0 for name in OUTCOME_TARGET_NAMES}
    total_ready_results = 0

    for item in files:
        ready_results = int_value(item.get("convert_ready_result_count"))
        total_ready_results += ready_results
        coverage = dict_value(item.get("outcome_target_coverage"))
        for name in OUTCOME_TARGET_NAMES:
            count = int_value(coverage.get(name))
            if count <= 0:
                missing_all[name] += 1
            elif count < ready_results:
                partial[name] += 1

    missing_targets = [name for name, count in missing_all.items() if count]
    partial_targets = [name for name, count in partial.items() if count]
    evidence = {
        "required_targets": OUTCOME_TARGET_NAMES,
        "total_ready_results": total_ready_results,
        "missing_target_file_counts": missing_all,
        "partial_target_file_counts": partial,
    }

    if total_ready_results < 1:
        return criterion("outcome_target_coverage", "fail", "no conversion-ready result has outcome targets", evidence)
    if missing_targets:
        return criterion("outcome_target_coverage", "fail", "one or more required outcome targets are absent", evidence)
    if partial_targets:
        return criterion("outcome_target_coverage", "warning", "some ready results miss required outcome target values", evidence)
    return criterion("outcome_target_coverage", "pass", "all required outcome targets are covered", evidence)


def action_result_pairing_criterion(
    audit_report: dict[str, Any],
    conversion_report: dict[str, Any],
    quality_report: dict[str, Any],
) -> dict[str, Any]:
    audit_expected = int_value(audit_report.get("total_expected_converted_frame_count"))
    frame_count = int_value(quality_report.get("frame_count"))
    action_counts = dict_value(quality_report.get("action_counts"))
    action_total = sum(int_value(value) for value in action_counts.values())
    skipped_records = int_value(conversion_report.get("skipped_records"))
    skipped_input_files = list_value(conversion_report.get("skipped_input_files"))
    evidence = {
        "audit_expected_converted_frames": audit_expected,
        "quality_frame_count": frame_count,
        "action_counts": action_counts,
        "action_total": action_total,
        "skipped_records": skipped_records,
        "skipped_input_file_count": len(skipped_input_files),
    }

    if not action_counts:
        return criterion("action_result_pairing", "fail", "quality report has no converted action counts", evidence)
    if action_total != frame_count or action_total != audit_expected:
        return criterion("action_result_pairing", "fail", "action counts do not match converted frame counts", evidence)
    if skipped_records or skipped_input_files:
        return criterion("action_result_pairing", "warning", "converter skipped some records or input files", evidence)
    if int_value(action_counts.get("unknown")):
        return criterion("action_result_pairing", "warning", "some converted actions use the unknown action bucket", evidence)
    return criterion("action_result_pairing", "pass", "converted actions match conversion-ready results", evidence)


def missing_feature_tolerance_criterion(quality_report: dict[str, Any]) -> dict[str, Any]:
    missing_counts = dict_value(quality_report.get("missing_feature_counts"))
    state_total = json_safe_int(missing_counts.get("state_total"))
    action_total = json_safe_int(missing_counts.get("action_total"))
    evidence = {
        "source": missing_counts.get("source"),
        "state_total": state_total,
        "action_total": action_total,
    }

    if state_total is None or action_total is None:
        return criterion("missing_feature_tolerance", "fail", "missing feature totals are absent", evidence)
    if state_total or action_total:
        return criterion(
            "missing_feature_tolerance",
            "warning",
            "converter zero-filled some missing state or action features",
            evidence,
        )
    return criterion("missing_feature_tolerance", "pass", "no missing converted features were reported", evidence)


def episode_length_criterion(quality_report: dict[str, Any]) -> dict[str, Any]:
    frame_count = int_value(quality_report.get("frame_count"))
    episode_lengths = dict_value(quality_report.get("episode_lengths"))
    values = [int_value(value, default=-1) for value in list_value(episode_lengths.get("values"))]
    evidence = {
        "frame_count": frame_count,
        "episode_lengths": values,
        "episode_length_sum": sum(value for value in values if value > 0),
    }
    if not values:
        return criterion("episode_lengths", "fail", "quality report has no episode lengths", evidence)
    if any(value <= 0 for value in values):
        return criterion("episode_lengths", "fail", "one or more episodes have non-positive length", evidence)
    if sum(values) != frame_count:
        return criterion("episode_lengths", "fail", "episode lengths do not sum to frame count", evidence)
    if min(values) < MIN_SPLIT_FRAME_COUNT:
        return criterion(
            "episode_lengths",
            "warning",
            "one or more episodes are too short for a within-episode train/eval signal",
            evidence,
        )
    return criterion("episode_lengths", "pass", "episode lengths cover all converted frames", evidence)


def train_eval_split_criterion(
    quality_report: dict[str, Any],
    baseline_report: dict[str, Any],
) -> dict[str, Any]:
    frame_count = int_value(quality_report.get("frame_count"))
    train_frames = json_safe_int(baseline_report.get("train_frame_count"))
    eval_frames = json_safe_int(baseline_report.get("eval_frame_count"))
    split_rule = baseline_report.get("split_rule")
    evidence = {
        "frame_count": frame_count,
        "minimum_split_frame_count": MIN_SPLIT_FRAME_COUNT,
        "split_rule": split_rule,
        "expected_split_rule": EXPECTED_SPLIT_RULE,
        "train_frame_count": train_frames,
        "eval_frame_count": eval_frames,
        "warn_min_train_frames": WARN_MIN_TRAIN_FRAMES,
        "warn_min_eval_frames": WARN_MIN_EVAL_FRAMES,
        "train_mse_is_finite": finite_metric(baseline_report, "train_mse"),
        "eval_mse_is_finite": finite_metric(baseline_report, "eval_mse"),
    }

    if frame_count < MIN_SPLIT_FRAME_COUNT:
        return criterion("train_eval_split_eligibility", "fail", "train/eval split requires at least two frames", evidence)
    if train_frames is None or eval_frames is None:
        return criterion("train_eval_split_eligibility", "fail", "baseline split counts are absent", evidence)
    if train_frames < 1 or eval_frames < 1:
        return criterion("train_eval_split_eligibility", "fail", "baseline split needs at least one train and eval frame", evidence)
    if split_rule != EXPECTED_SPLIT_RULE:
        return criterion("train_eval_split_eligibility", "fail", "baseline split rule is not the expected deterministic holdout", evidence)
    if not finite_metric(baseline_report, "train_mse") or not finite_metric(baseline_report, "eval_mse"):
        return criterion("train_eval_split_eligibility", "fail", "baseline train/eval metrics are missing or non-finite", evidence)
    if train_frames < WARN_MIN_TRAIN_FRAMES or eval_frames < WARN_MIN_EVAL_FRAMES:
        return criterion(
            "train_eval_split_eligibility",
            "warning",
            "split can run, but too few train/eval frames make it a plumbing check only",
            evidence,
        )
    return criterion("train_eval_split_eligibility", "pass", "baseline train/eval split is eligible", evidence)


def evaluate_acceptance_gate(
    audit_report: dict[str, Any],
    conversion_report: dict[str, Any],
    quality_report: dict[str, Any],
    baseline_report: dict[str, Any],
) -> dict[str, Any]:
    criteria = [
        audit_readiness_criterion(audit_report),
        expected_frame_count_criterion(audit_report, conversion_report, quality_report, baseline_report),
        episode_metadata_criterion(conversion_report, quality_report),
        outcome_target_coverage_criterion(audit_report),
        action_result_pairing_criterion(audit_report, conversion_report, quality_report),
        missing_feature_tolerance_criterion(quality_report),
        episode_length_criterion(quality_report),
        train_eval_split_criterion(quality_report, baseline_report),
    ]
    return {
        "gate_version": GATE_VERSION,
        "status": combine_status(criteria),
        "criteria": criteria,
        "minimum_rules": {
            "required_audit_file_statuses": ["ready", "warning"],
            "required_outcome_targets": OUTCOME_TARGET_NAMES,
            "minimum_split_frame_count": MIN_SPLIT_FRAME_COUNT,
            "minimum_episode_count": MIN_EPISODE_COUNT,
            "warn_min_train_frames": WARN_MIN_TRAIN_FRAMES,
            "warn_min_eval_frames": WARN_MIN_EVAL_FRAMES,
            "expected_split_rule": EXPECTED_SPLIT_RULE,
            "missing_feature_policy": "warning when converter zero-fills missing state/action features",
        },
        "safety_boundary": {
            "read_raw_rows": False,
            "connected_to_ros": False,
            "used_robot_hardware": False,
            "trained_policy": False,
            "downloaded_model": False,
        },
    }


def read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"expected JSON object: {path}")
    return payload


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit-report", required=True, type=Path)
    parser.add_argument("--conversion-report", required=True, type=Path)
    parser.add_argument("--quality-report", required=True, type=Path)
    parser.add_argument("--baseline-report", required=True, type=Path)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    report = evaluate_acceptance_gate(
        audit_report=read_json(args.audit_report),
        conversion_report=read_json(args.conversion_report),
        quality_report=read_json(args.quality_report),
        baseline_report=read_json(args.baseline_report),
    )
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
