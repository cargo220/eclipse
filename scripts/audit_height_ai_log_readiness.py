#!/usr/bin/env python3
"""Audit whether TARS height AI JSONL logs are ready for conversion.

The audit reports aggregate counts only. It does not store raw JSONL rows,
connect to ROS, touch robot hardware, train policies, or download assets.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path
from typing import Any


OUTCOME_TARGET_NAMES = [
    "delta_ekf_speed",
    "delta_wheel_odom_speed",
    "delta_traction_efficiency",
    "delta_current_std_avg",
    "delta_height_current_down_mm",
    "delta_probe_angle",
]

RECORD_TYPE_KEYS = ("action", "result", "episode_metadata", "run_metadata", "other")


def json_safe_number(value: Any) -> float | None:
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def action_id_key(value: Any) -> int | None:
    number = json_safe_number(value)
    return int(number) if number is not None else None


def read_jsonl_aggregate(path: Path) -> tuple[list[dict[str, Any]], int, int]:
    rows: list[dict[str, Any]] = []
    invalid_json_lines = 0
    total_lines = 0
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            total_lines += 1
            stripped = line.strip()
            if not stripped:
                continue
            try:
                row = json.loads(stripped)
            except json.JSONDecodeError:
                invalid_json_lines += 1
                continue
            if isinstance(row, dict):
                rows.append(row)
    return rows, total_lines, invalid_json_lines


def initial_record_type_counts() -> dict[str, int]:
    return {name: 0 for name in RECORD_TYPE_KEYS}


def count_record_types(rows: list[dict[str, Any]]) -> dict[str, int]:
    counts = initial_record_type_counts()
    for row in rows:
        record_type = row.get("record_type")
        if record_type in counts and record_type != "other":
            counts[str(record_type)] += 1
        else:
            counts["other"] += 1
    return counts


def outcome_target_coverage(outcome: Any) -> tuple[dict[str, bool], bool]:
    if not isinstance(outcome, dict):
        return {name: False for name in OUTCOME_TARGET_NAMES}, False
    coverage = {
        name: json_safe_number(outcome.get(name)) is not None
        for name in OUTCOME_TARGET_NAMES
    }
    return coverage, any(coverage.values())


def summarize_result_readiness(rows: list[dict[str, Any]]) -> dict[str, Any]:
    actions_by_id: dict[int, dict[str, Any]] = {}
    action_missing_state = 0
    for row in rows:
        if row.get("record_type") != "action":
            continue
        action_id = action_id_key(row.get("action_id"))
        if not isinstance(row.get("state"), dict):
            action_missing_state += 1
        if action_id is not None:
            actions_by_id[action_id] = row

    missing = {
        "result_missing_action_id": 0,
        "result_missing_source_state_or_matching_action_state": 0,
        "result_missing_result_state": 0,
        "result_missing_outcome": 0,
        "result_missing_all_outcome_targets": 0,
        "action_missing_state": action_missing_state,
    }
    target_counts = {name: 0 for name in OUTCOME_TARGET_NAMES}
    ready_results = 0
    results_with_any_target = 0

    for row in rows:
        if row.get("record_type") != "result":
            continue
        action_id = action_id_key(row.get("action_id"))
        if action_id is None:
            missing["result_missing_action_id"] += 1

        action_row = actions_by_id.get(action_id) if action_id is not None else None
        source_state = row.get("source_state")
        has_source_state = isinstance(source_state, dict)
        has_matching_action_state = isinstance((action_row or {}).get("state"), dict)
        if not has_source_state and not has_matching_action_state:
            missing["result_missing_source_state_or_matching_action_state"] += 1

        if not isinstance(row.get("result_state"), dict):
            missing["result_missing_result_state"] += 1

        outcome = row.get("outcome")
        if not isinstance(outcome, dict):
            missing["result_missing_outcome"] += 1
        coverage, has_any_target = outcome_target_coverage(outcome)
        if has_any_target:
            results_with_any_target += 1
        else:
            missing["result_missing_all_outcome_targets"] += 1
        for name, covered in coverage.items():
            if covered:
                target_counts[name] += 1

        if (
            action_id is not None
            and (has_source_state or has_matching_action_state)
            and isinstance(row.get("result_state"), dict)
            and isinstance(outcome, dict)
        ):
            ready_results += 1

    return {
        "actions_with_id_count": len(actions_by_id),
        "convert_ready_result_count": ready_results,
        "expected_converted_frame_count": ready_results,
        "results_with_any_outcome_target_count": results_with_any_target,
        "outcome_target_coverage": target_counts,
        "missing_key_counts": missing,
    }


def status_from_counts(
    readable_jsonl: bool,
    total_records: int,
    record_type_counts: dict[str, int],
    readiness: dict[str, Any],
    invalid_json_lines: int,
) -> tuple[str, list[str], list[str]]:
    blockers: list[str] = []
    warnings: list[str] = []

    if not readable_jsonl:
        blockers.append("file is not readable JSONL")
    if total_records == 0:
        blockers.append("no JSON object records found")
    if record_type_counts["result"] == 0:
        blockers.append("no result records found")
    if readiness["convert_ready_result_count"] == 0:
        blockers.append("no result records satisfy converter readiness")
    if readiness["results_with_any_outcome_target_count"] == 0:
        blockers.append("no outcome target values found")

    if invalid_json_lines:
        warnings.append("some lines are invalid JSON")
    if record_type_counts["action"] == 0:
        warnings.append("no action records found")
    if record_type_counts["episode_metadata"] == 0 and record_type_counts["run_metadata"] == 0:
        warnings.append("episode metadata will use input_file_fallback")
    if readiness["convert_ready_result_count"] < record_type_counts["result"]:
        warnings.append("some result records are not conversion-ready")

    ready_results = readiness["convert_ready_result_count"]
    coverage = readiness["outcome_target_coverage"]
    if ready_results and any(count < ready_results for count in coverage.values()):
        warnings.append("some outcome targets are missing on one or more ready results")

    if blockers:
        return "blocked", blockers, warnings
    if warnings:
        return "warning", blockers, warnings
    return "ready", blockers, warnings


def audit_log_readiness(path: Path) -> dict[str, Any]:
    try:
        rows, total_lines, invalid_json_lines = read_jsonl_aggregate(path)
        readable_jsonl = True
        read_error = None
    except OSError as exc:
        rows = []
        total_lines = 0
        invalid_json_lines = 0
        readable_jsonl = False
        read_error = exc.__class__.__name__

    record_type_counts = count_record_types(rows)
    readiness = summarize_result_readiness(rows)
    episode_metadata_source = (
        "record_metadata"
        if record_type_counts["episode_metadata"] or record_type_counts["run_metadata"]
        else "input_file_fallback"
    )
    status, blockers, warnings = status_from_counts(
        readable_jsonl=readable_jsonl,
        total_records=len(rows),
        record_type_counts=record_type_counts,
        readiness=readiness,
        invalid_json_lines=invalid_json_lines,
    )

    return {
        "path": str(path),
        "status": status,
        "readable_jsonl": readable_jsonl,
        "read_error_type": read_error,
        "total_lines": total_lines,
        "json_object_records": len(rows),
        "invalid_json_lines": invalid_json_lines,
        "record_type_counts": record_type_counts,
        "episode_metadata_source": episode_metadata_source,
        "actions_with_id_count": readiness["actions_with_id_count"],
        "convert_ready_result_count": readiness["convert_ready_result_count"],
        "expected_converted_frame_count": readiness["expected_converted_frame_count"],
        "results_with_any_outcome_target_count": readiness["results_with_any_outcome_target_count"],
        "outcome_target_coverage": readiness["outcome_target_coverage"],
        "missing_key_counts": readiness["missing_key_counts"],
        "blockers": blockers,
        "warnings": warnings,
        "safety_boundary": {
            "stored_raw_rows": False,
            "connected_to_ros": False,
            "used_robot_hardware": False,
            "trained_policy": False,
            "downloaded_model": False,
        },
    }


def expand_inputs(patterns: list[str]) -> list[Path]:
    paths: list[Path] = []
    for pattern in patterns:
        matches = sorted(glob.glob(pattern))
        if matches:
            paths.extend(Path(match) for match in matches)
            continue
        path = Path(pattern)
        if path.exists():
            paths.append(path)
    unique: list[Path] = []
    seen = set()
    for path in paths:
        resolved = path.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        unique.append(resolved)
    return unique


def audit_logs(paths: list[Path]) -> dict[str, Any]:
    files = [audit_log_readiness(path) for path in paths]
    status_counts: dict[str, int] = {}
    total_expected_frames = 0
    for item in files:
        status = str(item["status"])
        status_counts[status] = status_counts.get(status, 0) + 1
        total_expected_frames += int(item["expected_converted_frame_count"])
    return {
        "audit_version": "height-ai-log-readiness-v0",
        "total_files": len(files),
        "status_counts": status_counts,
        "total_expected_converted_frame_count": total_expected_frames,
        "files": files,
        "safety_boundary": {
            "stored_raw_rows": False,
            "connected_to_ros": False,
            "used_robot_hardware": False,
            "trained_policy": False,
            "downloaded_model": False,
        },
    }


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input",
        nargs="+",
        required=True,
        help="Input height AI JSONL files or glob patterns.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    paths = expand_inputs(args.input)
    report = audit_logs(paths)
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
