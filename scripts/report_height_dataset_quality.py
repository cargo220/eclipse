#!/usr/bin/env python3
"""Summarize quality signals from a converted TARS height LeRobot dataset.

The report reads only converted dataset artifacts. It does not inspect raw
private logs, import ROS, connect to hardware, train a policy, download models,
or start a LeRobot runtime.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


DATA_FILE = Path("data/chunk-000/file-000.jsonl")
EPISODES_FILE = Path("meta/episodes/chunk-000/file-000.jsonl")


def read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    return [
        json.loads(line)
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]


def number(value: Any) -> float | None:
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def stddev(values: list[float]) -> float:
    if len(values) < 2:
        return 0.0
    average = mean(values)
    variance = sum((value - average) ** 2 for value in values) / len(values)
    return math.sqrt(variance)


def numeric_summary(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {
            "count": 0,
            "min": None,
            "max": None,
            "mean": None,
            "std": None,
        }
    return {
        "count": len(values),
        "min": min(values),
        "max": max(values),
        "mean": mean(values),
        "std": stddev(values),
    }


def distribution_summary(values: list[float]) -> dict[str, float | int]:
    count = len(values)
    positive = sum(1 for value in values if value > 0.0)
    negative = sum(1 for value in values if value < 0.0)
    zero = sum(1 for value in values if value == 0.0)
    return {
        "count": count,
        "positive_count": positive,
        "negative_count": negative,
        "zero_count": zero,
        "nonzero_count": positive + negative,
        "positive_fraction": positive / count if count else 0.0,
        "negative_fraction": negative / count if count else 0.0,
        "zero_fraction": zero / count if count else 0.0,
    }


def feature_names(info: dict[str, Any], key: str) -> list[str]:
    value = info.get("features", {}).get(key, {}).get("names", [])
    return [str(name) for name in value] if isinstance(value, list) else []


def vector_columns(rows: list[dict[str, Any]], key: str, names: list[str]) -> dict[str, list[float]]:
    columns = {name: [] for name in names}
    for row in rows:
        vector = row.get(key)
        if not isinstance(vector, list):
            continue
        for index, name in enumerate(names):
            if index >= len(vector):
                continue
            value = number(vector[index])
            if value is not None:
                columns[name].append(value)
    return columns


def fallback_action_counts(
    data_rows: list[dict[str, Any]],
    conversion_report: dict[str, Any],
) -> dict[str, int]:
    action_counts = conversion_report.get("action_counts")
    if isinstance(action_counts, dict) and action_counts:
        return {str(key): int(value) for key, value in sorted(action_counts.items())}

    code_to_name = {
        int(value): str(key)
        for key, value in conversion_report.get("action_name_to_code", {}).items()
        if number(value) is not None
    }
    counts: dict[str, int] = {}
    for row in data_rows:
        vector = row.get("action")
        if not isinstance(vector, list) or not vector:
            continue
        action_code = number(vector[0])
        if action_code is None:
            continue
        name = code_to_name.get(int(action_code), f"action_code:{int(action_code)}")
        counts[name] = counts.get(name, 0) + 1
    return {key: counts[key] for key in sorted(counts)}


def missing_feature_counts(conversion_report: dict[str, Any]) -> dict[str, Any]:
    state_counts = conversion_report.get("missing_state_features", {})
    action_counts = conversion_report.get("missing_action_features", {})
    state_counts = state_counts if isinstance(state_counts, dict) else {}
    action_counts = action_counts if isinstance(action_counts, dict) else {}
    return {
        "source": "conversion_report.json",
        "state": {str(key): int(value) for key, value in sorted(state_counts.items())},
        "action": {str(key): int(value) for key, value in sorted(action_counts.items())},
        "state_total": sum(int(value) for value in state_counts.values()),
        "action_total": sum(int(value) for value in action_counts.values()),
    }


def episode_length_report(episode_rows: list[dict[str, Any]]) -> dict[str, Any]:
    lengths = []
    for episode in episode_rows:
        value = number(episode.get("length"))
        if value is not None:
            lengths.append(int(value))
    return {
        "values": lengths,
        "summary": numeric_summary([float(value) for value in lengths]),
    }


def report_dataset_quality(dataset_root: Path) -> dict[str, Any]:
    info = read_json(dataset_root / "meta" / "info.json")
    data_rows = read_jsonl(dataset_root / DATA_FILE)
    episode_rows = read_jsonl(dataset_root / EPISODES_FILE)
    conversion_report_path = dataset_root / "conversion_report.json"
    conversion_report = read_json(conversion_report_path) if conversion_report_path.exists() else {}

    outcome_names = feature_names(info, "next.outcome")
    outcome_columns = vector_columns(data_rows, "next.outcome", outcome_names)
    outcome_ranges = {
        name: numeric_summary(values)
        for name, values in outcome_columns.items()
    }
    target_distributions = {
        name: distribution_summary(values)
        for name, values in outcome_columns.items()
    }

    return {
        "dataset_root": str(dataset_root),
        "codebase_version": info.get("codebase_version"),
        "tars_schema_version": info.get("tars_schema_version"),
        "frame_count": len(data_rows),
        "episode_count": len(episode_rows),
        "action_counts": fallback_action_counts(data_rows, conversion_report),
        "outcome_ranges": outcome_ranges,
        "missing_feature_counts": missing_feature_counts(conversion_report),
        "episode_lengths": episode_length_report(episode_rows),
        "target_distribution_summaries": target_distributions,
        "artifact_sources": [
            "meta/info.json",
            str(DATA_FILE),
            str(EPISODES_FILE),
            "conversion_report.json",
        ],
        "safety_boundary": {
            "read_raw_logs": False,
            "connected_to_ros": False,
            "used_robot_hardware": False,
            "trained_policy": False,
            "downloaded_model": False,
        },
    }


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path, help="Converted dataset root to inspect")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    report = report_dataset_quality(args.dataset_root)
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
