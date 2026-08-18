#!/usr/bin/env python3
"""Convert TARS height AI JSONL logs into a LeRobot-style dataset layout.

This converter is offline-only.  It does not import ROS, connect to robot
hardware, train a policy, or download LeRobot assets.  The default output is a
LeRobot-v3-like JSONL stand-in.  If pyarrow is installed, matching Parquet
files are written beside the JSONL files for easier LeRobot-side inspection.
"""

from __future__ import annotations

import argparse
import glob
import importlib.util
import json
import math
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable


DEFAULT_TASK = "optimize TARS height control for mud traction"
DEFAULT_FPS = 1.0
SCHEMA_VERSION = "tars-height-ai-to-lerobot-v0"
LEROBOT_CODEBASE_VERSION = "v3.0"
LEROBOT_CHUNKS_SIZE = 1000
LEROBOT_DATA_FILES_SIZE_IN_MB = 100
LEROBOT_VIDEO_FILES_SIZE_IN_MB = 200
LEROBOT_DATA_PATH = "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
LEROBOT_VIDEO_PATH = None
DATA_FILE = Path("data/chunk-000/file-000")
EPISODES_FILE = Path("meta/episodes/chunk-000/file-000")

STATE_FEATURE_NAMES = [
    "cmd_v",
    "cmd_w",
    "cmd_v_active",
    "height_allowed_by_drive",
    "height_state_code",
    "height_current_down_mm",
    "height_hold_down_mm",
    "height_hold_reference_score",
    "height_hold_reference_ekf_speed",
    "height_has_hold_reference",
    "height_bottom_contact_latched",
    "height_recovery_base_down_mm",
    "height_recovery_degraded_score",
    "height_recovery_degraded_ekf_speed",
    "height_recovery_step_index",
    "height_recovery_target_down_mm",
    "height_recovery_candidate_count",
    "height_recovery_final_move",
    "height_recovery_invalid_return",
    "height_dataset_source_down_mm",
    "height_dataset_target_down_mm",
    "height_dataset_candidate_index",
    "height_dataset_candidate_count",
    "height_dataset_safe_candidate_count",
    "has_filtered_odom",
    "ekf_speed",
    "wheel_odom_speed",
    "traction_efficiency",
    "traction_sample_ready",
    "traction_sample_seq",
    "wheel_speed_ready",
    "probe_required",
    "has_probe_angle",
    "probe_angle",
    "probe_contact_detected",
    "current_load_l",
    "current_load_r",
    "current_std_l",
    "current_std_r",
    "current_std_avg",
    "current_std_exceed_count",
    "current_rough_count",
    "current_shock_active",
    "current_std_baseline",
    "current_baseline_sample_count",
]

ACTION_FEATURE_NAMES = [
    "action_code",
    "command_down_mm",
    "target_down_mm",
    "base_down_mm",
    "selected_down_mm",
    "candidate_index",
    "candidate_count",
    "safe_candidate_count",
    "include_base_candidate",
    "degraded_score",
    "degraded_ekf_speed",
    "selected_score",
    "selected_ekf_speed",
    "ekf_gain",
    "avg_score",
    "avg_ekf_speed",
    "drop",
    "drop_threshold",
    "result_improved",
    "height_command_from_down_mm",
    "height_command_target_down_mm",
    "height_command_delta_down_mm",
    "height_command_abs_delta_mm",
    "height_command_direction",
    "height_command_executed",
]

# 액션 코드북. 계약 정본은 라이브 컨트롤러(eclipse_ai_controller)가 실제로
# 발행하는 문자열이다 (ora-3 리뷰 P0-1 수리):
# - "dataset_random_probe": 현 컨트롤러가 발행하는 실측 액션명. 수집 실데이터
#   (20260731~20260806) 전 레코드가 이 이름을 쓴다.
# - "height_dataset_random_probe_move": dyxel_sync 시대 레거시 이름. 현 컨트롤러는
#   발행하지 않지만 과거 로그 변환 호환을 위해 코드북에 남긴다.
ACTION_NAMES = [
    "height_pause_low_speed",
    "height_pause_manual_drive",
    "height_recovery_start",
    "height_recovery_candidate_move",
    "height_recovery_invalid_return",
    "height_recovery_select",
    "height_post_recovery_repeat",
    "height_post_recovery_hold",
    "height_reset_search",
    "height_dataset_random_probe_move",
    "dataset_random_probe",
    "unknown",
]

ACTION_NAME_TO_CODE = {name: index for index, name in enumerate(ACTION_NAMES)}

# 높이 FSM(ai_height_state) 상태 코드. ora-3 리뷰 P0-2 수리:
# 현 컨트롤러 스냅샷의 height_state는 부모의 고정 모드 문자열
# ("FIXED_45MM"/"MANUAL_HEIGHT")이라 FSM 정보가 없다. 진짜 FSM 상태는
# ai_height_state(IDLE/DATASET_MOVING/DATASET_MEASURING)다.
# 아래 표의 키는 FSM 상태를 위한 것이며, 변환 시 ai_height_state 우선,
# 레거시(height_state만 있던 dyxel 로그)는 height_state 폴백으로 읽는다.
HEIGHT_STATE_CODES = {
    "IDLE": 0.0,
    "HOLD": 1.0,
    "RECOVERY_MOVING": 2.0,
    "RECOVERY_MEASURING": 3.0,
    "POST_RECOVERY_CHECK": 4.0,
    "DATASET_MOVING": 5.0,
    "DATASET_MEASURING": 6.0,
}

OUTCOME_TARGET_NAMES = [
    "delta_ekf_speed",
    "delta_wheel_odom_speed",
    "delta_traction_efficiency",
    "delta_current_std_avg",
    "delta_height_current_down_mm",
    "delta_probe_angle",
]


@dataclass
class ConversionStats:
    input_files: list[str] = field(default_factory=list)
    skipped_records: int = 0
    skipped_input_files: list[str] = field(default_factory=list)
    missing_state_features: dict[str, int] = field(default_factory=dict)
    missing_action_features: dict[str, int] = field(default_factory=dict)
    action_counts: dict[str, int] = field(default_factory=dict)
    result_reasons: dict[str, int] = field(default_factory=dict)
    episode_sources: dict[str, int] = field(default_factory=dict)
    parquet_written: bool = False
    parquet_error: str | None = None

    def count_missing_state(self, name: str) -> None:
        self.missing_state_features[name] = self.missing_state_features.get(name, 0) + 1

    def count_missing_action(self, name: str) -> None:
        self.missing_action_features[name] = self.missing_action_features.get(name, 0) + 1

    def count_episode_source(self, name: str) -> None:
        self.episode_sources[name] = self.episode_sources.get(name, 0) + 1


def json_safe_number(value: Any) -> float | None:
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def height_state_code(value: Any) -> float | None:
    number = json_safe_number(value)
    if number is not None:
        return number
    if isinstance(value, str):
        return HEIGHT_STATE_CODES.get(value.strip().upper())
    return None


def result_code(value: Any) -> float | None:
    if value == "improved":
        return 1.0
    if value == "not_improved":
        return 0.0
    return json_safe_number(value)


def metadata_number(metadata: dict[str, Any], name: str) -> float | None:
    if name == "result_improved":
        return result_code(metadata.get("result"))
    return json_safe_number(metadata.get(name))


def command_down_mm(metadata: dict[str, Any], source_state: dict[str, Any]) -> float | None:
    for name in ("target_down_mm", "selected_down_mm", "height_command_target_down_mm", "base_down_mm"):
        value = json_safe_number(metadata.get(name))
        if value is not None:
            return value
    return json_safe_number(source_state.get("height_current_down_mm"))


def state_vector(source_state: dict[str, Any], stats: ConversionStats) -> list[float]:
    vector: list[float] = []
    for name in STATE_FEATURE_NAMES:
        if name == "height_state_code":
            # ora-3 P0-2: FSM 진실은 ai_height_state. height_state(부모 고정값
            # FIXED_45MM/MANUAL_HEIGHT)는 레거시 로그만 쓰므로 폴백으로만 읽는다.
            value = height_state_code(source_state.get("ai_height_state"))
            if value is None:
                value = height_state_code(source_state.get("height_state"))
        elif name == "height_dataset_target_down_mm":
            value = json_safe_number(source_state.get(name))
            if value is None:
                # 라이브 random-probe 스냅샷 키는 dataset_target_down_mm이다.
                value = json_safe_number(source_state.get("dataset_target_down_mm"))
        else:
            value = json_safe_number(source_state.get(name))
        if value is None:
            stats.count_missing_state(name)
            value = 0.0
        vector.append(value)
    return vector


def action_vector(
    action_name: str,
    metadata: dict[str, Any],
    source_state: dict[str, Any],
    stats: ConversionStats,
) -> list[float]:
    vector: list[float] = []
    for name in ACTION_FEATURE_NAMES:
        if name == "action_code":
            value = float(ACTION_NAME_TO_CODE.get(action_name, ACTION_NAME_TO_CODE["unknown"]))
        elif name == "command_down_mm":
            value = command_down_mm(metadata, source_state)
        else:
            value = metadata_number(metadata, name)
        if value is None:
            stats.count_missing_action(name)
            value = 0.0
        vector.append(value)
    return vector


def outcome_targets(outcome: dict[str, Any]) -> dict[str, float | None]:
    return {
        name: json_safe_number(outcome.get(name))
        for name in OUTCOME_TARGET_NAMES
    }


def reward_from_outcome(outcome: dict[str, Any]) -> float:
    delta_ekf = json_safe_number(outcome.get("delta_ekf_speed")) or 0.0
    delta_traction = json_safe_number(outcome.get("delta_traction_efficiency")) or 0.0
    delta_current = json_safe_number(outcome.get("delta_current_std_avg")) or 0.0
    current_penalty = max(0.0, delta_current) * 0.01
    return delta_ekf + delta_traction - current_penalty


def success_from_outcome(outcome: dict[str, Any]) -> bool:
    return bool(
        outcome.get("improved_ekf_speed")
        or outcome.get("improved_traction_efficiency")
        or outcome.get("reduced_current_std")
    )


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows = []
    with path.open("r", encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, start=1):
            stripped = line.strip()
            if not stripped:
                continue
            try:
                row = json.loads(stripped)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{line_number}: invalid JSONL") from exc
            if isinstance(row, dict):
                rows.append(row)
    return rows


def normalize_metadata(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}


def outcome_vector(outcome: dict[str, Any]) -> list[float]:
    vector: list[float] = []
    for name in OUTCOME_TARGET_NAMES:
        value = json_safe_number(outcome.get(name))
        vector.append(value if value is not None else 0.0)
    return vector


def metadata_text(metadata: dict[str, Any], *names: str) -> str | None:
    for name in names:
        value = metadata.get(name)
        if value is None:
            continue
        return str(value)
    return None


def episode_metadata_payload(record: dict[str, Any]) -> dict[str, Any]:
    payload: dict[str, Any] = {}
    for key in ("episode_metadata", "metadata"):
        value = record.get(key)
        if isinstance(value, dict):
            payload.update(value)
    for key, value in record.items():
        if key in {"schema_version", "record_type", "timestamp_sec", "episode_metadata", "metadata"}:
            continue
        payload[key] = value
    return payload


def episode_source_info(records: list[dict[str, Any]], input_path: Path) -> dict[str, Any]:
    for record in records:
        if record.get("record_type") not in {"episode_metadata", "run_metadata"}:
            continue
        payload = episode_metadata_payload(record)
        return {
            "episode_source": "record_metadata",
            "source_file": str(input_path),
            "source_episode_id": metadata_text(payload, "episode_id", "source_episode_id"),
            "source_run_id": metadata_text(payload, "run_id", "source_run_id"),
            "source_metadata_json": json.dumps(payload, ensure_ascii=False, sort_keys=True),
        }
    return {
        "episode_source": "input_file_fallback",
        "source_file": str(input_path),
        "source_episode_id": None,
        "source_run_id": None,
        "source_metadata_json": json.dumps(
            {"fallback_reason": "no episode_metadata or run_metadata record"},
            ensure_ascii=False,
            sort_keys=True,
        ),
    }


def build_episode_rows(
    input_path: Path,
    episode_index: int,
    global_start_index: int,
    task_index: int,
    task: str,
    fps: float,
    stats: ConversionStats,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], dict[str, Any]]:
    records = read_jsonl(input_path)
    source_info = episode_source_info(records, input_path)
    actions_by_id: dict[int, dict[str, Any]] = {}
    for record in records:
        if record.get("record_type") != "action":
            continue
        action_id = json_safe_number(record.get("action_id"))
        if action_id is not None:
            actions_by_id[int(action_id)] = record

    rows: list[dict[str, Any]] = []
    trace_rows: list[dict[str, Any]] = []
    for record in records:
        if record.get("record_type") != "result":
            continue
        action_id_value = json_safe_number(record.get("action_id"))
        action_id = int(action_id_value) if action_id_value is not None else None
        action_record = actions_by_id.get(action_id) if action_id is not None else None
        action_name = str(record.get("action") or (action_record or {}).get("action") or "unknown")
        source_state = record.get("source_state")
        if not isinstance(source_state, dict) and action_record is not None:
            source_state = action_record.get("state")
        result_state = record.get("result_state")
        outcome = record.get("outcome")
        if not isinstance(source_state, dict) or not isinstance(result_state, dict):
            stats.skipped_records += 1
            continue
        if not isinstance(outcome, dict):
            outcome = {}

        metadata = normalize_metadata(record.get("metadata"))
        timestamp = json_safe_number((action_record or {}).get("timestamp_sec"))
        if timestamp is None:
            timestamp = json_safe_number(record.get("timestamp_sec"))
        if timestamp is None:
            timestamp = len(rows) / fps

        if rows:
            first_timestamp = trace_rows[0]["source_timestamp_sec"]
            relative_timestamp = max(0.0, timestamp - first_timestamp)
        else:
            relative_timestamp = 0.0

        frame_index = len(rows)
        global_index = global_start_index + frame_index
        row = {
            "observation.state": state_vector(source_state, stats),
            "next.observation.state": state_vector(result_state, stats),
            "action": action_vector(action_name, metadata, source_state, stats),
            "next.outcome": outcome_vector(outcome),
            "timestamp": round(relative_timestamp, 6),
            "frame_index": frame_index,
            "episode_index": episode_index,
            "index": global_index,
            "task_index": task_index,
            "next.reward": reward_from_outcome(outcome),
            "next.done": False,
            "next.success": success_from_outcome(outcome),
        }
        rows.append(row)

        stats.action_counts[action_name] = stats.action_counts.get(action_name, 0) + 1
        reason = str(record.get("result_reason") or "unknown")
        stats.result_reasons[reason] = stats.result_reasons.get(reason, 0) + 1
        trace_rows.append(
            {
                "dataset_index": global_index,
                "episode_index": episode_index,
                "frame_index": frame_index,
                "source_file": str(input_path),
                "episode_source": source_info["episode_source"],
                "action_id": action_id,
                "action": action_name,
                "source_timestamp_sec": timestamp,
                "result_timestamp_sec": json_safe_number(record.get("timestamp_sec")),
                "metadata": metadata,
                "outcome": outcome_targets(outcome),
                "result_reason": reason,
                "task": task,
            }
        )

    if rows:
        rows[-1]["next.done"] = True
    return rows, trace_rows, source_info


def vector_stats(rows: list[dict[str, Any]], key: str) -> dict[str, Any]:
    if not rows:
        return {"min": [], "max": [], "mean": [], "std": [], "count": [0]}
    width = len(rows[0][key])
    columns = [[float(row[key][index]) for row in rows] for index in range(width)]
    return {
        "min": [min(values) for values in columns],
        "max": [max(values) for values in columns],
        "mean": [sum(values) / len(values) for values in columns],
        "std": [stddev(values) for values in columns],
        "count": [len(rows)],
    }


def scalar_stats(rows: list[dict[str, Any]], key: str) -> dict[str, Any]:
    values = [float(row[key]) for row in rows if json_safe_number(row.get(key)) is not None]
    if not values:
        return {"min": [0.0], "max": [0.0], "mean": [0.0], "std": [0.0], "count": [0]}
    return {
        "min": [min(values)],
        "max": [max(values)],
        "mean": [sum(values) / len(values)],
        "std": [stddev(values)],
        "count": [len(values)],
    }


def stddev(values: list[float]) -> float:
    if len(values) < 2:
        return 0.0
    mean = sum(values) / len(values)
    variance = sum((value - mean) ** 2 for value in values) / len(values)
    return math.sqrt(variance)


def episode_metadata(
    rows: list[dict[str, Any]],
    episode_index: int,
    start_index: int,
    task: str,
    source_info: dict[str, Any],
) -> dict[str, Any]:
    end_index = start_index + len(rows)
    episode = {
        "episode_index": episode_index,
        "episode_source": source_info["episode_source"],
        "source_file": source_info["source_file"],
        "source_episode_id": source_info["source_episode_id"],
        "source_run_id": source_info["source_run_id"],
        "source_metadata_json": source_info["source_metadata_json"],
        "data/chunk_index": 0,
        "data/file_index": 0,
        "dataset_from_index": start_index,
        "dataset_to_index": end_index,
        "tasks": [task],
        "length": len(rows),
        "meta/episodes/chunk_index": 0,
        "meta/episodes/file_index": 0,
    }
    for key in ("observation.state", "next.observation.state", "action", "next.outcome"):
        stats = vector_stats(rows, key)
        for stat_name, stat_value in stats.items():
            episode[f"stats/{key}/{stat_name}"] = stat_value
    for key in ("timestamp", "frame_index", "episode_index", "index", "task_index", "next.reward"):
        stats = scalar_stats(rows, key)
        for stat_name, stat_value in stats.items():
            episode[f"stats/{key}/{stat_name}"] = stat_value
    return episode


def write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def write_jsonl(path: Path, rows: Iterable[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")


def write_optional_parquet(output_dir: Path, rows: list[dict[str, Any]], episode_rows: list[dict[str, Any]], task_rows: list[dict[str, Any]]) -> tuple[bool, str | None]:
    try:
        import pandas as pd
        import pyarrow as pa
        import pyarrow.parquet as pq
    except ImportError as exc:
        return False, f"parquet dependency unavailable: {exc}"

    try:
        pq.write_table(pa.Table.from_pylist(rows), output_dir / DATA_FILE.with_suffix(".parquet"))
        pq.write_table(pa.Table.from_pylist(episode_rows), output_dir / EPISODES_FILE.with_suffix(".parquet"))
        task_rows_by_index = sorted(task_rows, key=lambda row: int(row["task_index"]))
        tasks = pd.DataFrame(
            {"task_index": [int(row["task_index"]) for row in task_rows_by_index]},
            index=[str(row["task"]) for row in task_rows_by_index],
        )
        tasks.to_parquet(output_dir / "meta" / "tasks.parquet")
    except Exception as exc:  # pragma: no cover - depends on optional pyarrow behavior
        return False, f"pyarrow write failed: {exc}"
    return True, None


def dependency_status() -> dict[str, bool]:
    return {
        name: importlib.util.find_spec(name) is not None
        for name in ("lerobot", "pyarrow", "pandas", "torch")
    }


def tensor_width(value: Any) -> int | None:
    if hasattr(value, "detach"):
        return int(value.detach().flatten().numel())
    if isinstance(value, list):
        return len(value)
    if isinstance(value, tuple):
        return len(value)
    return None


def package_level_lerobot_reload_smoke(
    output_dir: Path,
    dependencies: dict[str, bool],
    parquet_written: bool,
    layout_validation: dict[str, Any],
) -> dict[str, Any]:
    evidence: dict[str, Any] = {
        "checked": False,
        "ok": False,
        "repo_id": "tars/height-ai-converter-reload-smoke",
        "checked_features": [],
        "feature_widths": {},
        "episode_metadata_fields": [],
        "blocker": None,
        "safety_boundary": {
            "download_videos": False,
            "downloaded_model": False,
            "trained_policy": False,
            "connected_to_ros": False,
            "used_robot_hardware": False,
        },
    }
    if not dependencies.get("lerobot", False):
        evidence["blocker"] = "lerobot package unavailable"
        return evidence
    if not parquet_written:
        evidence["blocker"] = "parquet dataset was not written"
        return evidence
    if not layout_validation.get("ok"):
        evidence["blocker"] = "stdlib layout validation did not pass"
        return evidence

    evidence["checked"] = True
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        dataset = LeRobotDataset(
            repo_id=str(evidence["repo_id"]),
            root=output_dir,
            download_videos=False,
        )
        if len(dataset) < 1:
            raise ValueError("LeRobotDataset reload returned zero frames")
        item = dataset[0]
        required_features = ("action", "observation.state", "next.outcome")
        missing_features = [name for name in required_features if name not in item]
        if missing_features:
            raise ValueError(f"LeRobotDataset item missing features: {missing_features}")

        feature_widths = {
            name: tensor_width(item[name])
            for name in required_features + ("next.observation.state",)
            if name in item
        }
        episode_rows = list(getattr(dataset.meta, "episodes", []))
        if not episode_rows:
            raise ValueError("LeRobotDataset metadata has no episode rows")
        first_episode = dict(episode_rows[0])
        episode_metadata_fields = sorted(
            key
            for key in first_episode
            if key == "episode_source" or key.startswith("source_")
        )
        if "episode_source" not in episode_metadata_fields:
            raise ValueError("LeRobotDataset episode metadata missing episode_source")

        evidence.update(
            {
                "ok": True,
                "frame_count": int(len(dataset)),
                "episode_count": int(getattr(dataset, "num_episodes", len(episode_rows))),
                "meta_total_frames": int(getattr(dataset.meta, "total_frames")),
                "meta_total_episodes": int(getattr(dataset.meta, "total_episodes")),
                "checked_features": list(required_features),
                "feature_widths": feature_widths,
                "episode_metadata_fields": episode_metadata_fields,
            }
        )
    except Exception as exc:  # pragma: no cover - exercised only with optional package failure
        evidence["blocker"] = f"LeRobotDataset reload failed: {exc}"
    return evidence


def validate_vector_shape(
    row: dict[str, Any],
    features: dict[str, Any],
    key: str,
    row_index: int,
    errors: list[str],
) -> None:
    value = row.get(key)
    expected_shape = features.get(key, {}).get("shape")
    expected_width = expected_shape[0] if isinstance(expected_shape, list) and expected_shape else None
    if not isinstance(value, list):
        errors.append(f"data row {row_index} missing vector feature {key}")
        return
    if expected_width is not None and len(value) != expected_width:
        errors.append(
            f"data row {row_index} feature {key} width {len(value)} != {expected_width}"
        )


def validate_scalar_key(row: dict[str, Any], key: str, row_index: int, errors: list[str]) -> None:
    if key not in row:
        errors.append(f"data row {row_index} missing scalar feature {key}")


def validate_dataset_layout(output_dir: Path) -> dict[str, Any]:
    required_files = [
        Path("meta/info.json"),
        Path("meta/stats.json"),
        Path("meta/tasks.jsonl"),
        EPISODES_FILE.with_suffix(".jsonl"),
        DATA_FILE.with_suffix(".jsonl"),
        Path("tars/trace.jsonl"),
    ]
    checked_files: list[str] = []
    errors: list[str] = []
    for relative_path in required_files:
        path = output_dir / relative_path
        checked_files.append(str(relative_path))
        if not path.exists():
            errors.append(f"missing required file: {relative_path}")
    if errors:
        return {"ok": False, "checked_files": checked_files, "errors": errors}

    info = json.loads((output_dir / "meta" / "info.json").read_text(encoding="utf-8"))
    features = info.get("features")
    if not isinstance(features, dict):
        return {
            "ok": False,
            "checked_files": checked_files,
            "errors": ["meta/info.json missing features map"],
        }

    data_rows = read_jsonl(output_dir / DATA_FILE.with_suffix(".jsonl"))
    episode_rows = read_jsonl(output_dir / EPISODES_FILE.with_suffix(".jsonl"))
    task_rows = read_jsonl(output_dir / "meta" / "tasks.jsonl")
    trace_rows = read_jsonl(output_dir / "tars" / "trace.jsonl")

    vector_keys = ("observation.state", "next.observation.state", "action", "next.outcome")
    scalar_keys = (
        "timestamp",
        "frame_index",
        "episode_index",
        "index",
        "task_index",
        "next.reward",
        "next.done",
        "next.success",
    )
    for key in vector_keys + scalar_keys:
        if key not in features:
            errors.append(f"meta/info.json missing feature: {key}")

    for row_index, row in enumerate(data_rows):
        for key in vector_keys:
            validate_vector_shape(row, features, key, row_index, errors)
        for key in scalar_keys:
            validate_scalar_key(row, key, row_index, errors)

    for episode_index, episode in enumerate(episode_rows):
        from_index = json_safe_number(episode.get("dataset_from_index"))
        to_index = json_safe_number(episode.get("dataset_to_index"))
        length = json_safe_number(episode.get("length"))
        if from_index is None or to_index is None or length is None:
            errors.append(f"episode row {episode_index} missing dataset index coverage")
            continue
        from_index_int = int(from_index)
        to_index_int = int(to_index)
        length_int = int(length)
        if from_index_int < 0 or to_index_int > len(data_rows) or to_index_int < from_index_int:
            errors.append(f"episode row {episode_index} has invalid index range")
        if length_int != to_index_int - from_index_int:
            errors.append(f"episode row {episode_index} length does not match index range")
        if episode.get("episode_source") not in {"record_metadata", "input_file_fallback"}:
            errors.append(f"episode row {episode_index} has missing or unknown episode_source")

    if len(trace_rows) != len(data_rows):
        errors.append(f"trace row count {len(trace_rows)} != data row count {len(data_rows)}")
    if not task_rows:
        errors.append("meta/tasks.jsonl has no task rows")

    return {
        "ok": not errors,
        "checked_files": checked_files,
        "errors": errors,
        "data_rows": len(data_rows),
        "episode_rows": len(episode_rows),
        "task_rows": len(task_rows),
        "trace_rows": len(trace_rows),
    }


def feature_info(fps: float) -> dict[str, Any]:
    return {
        "observation.state": {
            "dtype": "float32",
            "shape": [len(STATE_FEATURE_NAMES)],
            "names": STATE_FEATURE_NAMES,
            "fps": fps,
        },
        "next.observation.state": {
            "dtype": "float32",
            "shape": [len(STATE_FEATURE_NAMES)],
            "names": STATE_FEATURE_NAMES,
            "fps": fps,
        },
        "action": {
            "dtype": "float32",
            "shape": [len(ACTION_FEATURE_NAMES)],
            "names": ACTION_FEATURE_NAMES,
            "fps": fps,
        },
        "next.outcome": {
            "dtype": "float32",
            "shape": [len(OUTCOME_TARGET_NAMES)],
            "names": OUTCOME_TARGET_NAMES,
            "fps": fps,
        },
        "timestamp": {"dtype": "float32", "shape": [1], "fps": fps},
        "frame_index": {"dtype": "int64", "shape": [1], "fps": fps},
        "episode_index": {"dtype": "int64", "shape": [1], "fps": fps},
        "index": {"dtype": "int64", "shape": [1], "fps": fps},
        "task_index": {"dtype": "int64", "shape": [1], "fps": fps},
        "next.reward": {"dtype": "float32", "shape": [1], "fps": fps},
        "next.done": {"dtype": "bool", "shape": [1], "fps": fps},
        "next.success": {"dtype": "bool", "shape": [1], "fps": fps},
    }


def convert_dataset(
    input_paths: list[Path],
    output_dir: Path,
    fps: float = DEFAULT_FPS,
    task: str = DEFAULT_TASK,
    overwrite: bool = False,
) -> dict[str, Any]:
    if fps <= 0.0:
        raise ValueError("fps must be > 0")
    if output_dir.exists():
        if not overwrite:
            raise FileExistsError(f"output already exists: {output_dir}")
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    stats = ConversionStats(input_files=[str(path) for path in input_paths])
    rows: list[dict[str, Any]] = []
    trace_rows: list[dict[str, Any]] = []
    episode_rows: list[dict[str, Any]] = []
    task_rows = [{"task_index": 0, "task": task}]

    for input_path in input_paths:
        episode_rows_data, episode_trace, source_info = build_episode_rows(
            input_path=input_path,
            episode_index=len(episode_rows),
            global_start_index=len(rows),
            task_index=0,
            task=task,
            fps=fps,
            stats=stats,
        )
        if not episode_rows_data:
            stats.skipped_input_files.append(str(input_path))
            continue
        stats.count_episode_source(source_info["episode_source"])
        start_index = len(rows)
        rows.extend(episode_rows_data)
        trace_rows.extend(episode_trace)
        episode_rows.append(
            episode_metadata(
                episode_rows_data,
                episode_index=len(episode_rows),
                start_index=start_index,
                task=task,
                source_info=source_info,
            )
        )

    if not rows:
        raise ValueError("no result records were converted")

    write_json(
        output_dir / "meta" / "info.json",
        {
            "codebase_version": LEROBOT_CODEBASE_VERSION,
            "tars_schema_version": SCHEMA_VERSION,
            "robot_type": "tars_mudflat_rescue_robot",
            "fps": fps,
            "total_episodes": len(episode_rows),
            "total_frames": len(rows),
            "total_tasks": len(task_rows),
            "total_videos": 0,
            "chunks_size": LEROBOT_CHUNKS_SIZE,
            "data_files_size_in_mb": LEROBOT_DATA_FILES_SIZE_IN_MB,
            "video_files_size_in_mb": LEROBOT_VIDEO_FILES_SIZE_IN_MB,
            "splits": {"train": f"0:{len(episode_rows)}"},
            "data_path": LEROBOT_DATA_PATH,
            "video_path": LEROBOT_VIDEO_PATH,
            "jsonl_data_path": str(DATA_FILE.with_suffix(".jsonl")),
            "parquet_data_path": str(DATA_FILE.with_suffix(".parquet")),
            "features": feature_info(fps),
            "format_note": "LeRobot v3-compatible Parquet metadata is written when pyarrow/pandas are available; JSONL is kept as a deterministic sidecar.",
        },
    )
    write_json(
        output_dir / "meta" / "stats.json",
        {
            "observation.state": vector_stats(rows, "observation.state"),
            "next.observation.state": vector_stats(rows, "next.observation.state"),
            "action": vector_stats(rows, "action"),
            "next.outcome": vector_stats(rows, "next.outcome"),
            "timestamp": scalar_stats(rows, "timestamp"),
            "next.reward": scalar_stats(rows, "next.reward"),
        },
    )
    write_jsonl(output_dir / "meta" / "tasks.jsonl", task_rows)
    write_jsonl(output_dir / EPISODES_FILE.with_suffix(".jsonl"), episode_rows)
    write_jsonl(output_dir / DATA_FILE.with_suffix(".jsonl"), rows)
    write_jsonl(output_dir / "tars" / "trace.jsonl", trace_rows)

    stats.parquet_written, stats.parquet_error = write_optional_parquet(
        output_dir,
        rows,
        episode_rows,
        task_rows,
    )
    layout_validation = validate_dataset_layout(output_dir)
    dependencies = dependency_status()
    lerobot_reload = package_level_lerobot_reload_smoke(
        output_dir=output_dir,
        dependencies=dependencies,
        parquet_written=stats.parquet_written,
        layout_validation=layout_validation,
    )

    report = {
        "ok": layout_validation["ok"],
        "schema_version": SCHEMA_VERSION,
        "output_dir": str(output_dir),
        "input_files": stats.input_files,
        "total_episodes": len(episode_rows),
        "total_frames": len(rows),
        "fps": fps,
        "task": task,
        "state_feature_names": STATE_FEATURE_NAMES,
        "action_feature_names": ACTION_FEATURE_NAMES,
        "action_name_to_code": ACTION_NAME_TO_CODE,
        "action_counts": stats.action_counts,
        "result_reasons": stats.result_reasons,
        "episode_sources": stats.episode_sources,
        "missing_state_features": stats.missing_state_features,
        "missing_action_features": stats.missing_action_features,
        "skipped_records": stats.skipped_records,
        "skipped_input_files": stats.skipped_input_files,
        "parquet_written": stats.parquet_written,
        "parquet_error": stats.parquet_error,
        "dependency_status": dependencies,
        "layout_validation_level": "stdlib_jsonl",
        "lerobot_reload_checked": lerobot_reload["checked"],
        "lerobot_reload_ok": lerobot_reload["ok"],
        "lerobot_reload_blocker": lerobot_reload["blocker"],
        "lerobot_reload_evidence": lerobot_reload,
        "layout_validation": layout_validation,
        "safety_boundary": {
            "ran_policy": False,
            "trained_model": False,
            "downloaded_model": False,
            "used_robot_hardware": False,
            "connected_to_ros": False,
        },
    }
    write_json(output_dir / "conversion_report.json", report)
    return report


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
    unique = []
    seen = set()
    for path in paths:
        resolved = path.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        unique.append(resolved)
    if not unique:
        raise FileNotFoundError("no input JSONL files matched")
    return unique


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Convert TARS height AI JSONL logs into a LeRobot-style dataset layout."
    )
    parser.add_argument(
        "--input",
        nargs="+",
        required=True,
        help="Input TARS height AI JSONL files or glob patterns.",
    )
    parser.add_argument(
        "--output",
        required=True,
        help="Output dataset directory.",
    )
    parser.add_argument(
        "--task",
        default=DEFAULT_TASK,
        help="Task string written to meta/tasks.",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=DEFAULT_FPS,
        help="Nominal dataset FPS. TARS height result delay defaults to 1 Hz.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Replace the output directory if it already exists.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    input_paths = expand_inputs(args.input)
    report = convert_dataset(
        input_paths=input_paths,
        output_dir=Path(args.output).resolve(),
        fps=args.fps,
        task=args.task,
        overwrite=args.overwrite,
    )
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
