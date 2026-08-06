from dataclasses import asdict
import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "convert_height_ai_dataset_to_lerobot.py"
)
REPO_ROOT = SCRIPT_PATH.parents[1]
BASELINE_SCRIPT_PATH = REPO_ROOT / "scripts" / "fit_height_result_baseline.py"
QUALITY_SCRIPT_PATH = REPO_ROOT / "scripts" / "report_height_dataset_quality.py"
AUDIT_SCRIPT_PATH = REPO_ROOT / "scripts" / "audit_height_ai_log_readiness.py"
GATE_SCRIPT_PATH = REPO_ROOT / "scripts" / "check_height_ai_data_acceptance_gate.py"
NON_PRIVATE_SAMPLE_PATH = (
    Path(__file__).resolve().parent
    / "fixtures"
    / "height_ai_non_private_sample.jsonl"
)
LOCAL_LEROBOT_DEPS = REPO_ROOT / ".venv-lerobot-full-site"
LOCAL_DATASET_DEPS = REPO_ROOT / ".venv-lerobot-dataset-site"

if LOCAL_LEROBOT_DEPS.exists():
    sys.path.insert(0, str(LOCAL_LEROBOT_DEPS))
if LOCAL_DATASET_DEPS.exists():
    sys.path.insert(0, str(LOCAL_DATASET_DEPS))


def load_converter():
    spec = importlib.util.spec_from_file_location(
        "convert_height_ai_dataset_to_lerobot",
        SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def load_baseline():
    spec = importlib.util.spec_from_file_location(
        "fit_height_result_baseline",
        BASELINE_SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def load_quality_report():
    spec = importlib.util.spec_from_file_location(
        "report_height_dataset_quality",
        QUALITY_SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def load_readiness_audit():
    spec = importlib.util.spec_from_file_location(
        "audit_height_ai_log_readiness",
        AUDIT_SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def load_acceptance_gate():
    spec = importlib.util.spec_from_file_location(
        "check_height_ai_data_acceptance_gate",
        GATE_SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def write_json(path, payload):
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def write_jsonl(path, records):
    path.write_text(
        "".join(json.dumps(record, ensure_ascii=False) + "\n" for record in records),
        encoding="utf-8",
    )


def read_jsonl(path):
    return [
        json.loads(line)
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]


def feature_index(names, name):
    return names.index(name)


def sample_state(**overrides):
    state = {
        "cmd_v": 0.20,
        "cmd_w": 0.0,
        "cmd_v_active": True,
        "height_allowed_by_drive": True,
        "height_state": "RECOVERY_MOVING",
        "height_current_down_mm": 20.0,
        "height_hold_down_mm": 20.0,
        "height_hold_reference_score": 0.55,
        "height_hold_reference_ekf_speed": 0.10,
        "height_has_hold_reference": True,
        "height_bottom_contact_latched": True,
        "height_recovery_base_down_mm": 20.0,
        "height_recovery_degraded_score": 0.40,
        "height_recovery_degraded_ekf_speed": 0.08,
        "height_recovery_step_index": 1,
        "height_recovery_target_down_mm": 25.0,
        "height_recovery_candidate_count": 1,
        "height_recovery_final_move": False,
        "height_recovery_invalid_return": False,
        "height_dataset_source_down_mm": 20.0,
        "height_dataset_target_down_mm": 25.0,
        "height_dataset_candidate_index": 1,
        "height_dataset_candidate_count": 3,
        "height_dataset_safe_candidate_count": 2,
        "has_filtered_odom": True,
        "ekf_speed": 0.10,
        "wheel_odom_speed": 0.20,
        "traction_efficiency": 0.50,
        "traction_sample_ready": True,
        "traction_sample_seq": 7,
        "wheel_speed_ready": True,
        "probe_required": True,
        "has_probe_angle": True,
        "probe_angle": 33.0,
        "probe_contact_detected": True,
        "current_load_l": 120.0,
        "current_load_r": 118.0,
        "current_std_l": 3.0,
        "current_std_r": 2.8,
        "current_std_avg": 2.9,
        "current_std_exceed_count": 0,
        "current_rough_count": 1,
        "current_shock_active": False,
        "current_std_baseline": 2.0,
        "current_baseline_sample_count": 12,
    }
    state.update(overrides)
    return state


def test_convert_height_ai_jsonl_to_lerobot_style_layout(tmp_path):
    converter = load_converter()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state = sample_state()
    result_state = sample_state(
        height_state="RECOVERY_MEASURING",
        height_current_down_mm=25.0,
        ekf_speed=0.15,
        traction_efficiency=0.75,
        current_std_avg=2.4,
    )
    records = [
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 10.0,
            "action_id": 1,
            "action": "height_recovery_candidate_move",
            "state": source_state,
            "metadata": {
                "target_down_mm": 25.0,
                "base_down_mm": 20.0,
                "candidate_index": 1,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 11.0,
            "action_id": 1,
            "action": "height_recovery_candidate_move",
            "source_state": source_state,
            "result_state": result_state,
            "outcome": {
                "delta_ekf_speed": 0.05,
                "delta_traction_efficiency": 0.25,
                "delta_current_std_avg": -0.5,
                "delta_height_current_down_mm": 5.0,
                "improved_ekf_speed": True,
                "improved_traction_efficiency": True,
                "reduced_current_std": True,
            },
            "metadata": {
                "target_down_mm": 25.0,
                "base_down_mm": 20.0,
                "candidate_index": 1,
            },
            "result_reason": "delay_elapsed",
        },
    ]
    write_jsonl(input_path, records)

    report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1.0,
        task="optimize test height",
    )

    info = json.loads((output_dir / "meta" / "info.json").read_text(encoding="utf-8"))
    data_rows = read_jsonl(output_dir / "data" / "chunk-000" / "file-000.jsonl")
    episode_rows = read_jsonl(output_dir / "meta" / "episodes" / "chunk-000" / "file-000.jsonl")
    trace_rows = read_jsonl(output_dir / "tars" / "trace.jsonl")

    assert report["total_frames"] == 1
    assert report["total_episodes"] == 1
    assert report["episode_sources"] == {"input_file_fallback": 1}
    assert report["layout_validation"]["ok"] is True
    assert report["layout_validation_level"] == "stdlib_jsonl"
    assert "lerobot_reload_evidence" in report
    if report["dependency_status"]["lerobot"] and report["parquet_written"]:
        assert report["lerobot_reload_checked"] is True
        assert report["lerobot_reload_ok"] is True
        assert report["lerobot_reload_blocker"] is None
        assert report["lerobot_reload_evidence"]["frame_count"] == 1
        assert report["lerobot_reload_evidence"]["episode_count"] == 1
    else:
        assert report["lerobot_reload_checked"] is False
        assert report["lerobot_reload_ok"] is False
        assert report["lerobot_reload_blocker"]
    assert set(report["dependency_status"]) == {"lerobot", "pyarrow", "pandas", "torch"}
    assert info["features"]["observation.state"]["shape"] == [len(converter.STATE_FEATURE_NAMES)]
    assert info["features"]["next.observation.state"]["shape"] == [len(converter.STATE_FEATURE_NAMES)]
    assert info["features"]["action"]["shape"] == [len(converter.ACTION_FEATURE_NAMES)]
    assert info["features"]["next.outcome"]["shape"] == [len(converter.OUTCOME_TARGET_NAMES)]
    assert "next.outcome" in data_rows[0]
    assert "next.observation.state" in data_rows[0]
    assert data_rows[0]["action"][0] == converter.ACTION_NAME_TO_CODE["height_recovery_candidate_move"]
    assert data_rows[0]["action"][1] == 25.0
    assert data_rows[0]["next.outcome"][
        feature_index(converter.OUTCOME_TARGET_NAMES, "delta_ekf_speed")
    ] == 0.05
    assert data_rows[0]["next.observation.state"][
        feature_index(converter.STATE_FEATURE_NAMES, "height_current_down_mm")
    ] == 25.0
    assert data_rows[0]["next.success"] is True
    assert data_rows[0]["next.done"] is True
    assert episode_rows[0]["dataset_from_index"] == 0
    assert episode_rows[0]["dataset_to_index"] == 1
    assert episode_rows[0]["episode_source"] == "input_file_fallback"
    assert trace_rows[0]["outcome"]["delta_ekf_speed"] == 0.05


def test_converter_maps_dataset_random_probe_and_dataset_states(tmp_path):
    converter = load_converter()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state = sample_state(
        height_state="DATASET_MOVING",
        height_current_down_mm=18.0,
        height_dataset_source_down_mm=18.0,
        height_dataset_target_down_mm=28.0,
        height_dataset_candidate_index=2,
        height_dataset_candidate_count=4,
        height_dataset_safe_candidate_count=3,
    )
    result_state = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        height_dataset_source_down_mm=18.0,
        height_dataset_target_down_mm=28.0,
        height_dataset_candidate_index=2,
        height_dataset_candidate_count=4,
        height_dataset_safe_candidate_count=3,
        ekf_speed=0.18,
    )
    records = [
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 20.0,
            "action_id": 10,
            "action": "height_dataset_random_probe_move",
            "state": source_state,
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 2,
                "candidate_count": 4,
                "safe_candidate_count": 3,
                "height_command_from_down_mm": 18.0,
                "height_command_target_down_mm": 28.0,
                "height_command_delta_down_mm": 10.0,
                "height_command_abs_delta_mm": 10.0,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 21.0,
            "action_id": 10,
            "action": "height_dataset_random_probe_move",
            "source_state": source_state,
            "result_state": result_state,
            "outcome": {
                "delta_ekf_speed": 0.08,
                "delta_height_current_down_mm": 10.0,
            },
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 2,
                "candidate_count": 4,
                "safe_candidate_count": 3,
                "height_command_from_down_mm": 18.0,
                "height_command_target_down_mm": 28.0,
                "height_command_delta_down_mm": 10.0,
                "height_command_abs_delta_mm": 10.0,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
    ]
    write_jsonl(input_path, records)

    report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1.0,
    )

    data_rows = read_jsonl(output_dir / "data" / "chunk-000" / "file-000.jsonl")
    row = data_rows[0]
    state_code_index = feature_index(converter.STATE_FEATURE_NAMES, "height_state_code")
    safe_candidate_index = feature_index(converter.ACTION_FEATURE_NAMES, "safe_candidate_count")
    command_direction_index = feature_index(converter.ACTION_FEATURE_NAMES, "height_command_direction")

    assert report["layout_validation"]["ok"] is True
    assert row["action"][0] == converter.ACTION_NAME_TO_CODE["height_dataset_random_probe_move"]
    assert row["action"][0] != converter.ACTION_NAME_TO_CODE["unknown"]
    assert row["observation.state"][state_code_index] == converter.HEIGHT_STATE_CODES["DATASET_MOVING"]
    assert row["next.observation.state"][state_code_index] == converter.HEIGHT_STATE_CODES["DATASET_MEASURING"]
    assert row["action"][safe_candidate_index] == 3.0
    assert row["action"][command_direction_index] == 1.0


def test_converter_uses_explicit_episode_metadata_record(tmp_path):
    converter = load_converter()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state = sample_state()
    result_state = sample_state(ekf_speed=0.12)
    records = [
        {
            "schema_version": 1,
            "record_type": "episode_metadata",
            "metadata": {
                "episode_id": "episode-001",
                "run_id": "run-20260701",
                "terrain": "mudflat-simulated",
            },
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 30.0,
            "action_id": 1,
            "action": "height_recovery_start",
            "state": source_state,
            "metadata": {},
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 31.0,
            "action_id": 1,
            "action": "height_recovery_start",
            "source_state": source_state,
            "result_state": result_state,
            "outcome": {"delta_ekf_speed": 0.02},
            "metadata": {},
        },
    ]
    write_jsonl(input_path, records)

    report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1.0,
    )

    episode_rows = read_jsonl(output_dir / "meta" / "episodes" / "chunk-000" / "file-000.jsonl")
    trace_rows = read_jsonl(output_dir / "tars" / "trace.jsonl")
    metadata = json.loads(episode_rows[0]["source_metadata_json"])

    assert report["episode_sources"] == {"record_metadata": 1}
    assert report["layout_validation"]["ok"] is True
    assert episode_rows[0]["episode_source"] == "record_metadata"
    assert episode_rows[0]["source_episode_id"] == "episode-001"
    assert episode_rows[0]["source_run_id"] == "run-20260701"
    assert metadata["terrain"] == "mudflat-simulated"
    assert trace_rows[0]["episode_source"] == "record_metadata"


def test_converter_writes_and_reloads_parquet_dataset_contract(tmp_path):
    pq = pytest.importorskip("pyarrow.parquet")
    converter = load_converter()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state = sample_state(height_state="DATASET_MOVING", height_current_down_mm=18.0)
    result_state = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        ekf_speed=0.20,
        traction_efficiency=0.80,
    )
    records = [
        {
            "schema_version": 1,
            "record_type": "episode_metadata",
            "metadata": {
                "episode_id": "parquet-smoke-001",
                "run_id": "run-parquet-smoke",
            },
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 40.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "state": source_state,
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 41.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "source_state": source_state,
            "result_state": result_state,
            "outcome": {
                "delta_ekf_speed": 0.10,
                "delta_traction_efficiency": 0.30,
                "delta_height_current_down_mm": 10.0,
            },
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
    ]
    write_jsonl(input_path, records)

    report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1.0,
    )

    data_rows = pq.read_table(output_dir / "data" / "chunk-000" / "file-000.parquet").to_pylist()
    episode_rows = pq.read_table(
        output_dir / "meta" / "episodes" / "chunk-000" / "file-000.parquet"
    ).to_pylist()
    task_rows = pq.read_table(output_dir / "meta" / "tasks.parquet").to_pylist()

    state_code_index = feature_index(converter.STATE_FEATURE_NAMES, "height_state_code")
    outcome_delta_index = feature_index(converter.OUTCOME_TARGET_NAMES, "delta_ekf_speed")

    assert report["parquet_written"] is True
    assert report["parquet_error"] is None
    assert report["dependency_status"]["pyarrow"] is True
    assert report["layout_validation"]["ok"] is True
    assert len(data_rows) == 1
    assert len(episode_rows) == 1
    assert len(task_rows) == 1
    assert data_rows[0]["action"][0] == converter.ACTION_NAME_TO_CODE["height_dataset_random_probe_move"]
    assert data_rows[0]["next.observation.state"][state_code_index] == converter.HEIGHT_STATE_CODES[
        "DATASET_MEASURING"
    ]
    assert data_rows[0]["next.outcome"][outcome_delta_index] == 0.10
    assert episode_rows[0]["episode_source"] == "record_metadata"
    assert episode_rows[0]["source_episode_id"] == "parquet-smoke-001"
    assert episode_rows[0]["length"] == 1


def test_converter_loads_with_lerobot_dataset_api(tmp_path):
    pytest.importorskip("lerobot")
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    converter = load_converter()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state = sample_state(height_state="DATASET_MOVING", height_current_down_mm=18.0)
    result_state = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        ekf_speed=0.20,
        traction_efficiency=0.80,
    )
    records = [
        {
            "schema_version": 1,
            "record_type": "episode_metadata",
            "metadata": {
                "episode_id": "lerobot-smoke-001",
                "run_id": "run-lerobot-smoke",
            },
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 50.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "state": source_state,
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 51.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "source_state": source_state,
            "result_state": result_state,
            "outcome": {
                "delta_ekf_speed": 0.10,
                "delta_traction_efficiency": 0.30,
                "delta_height_current_down_mm": 10.0,
            },
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
    ]
    write_jsonl(input_path, records)

    report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1,
        task="optimize test height",
    )

    dataset = LeRobotDataset(
        repo_id="tars/height-ai-smoke",
        root=output_dir,
        download_videos=False,
    )
    item = dataset[0]
    state_code_index = feature_index(converter.STATE_FEATURE_NAMES, "height_state_code")
    outcome_delta_index = feature_index(converter.OUTCOME_TARGET_NAMES, "delta_ekf_speed")

    assert report["parquet_written"] is True
    assert report["dependency_status"]["lerobot"] is True
    assert report["lerobot_reload_checked"] is True
    assert report["lerobot_reload_ok"] is True
    assert report["lerobot_reload_blocker"] is None
    assert report["lerobot_reload_evidence"]["frame_count"] == 1
    assert report["lerobot_reload_evidence"]["episode_count"] == 1
    assert report["lerobot_reload_evidence"]["meta_total_frames"] == 1
    assert report["lerobot_reload_evidence"]["meta_total_episodes"] == 1
    assert report["lerobot_reload_evidence"]["checked_features"] == [
        "action",
        "observation.state",
        "next.outcome",
    ]
    assert report["lerobot_reload_evidence"]["feature_widths"]["action"] == len(
        converter.ACTION_FEATURE_NAMES
    )
    assert report["lerobot_reload_evidence"]["feature_widths"]["observation.state"] == len(
        converter.STATE_FEATURE_NAMES
    )
    assert report["lerobot_reload_evidence"]["feature_widths"]["next.outcome"] == len(
        converter.OUTCOME_TARGET_NAMES
    )
    assert "episode_source" in report["lerobot_reload_evidence"]["episode_metadata_fields"]
    assert "source_episode_id" in report["lerobot_reload_evidence"]["episode_metadata_fields"]
    assert len(dataset) == 1
    assert dataset.num_episodes == 1
    assert dataset.meta.total_frames == 1
    assert dataset.meta.total_episodes == 1
    assert dataset.meta.info["codebase_version"] == converter.LEROBOT_CODEBASE_VERSION
    assert dataset.meta.episodes[0]["source_episode_id"] == "lerobot-smoke-001"
    assert item["task"] == "optimize test height"
    assert item["action"][0].item() == converter.ACTION_NAME_TO_CODE["height_dataset_random_probe_move"]
    assert item["next.observation.state"][state_code_index].item() == converter.HEIGHT_STATE_CODES[
        "DATASET_MEASURING"
    ]
    assert item["next.outcome"][outcome_delta_index].item() == pytest.approx(0.10)


def test_height_result_baseline_fits_from_lerobot_loaded_dataset(tmp_path):
    pytest.importorskip("lerobot")
    converter = load_converter()
    baseline = load_baseline()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state_1 = sample_state(height_state="DATASET_MOVING", height_current_down_mm=18.0)
    result_state_1 = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        ekf_speed=0.20,
        traction_efficiency=0.80,
    )
    source_state_2 = sample_state(height_state="DATASET_MOVING", height_current_down_mm=28.0)
    result_state_2 = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=23.0,
        ekf_speed=0.15,
        traction_efficiency=0.62,
    )
    records = [
        {
            "schema_version": 1,
            "record_type": "episode_metadata",
            "metadata": {
                "episode_id": "baseline-smoke-001",
                "run_id": "run-baseline-smoke",
            },
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 60.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "state": source_state_1,
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 61.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "source_state": source_state_1,
            "result_state": result_state_1,
            "outcome": {
                "delta_ekf_speed": 0.10,
                "delta_traction_efficiency": 0.30,
                "delta_height_current_down_mm": 10.0,
            },
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 62.0,
            "action_id": 2,
            "action": "height_dataset_random_probe_move",
            "state": source_state_2,
            "metadata": {
                "target_down_mm": 23.0,
                "base_down_mm": 28.0,
                "candidate_index": 2,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": -1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 63.0,
            "action_id": 2,
            "action": "height_dataset_random_probe_move",
            "source_state": source_state_2,
            "result_state": result_state_2,
            "outcome": {
                "delta_ekf_speed": -0.05,
                "delta_traction_efficiency": -0.18,
                "delta_height_current_down_mm": -5.0,
            },
            "metadata": {
                "target_down_mm": 23.0,
                "base_down_mm": 28.0,
                "candidate_index": 2,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": -1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
    ]
    write_jsonl(input_path, records)

    report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1,
        task="optimize test height",
    )
    summary = baseline.fit_height_result_baseline(
        dataset_root=output_dir,
        repo_id="tars/height-ai-baseline-smoke",
    )
    comparison = baseline.compare_height_result_baselines(
        dataset_root=output_dir,
        repo_id="tars/height-ai-baseline-comparison-smoke",
    )
    outcome_delta_index = feature_index(converter.OUTCOME_TARGET_NAMES, "delta_ekf_speed")

    assert report["parquet_written"] is True
    assert report["dependency_status"]["lerobot"] is True
    assert summary.frame_count == 2
    assert summary.episode_count == 1
    assert summary.split_rule == "chronological_tail_holdout"
    assert summary.eval_fraction == pytest.approx(0.2)
    assert summary.train_frame_count == 1
    assert summary.eval_frame_count == 1
    assert summary.input_feature_keys == ["observation.state", "action"]
    assert summary.target_feature_key == "next.outcome"
    assert summary.input_shape == [
        2,
        len(converter.STATE_FEATURE_NAMES) + len(converter.ACTION_FEATURE_NAMES),
    ]
    assert summary.target_shape == [2, len(converter.OUTCOME_TARGET_NAMES)]
    assert summary.prediction_shape == summary.target_shape
    assert summary.first_episode_metadata["source_episode_id"] == "baseline-smoke-001"
    assert summary.first_episode_metadata["source_run_id"] == "run-baseline-smoke"
    assert summary.first_episode_metadata["length"] == 2
    assert summary.first_target[outcome_delta_index] == pytest.approx(0.10)
    assert math.isfinite(summary.train_mse)
    assert math.isfinite(summary.eval_mse)
    assert summary.train_mse >= 0.0
    assert len(summary.first_prediction) == len(converter.OUTCOME_TARGET_NAMES)
    assert comparison.frame_count == 2
    assert comparison.episode_count == 1
    assert comparison.split_rule == "chronological_tail_holdout"
    assert comparison.train_frame_count == 1
    assert comparison.eval_frame_count == 1
    assert comparison.target_feature_key == "next.outcome"
    assert set(comparison.baselines) == {
        "zero_predictor",
        "previous_outcome_predictor",
        "ridge_predictor",
    }
    assert comparison.best_eval_baseline in comparison.baselines
    for entry in comparison.baselines.values():
        assert math.isfinite(entry.train_mse)
        assert math.isfinite(entry.eval_mse)
        assert entry.train_mse_is_finite is True
        assert entry.eval_mse_is_finite is True
        assert entry.prediction_shape == summary.target_shape
        assert len(entry.first_prediction) == len(converter.OUTCOME_TARGET_NAMES)
    assert comparison.baselines["zero_predictor"].first_prediction == [
        0.0 for _ in converter.OUTCOME_TARGET_NAMES
    ]
    assert comparison.baselines["previous_outcome_predictor"].first_prediction == [
        0.0 for _ in converter.OUTCOME_TARGET_NAMES
    ]


def test_height_result_baseline_rejects_too_small_eval_split():
    baseline = load_baseline()

    with pytest.raises(ValueError, match="requires at least 2 frames"):
        baseline.deterministic_train_eval_split(frame_count=1)

    with pytest.raises(ValueError, match="eval_fraction must be between 0 and 1"):
        baseline.deterministic_train_eval_split(frame_count=2, eval_fraction=0.0)


def test_non_private_height_ai_sample_split_baseline_uses_converted_dataset(tmp_path, capsys):
    pytest.importorskip("lerobot")
    converter = load_converter()
    baseline = load_baseline()
    output_dir = tmp_path / "lerobot_tars_fixture_baseline"

    conversion_report = converter.convert_dataset(
        input_paths=[NON_PRIVATE_SAMPLE_PATH],
        output_dir=output_dir,
        fps=1,
        task="optimize non-private fixture height",
    )
    summary = baseline.fit_height_result_baseline(
        dataset_root=output_dir,
        repo_id="tars/height-ai-fixture-split-baseline",
    )

    assert conversion_report["layout_validation"]["ok"] is True
    assert conversion_report["total_frames"] == 2
    assert summary.frame_count == 2
    assert summary.train_frame_count == 1
    assert summary.eval_frame_count == 1
    assert summary.split_rule == "chronological_tail_holdout"
    assert summary.input_feature_keys == ["observation.state", "action"]
    assert summary.target_feature_key == "next.outcome"
    assert summary.prediction_shape == summary.target_shape
    assert math.isfinite(summary.train_mse)
    assert math.isfinite(summary.eval_mse)
    assert summary.train_mse >= 0.0
    assert summary.eval_mse >= 0.0
    assert summary.first_episode_metadata["length"] == 2

    assert baseline.main([str(output_dir)]) == 0
    cli_summary = json.loads(capsys.readouterr().out)
    assert cli_summary["split_rule"] == "chronological_tail_holdout"
    assert cli_summary["train_frame_count"] == 1
    assert cli_summary["eval_frame_count"] == 1
    assert math.isfinite(cli_summary["train_mse"])
    assert math.isfinite(cli_summary["eval_mse"])

    assert baseline.main(["--compare", str(output_dir)]) == 0
    comparison_report = json.loads(capsys.readouterr().out)
    assert comparison_report["frame_count"] == 2
    assert comparison_report["target_feature_key"] == "next.outcome"
    assert comparison_report["train_frame_count"] == 1
    assert comparison_report["eval_frame_count"] == 1
    assert set(comparison_report["baselines"]) == {
        "zero_predictor",
        "previous_outcome_predictor",
        "ridge_predictor",
    }
    assert comparison_report["best_eval_baseline"] in comparison_report["baselines"]
    for entry in comparison_report["baselines"].values():
        assert math.isfinite(entry["train_mse"])
        assert math.isfinite(entry["eval_mse"])
        assert entry["train_mse_is_finite"] is True
        assert entry["eval_mse_is_finite"] is True


def test_height_dataset_quality_report_from_converted_artifacts(tmp_path, capsys):
    converter = load_converter()
    quality = load_quality_report()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    source_state_1 = sample_state(height_state="DATASET_MOVING", height_current_down_mm=18.0)
    result_state_1 = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        ekf_speed=0.20,
        traction_efficiency=0.80,
    )
    source_state_2 = sample_state(height_state="DATASET_MOVING", height_current_down_mm=28.0)
    result_state_2 = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=23.0,
        ekf_speed=0.15,
        traction_efficiency=0.62,
    )
    records = [
        {
            "schema_version": 1,
            "record_type": "episode_metadata",
            "metadata": {
                "episode_id": "quality-smoke-001",
                "run_id": "run-quality-smoke",
            },
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 70.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "state": source_state_1,
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 71.0,
            "action_id": 1,
            "action": "height_dataset_random_probe_move",
            "source_state": source_state_1,
            "result_state": result_state_1,
            "outcome": {
                "delta_ekf_speed": 0.10,
                "delta_traction_efficiency": 0.30,
                "delta_height_current_down_mm": 10.0,
            },
            "metadata": {
                "target_down_mm": 28.0,
                "base_down_mm": 18.0,
                "candidate_index": 1,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": 1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
        {
            "schema_version": 1,
            "record_type": "action",
            "timestamp_sec": 72.0,
            "action_id": 2,
            "action": "height_recovery_candidate_move",
            "state": source_state_2,
            "metadata": {
                "target_down_mm": 23.0,
                "base_down_mm": 28.0,
                "candidate_index": 2,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": -1.0,
                "height_command_executed": True,
            },
        },
        {
            "schema_version": 1,
            "record_type": "result",
            "timestamp_sec": 73.0,
            "action_id": 2,
            "action": "height_recovery_candidate_move",
            "source_state": source_state_2,
            "result_state": result_state_2,
            "outcome": {
                "delta_ekf_speed": -0.05,
                "delta_traction_efficiency": -0.18,
                "delta_height_current_down_mm": -5.0,
            },
            "metadata": {
                "target_down_mm": 23.0,
                "base_down_mm": 28.0,
                "candidate_index": 2,
                "candidate_count": 3,
                "safe_candidate_count": 2,
                "height_command_direction": -1.0,
                "height_command_executed": True,
            },
            "result_reason": "delay_elapsed",
        },
    ]
    write_jsonl(input_path, records)

    conversion_report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1,
        task="optimize test height",
    )
    report = quality.report_dataset_quality(output_dir)

    assert conversion_report["layout_validation"]["ok"] is True
    assert report["frame_count"] == 2
    assert report["episode_count"] == 1
    assert report["action_counts"] == {
        "height_dataset_random_probe_move": 1,
        "height_recovery_candidate_move": 1,
    }
    assert report["outcome_ranges"]["delta_ekf_speed"]["min"] == pytest.approx(-0.05)
    assert report["outcome_ranges"]["delta_ekf_speed"]["max"] == pytest.approx(0.10)
    assert report["outcome_ranges"]["delta_ekf_speed"]["mean"] == pytest.approx(0.025)
    assert report["outcome_ranges"]["delta_traction_efficiency"]["mean"] == pytest.approx(0.06)
    assert report["missing_feature_counts"]["action"]["selected_down_mm"] == 2
    assert report["missing_feature_counts"]["action_total"] > 0
    assert report["episode_lengths"]["values"] == [2]
    assert report["episode_lengths"]["summary"]["mean"] == 2.0
    assert report["target_distribution_summaries"]["delta_ekf_speed"]["positive_count"] == 1
    assert report["target_distribution_summaries"]["delta_ekf_speed"]["negative_count"] == 1
    assert report["target_distribution_summaries"]["delta_ekf_speed"]["zero_count"] == 0
    assert report["target_distribution_summaries"]["delta_wheel_odom_speed"]["zero_count"] == 2
    assert report["safety_boundary"]["read_raw_logs"] is False
    assert report["safety_boundary"]["connected_to_ros"] is False

    assert quality.main([str(output_dir)]) == 0
    printed_report = json.loads(capsys.readouterr().out)
    assert printed_report["action_counts"] == report["action_counts"]
    assert printed_report["episode_lengths"]["values"] == [2]


def test_height_ai_log_readiness_audit_accepts_convert_ready_log(tmp_path, capsys):
    converter = load_converter()
    audit = load_readiness_audit()
    input_path = tmp_path / "height_ai_dataset_ready.jsonl"
    source_state = sample_state(height_state="DATASET_MOVING", height_current_down_mm=18.0)
    result_state = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        ekf_speed=0.20,
        traction_efficiency=0.80,
    )
    outcome = {
        name: 0.0
        for name in converter.OUTCOME_TARGET_NAMES
    }
    outcome.update(
        {
            "delta_ekf_speed": 0.10,
            "delta_traction_efficiency": 0.30,
            "delta_height_current_down_mm": 10.0,
        }
    )
    write_jsonl(
        input_path,
        [
            {
                "schema_version": 1,
                "record_type": "episode_metadata",
                "metadata": {
                    "episode_id": "audit-ready-001",
                    "run_id": "run-audit-ready",
                },
            },
            {
                "schema_version": 1,
                "record_type": "action",
                "timestamp_sec": 80.0,
                "action_id": 1,
                "action": "height_dataset_random_probe_move",
                "state": source_state,
                "metadata": {"target_down_mm": 28.0},
            },
            {
                "schema_version": 1,
                "record_type": "result",
                "timestamp_sec": 81.0,
                "action_id": 1,
                "action": "height_dataset_random_probe_move",
                "result_state": result_state,
                "outcome": outcome,
                "metadata": {"target_down_mm": 28.0},
            },
        ],
    )

    file_report = audit.audit_log_readiness(input_path)
    aggregate_report = audit.audit_logs([input_path])

    assert file_report["status"] == "ready"
    assert file_report["readable_jsonl"] is True
    assert file_report["record_type_counts"]["action"] == 1
    assert file_report["record_type_counts"]["result"] == 1
    assert file_report["record_type_counts"]["episode_metadata"] == 1
    assert file_report["episode_metadata_source"] == "record_metadata"
    assert file_report["convert_ready_result_count"] == 1
    assert file_report["expected_converted_frame_count"] == 1
    assert file_report["results_with_any_outcome_target_count"] == 1
    assert file_report["outcome_target_coverage"]["delta_ekf_speed"] == 1
    assert file_report["outcome_target_coverage"]["delta_probe_angle"] == 1
    assert file_report["missing_key_counts"]["result_missing_action_id"] == 0
    assert file_report["blockers"] == []
    assert file_report["warnings"] == []
    assert file_report["safety_boundary"]["stored_raw_rows"] is False
    assert aggregate_report["status_counts"] == {"ready": 1}
    assert aggregate_report["total_expected_converted_frame_count"] == 1

    assert audit.main(["--input", str(input_path)]) == 0
    printed_report = json.loads(capsys.readouterr().out)
    printed_report_text = json.dumps(printed_report)
    assert printed_report["files"][0]["status"] == "ready"
    assert "audit-ready-001" not in printed_report_text
    assert "run-audit-ready" not in printed_report_text
    assert "cmd_v" not in printed_report_text


def test_height_ai_log_readiness_audit_blocks_incomplete_log(tmp_path):
    audit = load_readiness_audit()
    input_path = tmp_path / "height_ai_dataset_incomplete.jsonl"
    write_jsonl(
        input_path,
        [
            {
                "schema_version": 1,
                "record_type": "action",
                "timestamp_sec": 90.0,
                "action": "height_dataset_random_probe_move",
                "metadata": {"target_down_mm": 28.0},
            },
            {
                "schema_version": 1,
                "record_type": "result",
                "timestamp_sec": 91.0,
                "action": "height_dataset_random_probe_move",
                "outcome": {},
                "metadata": {"target_down_mm": 28.0},
            },
        ],
    )

    report = audit.audit_log_readiness(input_path)

    assert report["status"] == "blocked"
    assert report["record_type_counts"]["action"] == 1
    assert report["record_type_counts"]["result"] == 1
    assert report["episode_metadata_source"] == "input_file_fallback"
    assert report["convert_ready_result_count"] == 0
    assert report["expected_converted_frame_count"] == 0
    assert report["missing_key_counts"]["result_missing_action_id"] == 1
    assert report["missing_key_counts"]["result_missing_source_state_or_matching_action_state"] == 1
    assert report["missing_key_counts"]["result_missing_result_state"] == 1
    assert report["missing_key_counts"]["result_missing_all_outcome_targets"] == 1
    assert "no result records satisfy converter readiness" in report["blockers"]
    assert "no outcome target values found" in report["blockers"]
    assert "episode metadata will use input_file_fallback" in report["warnings"]


def test_non_private_height_ai_sample_runs_audit_convert_quality_flow(tmp_path, capsys):
    audit = load_readiness_audit()
    converter = load_converter()
    quality = load_quality_report()
    output_dir = tmp_path / "lerobot_tars_fixture_sample"

    audit_report = audit.audit_log_readiness(NON_PRIVATE_SAMPLE_PATH)
    conversion_report = converter.convert_dataset(
        input_paths=[NON_PRIVATE_SAMPLE_PATH],
        output_dir=output_dir,
        fps=1,
        task="optimize non-private fixture height",
    )
    quality_report = quality.report_dataset_quality(output_dir)

    assert NON_PRIVATE_SAMPLE_PATH.exists()
    assert audit_report["status"] == "ready"
    assert audit_report["record_type_counts"]["action"] == 2
    assert audit_report["record_type_counts"]["result"] == 2
    assert audit_report["record_type_counts"]["episode_metadata"] == 1
    assert audit_report["episode_metadata_source"] == "record_metadata"
    assert audit_report["convert_ready_result_count"] == 2
    assert audit_report["expected_converted_frame_count"] == 2
    assert audit_report["results_with_any_outcome_target_count"] == 2
    assert audit_report["outcome_target_coverage"]["delta_ekf_speed"] == 2
    assert audit_report["outcome_target_coverage"]["delta_probe_angle"] == 2
    assert audit_report["blockers"] == []
    assert audit_report["warnings"] == []

    assert conversion_report["layout_validation"]["ok"] is True
    assert conversion_report["total_frames"] == 2
    assert conversion_report["total_episodes"] == 1
    assert conversion_report["episode_sources"] == {"record_metadata": 1}
    assert conversion_report["safety_boundary"]["connected_to_ros"] is False
    assert conversion_report["safety_boundary"]["used_robot_hardware"] is False

    assert quality_report["frame_count"] == 2
    assert quality_report["episode_count"] == 1
    assert quality_report["action_counts"] == {
        "height_dataset_random_probe_move": 1,
        "height_recovery_candidate_move": 1,
    }
    assert quality_report["outcome_ranges"]["delta_ekf_speed"]["min"] == pytest.approx(-0.02)
    assert quality_report["outcome_ranges"]["delta_ekf_speed"]["max"] == pytest.approx(0.08)
    assert quality_report["outcome_ranges"]["delta_ekf_speed"]["mean"] == pytest.approx(0.03)
    assert quality_report["episode_lengths"]["values"] == [2]
    assert quality_report["target_distribution_summaries"]["delta_ekf_speed"]["positive_count"] == 1
    assert quality_report["target_distribution_summaries"]["delta_ekf_speed"]["negative_count"] == 1
    assert quality_report["safety_boundary"]["read_raw_logs"] is False

    assert audit.main(["--input", str(NON_PRIVATE_SAMPLE_PATH)]) == 0
    audit_cli_report = json.loads(capsys.readouterr().out)
    assert audit_cli_report["files"][0]["status"] == "ready"
    assert audit_cli_report["files"][0]["expected_converted_frame_count"] == 2

    assert quality.main([str(output_dir)]) == 0
    quality_cli_report = json.loads(capsys.readouterr().out)
    assert quality_cli_report["frame_count"] == 2
    assert quality_cli_report["action_counts"] == quality_report["action_counts"]


def test_height_ai_acceptance_gate_warns_for_fixture_minimum_flow(tmp_path, capsys):
    pytest.importorskip("lerobot")
    audit = load_readiness_audit()
    converter = load_converter()
    quality = load_quality_report()
    baseline = load_baseline()
    gate = load_acceptance_gate()
    output_dir = tmp_path / "lerobot_tars_fixture_gate"

    audit_report = audit.audit_logs([NON_PRIVATE_SAMPLE_PATH])
    conversion_report = converter.convert_dataset(
        input_paths=[NON_PRIVATE_SAMPLE_PATH],
        output_dir=output_dir,
        fps=1,
        task="optimize non-private fixture height",
    )
    quality_report = quality.report_dataset_quality(output_dir)
    baseline_report = asdict(
        baseline.fit_height_result_baseline(
            dataset_root=output_dir,
            repo_id="tars/height-ai-fixture-acceptance-gate",
        )
    )
    gate_report = gate.evaluate_acceptance_gate(
        audit_report=audit_report,
        conversion_report=conversion_report,
        quality_report=quality_report,
        baseline_report=baseline_report,
    )
    criteria = {item["name"]: item for item in gate_report["criteria"]}

    assert gate_report["status"] == "warning"
    assert criteria["audit_readiness"]["status"] == "pass"
    assert criteria["expected_converted_frame_count"]["status"] == "pass"
    assert criteria["episode_metadata"]["status"] == "pass"
    assert criteria["outcome_target_coverage"]["status"] == "pass"
    assert criteria["action_result_pairing"]["status"] == "pass"
    assert criteria["missing_feature_tolerance"]["status"] == "warning"
    assert criteria["episode_lengths"]["status"] == "pass"
    assert criteria["train_eval_split_eligibility"]["status"] == "warning"
    assert gate_report["minimum_rules"]["minimum_split_frame_count"] == 2
    assert gate_report["safety_boundary"]["read_raw_rows"] is False
    assert gate_report["safety_boundary"]["connected_to_ros"] is False

    audit_report_path = tmp_path / "audit_report.json"
    conversion_report_path = tmp_path / "conversion_report.json"
    quality_report_path = tmp_path / "quality_report.json"
    baseline_report_path = tmp_path / "baseline_report.json"
    write_json(audit_report_path, audit_report)
    write_json(conversion_report_path, conversion_report)
    write_json(quality_report_path, quality_report)
    write_json(baseline_report_path, baseline_report)

    assert gate.main(
        [
            "--audit-report",
            str(audit_report_path),
            "--conversion-report",
            str(conversion_report_path),
            "--quality-report",
            str(quality_report_path),
            "--baseline-report",
            str(baseline_report_path),
        ]
    ) == 0
    cli_report = json.loads(capsys.readouterr().out)
    cli_report_text = json.dumps(cli_report)
    assert cli_report["status"] == "warning"
    assert "fixture-sample-001" not in cli_report_text
    assert "run-fixture-sample" not in cli_report_text


def test_height_ai_acceptance_gate_fails_one_frame_dataset_without_split(tmp_path):
    audit = load_readiness_audit()
    converter = load_converter()
    quality = load_quality_report()
    gate = load_acceptance_gate()
    input_path = tmp_path / "height_ai_dataset_one_frame.jsonl"
    output_dir = tmp_path / "lerobot_tars_one_frame_gate"
    source_state = sample_state(height_state="DATASET_MOVING", height_current_down_mm=18.0)
    result_state = sample_state(
        height_state="DATASET_MEASURING",
        height_current_down_mm=28.0,
        ekf_speed=0.20,
        traction_efficiency=0.80,
    )
    outcome = {name: 0.0 for name in converter.OUTCOME_TARGET_NAMES}
    outcome.update(
        {
            "delta_ekf_speed": 0.10,
            "delta_wheel_odom_speed": 0.06,
            "delta_traction_efficiency": 0.30,
            "delta_current_std_avg": -0.40,
            "delta_height_current_down_mm": 10.0,
            "delta_probe_angle": 3.0,
        }
    )
    write_jsonl(
        input_path,
        [
            {
                "schema_version": 1,
                "record_type": "episode_metadata",
                "metadata": {
                    "episode_id": "one-frame-gate-001",
                    "run_id": "run-one-frame-gate",
                },
            },
            {
                "schema_version": 1,
                "record_type": "action",
                "timestamp_sec": 100.0,
                "action_id": 1,
                "action": "height_dataset_random_probe_move",
                "state": source_state,
                "metadata": {
                    "target_down_mm": 28.0,
                    "base_down_mm": 18.0,
                    "candidate_index": 1,
                    "candidate_count": 3,
                    "safe_candidate_count": 2,
                },
            },
            {
                "schema_version": 1,
                "record_type": "result",
                "timestamp_sec": 101.0,
                "action_id": 1,
                "action": "height_dataset_random_probe_move",
                "source_state": source_state,
                "result_state": result_state,
                "outcome": outcome,
                "metadata": {
                    "target_down_mm": 28.0,
                    "base_down_mm": 18.0,
                    "candidate_index": 1,
                    "candidate_count": 3,
                    "safe_candidate_count": 2,
                },
                "result_reason": "delay_elapsed",
            },
        ],
    )

    audit_report = audit.audit_logs([input_path])
    conversion_report = converter.convert_dataset(
        input_paths=[input_path],
        output_dir=output_dir,
        fps=1,
        task="optimize one-frame gate test height",
    )
    quality_report = quality.report_dataset_quality(output_dir)
    gate_report = gate.evaluate_acceptance_gate(
        audit_report=audit_report,
        conversion_report=conversion_report,
        quality_report=quality_report,
        baseline_report={},
    )
    criteria = {item["name"]: item for item in gate_report["criteria"]}

    assert gate_report["status"] == "fail"
    assert criteria["expected_converted_frame_count"]["status"] == "pass"
    assert criteria["episode_lengths"]["status"] == "warning"
    assert criteria["train_eval_split_eligibility"]["status"] == "fail"
    assert "requires at least two frames" in criteria["train_eval_split_eligibility"]["summary"]


def test_convert_raises_when_no_result_records(tmp_path):
    converter = load_converter()
    input_path = tmp_path / "height_ai_dataset.jsonl"
    output_dir = tmp_path / "lerobot_tars"
    write_jsonl(
        input_path,
        [
            {
                "schema_version": 1,
                "record_type": "action",
                "timestamp_sec": 10.0,
                "action_id": 1,
                "action": "height_recovery_start",
                "state": sample_state(),
                "metadata": {},
            }
        ],
    )

    try:
        converter.convert_dataset(
            input_paths=[input_path],
            output_dir=output_dir,
            fps=1.0,
        )
    except ValueError as exc:
        assert "no result records" in str(exc)
    else:
        raise AssertionError("expected ValueError for dataset without result records")
