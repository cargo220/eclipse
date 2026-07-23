import json

from eclipse_pkg.ai_dataset_logger import (
    DEFAULT_RESULT_DELAY_SEC,
    HeightAiDatasetLogger,
    HeightAiDatasetLoggerConfig,
    SAFE_METADATA_FIELDS,
)


def test_disabled_logger_does_not_create_dataset_file(tmp_path):
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=False, output_dir=str(tmp_path))
    )

    action_id = logger.record_action(
        "height_recovery_start",
        {"ekf_speed": 0.10},
        {"recovery_reason": "test"},
    )

    assert action_id is None
    assert logger.path is None
    assert list(tmp_path.iterdir()) == []


def test_logger_writes_action_and_delayed_result(tmp_path):
    now = [100.0]
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(
            enabled=True,
            output_dir=str(tmp_path),
            result_delay_sec=1.0,
        ),
        clock=lambda: now[0],
    )

    action_id = logger.record_action(
        "height_recovery_candidate_move",
        {
            "ekf_speed": 0.10,
            "wheel_odom_speed": 0.20,
            "traction_efficiency": 0.50,
            "current_std_avg": 3.0,
            "height_current_down_mm": 20.0,
        },
        {"target_down_mm": 25.0},
    )
    now[0] = 100.5
    logger.record_result_if_due(
        {
            "ekf_speed": 0.15,
            "wheel_odom_speed": 0.20,
            "traction_efficiency": 0.75,
            "current_std_avg": 2.5,
            "height_current_down_mm": 25.0,
        }
    )

    assert action_id == 1
    assert logger.pending_count == 1

    now[0] = 101.1
    logger.record_result_if_due(
        {
            "ekf_speed": 0.15,
            "wheel_odom_speed": 0.20,
            "traction_efficiency": 0.75,
            "current_std_avg": 2.5,
            "height_current_down_mm": 25.0,
        }
    )
    logger.close()

    assert logger.pending_count == 0
    records = [
        json.loads(line)
        for line in logger.path.read_text(encoding="utf-8").splitlines()
    ]

    assert [record["record_type"] for record in records] == ["action", "result"]
    assert records[0]["action_id"] == 1
    assert records[0]["metadata"]["target_down_mm"] == 25.0
    assert records[1]["action_id"] == 1
    assert records[1]["result_reason"] == "delay_elapsed"
    assert records[1]["outcome"]["delta_ekf_speed"] == 0.04999999999999999
    assert records[1]["outcome"]["improved_ekf_speed"] is True
    assert records[1]["outcome"]["improved_traction_efficiency"] is True
    assert records[1]["outcome"]["reduced_current_std"] is True


def test_default_result_delay_is_one_second(tmp_path):
    now = [0.0]
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=True, output_dir=str(tmp_path)),
        clock=lambda: now[0],
    )

    assert DEFAULT_RESULT_DELAY_SEC == 1.0
    assert logger.config.result_delay_sec == 1.0

    logger.record_action("height_recovery_start", {"ekf_speed": 0.10})
    now[0] = 0.9
    logger.record_result_if_due({"ekf_speed": 0.20})
    assert logger.pending_count == 1

    now[0] = 1.0
    logger.record_result_if_due({"ekf_speed": 0.20})
    logger.close()

    records = [
        json.loads(line)
        for line in logger.path.read_text(encoding="utf-8").splitlines()
    ]
    assert logger.pending_count == 0
    assert [record["record_type"] for record in records] == ["action", "result"]


def test_logger_writes_safe_episode_metadata_action_and_full_outcome(tmp_path):
    now = [200.0]
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=True, output_dir=str(tmp_path)),
        clock=lambda: now[0],
    )

    logger.record_episode_metadata(
        episode_id="episode-non-private-001",
        run_id="run-non-private-001",
        metadata={
            "capture_mode": "dry_run",
            "dataset_purpose": "height_ai_acceptance_gate",
            "terrain": "non_private_mudflat",
            "surface_condition": "synthetic_soft_surface",
            "token": "must_not_be_written",
            "raw_payload": {"must_not": "be_written"},
        },
    )
    action_id = logger.record_action(
        "height_dataset_random_probe_move",
        {
            "ekf_speed": 0.10,
            "wheel_odom_speed": 0.20,
            "traction_efficiency": 0.50,
            "current_std_avg": 3.0,
            "height_current_down_mm": 20.0,
            "probe_angle": 30.0,
        },
        {"target_down_mm": 25.0},
    )
    now[0] = 201.1
    logger.record_result_if_due(
        {
            "ekf_speed": 0.15,
            "wheel_odom_speed": 0.24,
            "traction_efficiency": 0.75,
            "current_std_avg": 2.5,
            "height_current_down_mm": 25.0,
            "probe_angle": 33.0,
        }
    )
    logger.close()

    records = [
        json.loads(line)
        for line in logger.path.read_text(encoding="utf-8").splitlines()
    ]
    metadata_record, action_record, result_record = records

    assert [record["record_type"] for record in records] == [
        "episode_metadata",
        "action",
        "result",
    ]
    assert set(metadata_record["metadata"]) <= SAFE_METADATA_FIELDS
    assert metadata_record["metadata"] == {
        "capture_mode": "dry_run",
        "dataset_purpose": "height_ai_acceptance_gate",
        "episode_id": "episode-non-private-001",
        "run_id": "run-non-private-001",
        "surface_condition": "synthetic_soft_surface",
        "terrain": "non_private_mudflat",
    }
    assert "token" not in json.dumps(metadata_record)
    assert "raw_payload" not in json.dumps(metadata_record)
    assert action_id == 1
    assert action_record["action_id"] == 1
    assert result_record["action_id"] == 1
    assert result_record["result_reason"] == "delay_elapsed"
    assert result_record["outcome"]["delta_ekf_speed"] == 0.04999999999999999
    assert result_record["outcome"]["delta_wheel_odom_speed"] == 0.03999999999999998
    assert result_record["outcome"]["delta_traction_efficiency"] == 0.25
    assert result_record["outcome"]["delta_current_std_avg"] == -0.5
    assert result_record["outcome"]["delta_height_current_down_mm"] == 5.0
    assert result_record["outcome"]["delta_probe_angle"] == 3.0
    assert result_record["outcome"]["improved_ekf_speed"] is True
    assert result_record["outcome"]["improved_traction_efficiency"] is True
    assert result_record["outcome"]["reduced_current_std"] is True


def test_flush_pending_results_marks_reason(tmp_path):
    now = [10.0]
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=True, output_dir=str(tmp_path)),
        clock=lambda: now[0],
    )

    logger.record_action("height_recovery_select", {"ekf_speed": 0.10})
    now[0] = 10.2
    logger.flush_pending_results({"ekf_speed": 0.12}, reason="shutdown")
    logger.close()

    records = [
        json.loads(line)
        for line in logger.path.read_text(encoding="utf-8").splitlines()
    ]
    assert logger.pending_count == 0
    assert records[-1]["record_type"] == "result"
    assert records[-1]["result_reason"] == "shutdown"
