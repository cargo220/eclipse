import json

import pytest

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


def test_outcome_prefers_window_averages_over_instantaneous(tmp_path):
    now = [50.0]
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=True, output_dir=str(tmp_path)),
        clock=lambda: now[0],
    )

    logger.record_action(
        "dataset_random_probe",
        {
            "ekf_speed": 0.10,
            "traction_efficiency": 0.50,
            "wheel_odom_speed": 0.20,
            "current_std_avg": 3.0,
            "height_current_down_mm": 20.0,
        },
        {"target_down_mm": 30.0},
    )
    now[0] = 51.1
    logger.record_result_if_due(
        {
            "ekf_speed": 0.99,
            "traction_efficiency": 0.99,
            "wheel_odom_speed": 0.24,
            "current_std_avg": 2.5,
            "height_current_down_mm": 30.0,
            "window_avg_ekf_speed": 0.16,
            "window_avg_traction_efficiency": 0.70,
            "window_sample_count": 8,
        }
    )
    logger.close()

    records = [
        json.loads(line)
        for line in logger.path.read_text(encoding="utf-8").splitlines()
    ]
    result = records[-1]
    assert result["record_type"] == "result"
    assert result["result_state"]["window_avg_ekf_speed"] == 0.16
    assert result["result_state"]["window_avg_traction_efficiency"] == 0.70
    assert result["result_state"]["window_sample_count"] == 8
    assert result["result_state"]["ekf_speed"] == 0.99
    assert result["outcome"]["delta_ekf_speed"] == pytest.approx(0.06)
    assert result["outcome"]["delta_traction_efficiency"] == pytest.approx(0.20)
    assert result["outcome"]["delta_wheel_odom_speed"] == pytest.approx(0.04)
    assert result["outcome"]["improved_ekf_speed"] is True
    assert result["outcome"]["improved_traction_efficiency"] is True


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


def test_records_carry_monotonic_ns_and_wall_clock_ns(tmp_path):
    """ora-3 조치 ③: monotonic + 벽시계 이중 스탬프.

    timestamp_sec(monotonic)는 하위호환 유지, timestamp_monotonic_ns와
    wall_time_ns(정수 ns)가 모든 레코드에 함께 기록되어야 rosbag 등
    외부 시간축과 정합할 수 있다.
    """
    now = [3710.16]
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=True, output_dir=str(tmp_path)),
        clock=lambda: now[0],
    )

    logger.record_episode_metadata(run_id="stamp-test")
    logger.record_action("dataset_random_probe", {"ekf_speed": 0.10})
    now[0] = 3711.2
    logger.record_result_if_due({"ekf_speed": 0.12})
    logger.close()

    records = [
        json.loads(line)
        for line in logger.path.read_text(encoding="utf-8").splitlines()
    ]
    assert len(records) == 3
    for record in records:
        stamp_fields = {"timestamp_sec", "timestamp_monotonic_ns", "wall_time_ns"}
        assert stamp_fields <= set(record), f"스탬프 필드 누락: {record['record_type']}"
        assert isinstance(record["timestamp_monotonic_ns"], int)
        assert isinstance(record["wall_time_ns"], int)
        assert record["timestamp_monotonic_ns"] > 0
        # 벽시계는 에포크 기준이라 부팅 기준 monotonic보다 항상 훨씬 크다
        assert record["wall_time_ns"] > record["timestamp_monotonic_ns"]
    assert records[0]["timestamp_monotonic_ns"] == int(round(3710.16 * 1_000_000_000))


def test_disable_after_error_is_announced_not_silent(tmp_path, capsys):
    """ora-3 조치 ②: 로거 영구 비활성 시 반드시 stderr 고지 (조용한 죽음 금지)."""
    logger = HeightAiDatasetLogger(
        HeightAiDatasetLoggerConfig(enabled=True, output_dir=str(tmp_path)),
    )

    # 잘못된 record_type은 ValueError → safe 래퍼가 잡고 로거를 비활성화
    logger.safe_record_episode_metadata(record_type="not_a_real_record_type")

    assert logger.enabled is False
    stderr_output = capsys.readouterr().err
    assert "permanently disabled" in stderr_output
