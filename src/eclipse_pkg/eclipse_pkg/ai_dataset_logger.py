"""Best-effort JSONL logger for future height-policy AI datasets.

The logger is intentionally independent from ROS and Dynamixel code.  Control
loops can call it at decision points, but logging failures must never change the
robot behavior.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import json
import logging
import math
import os
import sys
import time
from typing import Any, Callable


LOGGER = logging.getLogger("height_ai_dataset_logger")

ENV_ENABLE = "TARS_AI_DATASET_LOG"
ENV_DIR = "TARS_AI_DATASET_DIR"
DEFAULT_OUTPUT_DIR = "datasets/ai_height_policy"
DEFAULT_RESULT_DELAY_SEC = 1.0
SCHEMA_VERSION = 1
METADATA_RECORD_TYPES = {"episode_metadata", "run_metadata"}
SAFE_METADATA_FIELDS = {
    "episode_id",
    "run_id",
    "source_episode_id",
    "source_run_id",
    "capture_mode",
    "dataset_purpose",
    "terrain",
    "surface_condition",
    "test_context",
}


def _env_enabled(value: str | None) -> bool:
    if value is None:
        return False
    return value.strip().lower() in {"1", "true", "yes", "on"}


@dataclass
class HeightAiDatasetLoggerConfig:
    enabled: bool = False
    output_dir: str = DEFAULT_OUTPUT_DIR
    result_delay_sec: float = DEFAULT_RESULT_DELAY_SEC
    flush_each_write: bool = True

    @classmethod
    def from_env(cls) -> "HeightAiDatasetLoggerConfig":
        return cls(
            enabled=_env_enabled(os.environ.get(ENV_ENABLE)),
            output_dir=os.environ.get(ENV_DIR, DEFAULT_OUTPUT_DIR),
        )


@dataclass
class PendingHeightAction:
    action_id: int
    action: str
    started_at_sec: float
    source_state: dict[str, Any]
    metadata: dict[str, Any] = field(default_factory=dict)


class HeightAiDatasetLogger:
    """Writes action/result records for AI dataset collection.

    Public ``safe_*`` methods swallow all exceptions.  Use those from control
    code so dataset logging cannot stop motor commands or ROS callbacks.
    """

    def __init__(
        self,
        config: HeightAiDatasetLoggerConfig | None = None,
        clock: Callable[[], float] | None = None,
    ) -> None:
        self.config = config if config is not None else HeightAiDatasetLoggerConfig.from_env()
        self.clock = clock if clock is not None else time.monotonic
        self.enabled = bool(self.config.enabled)
        self.path: Path | None = None
        self._file = None
        self._next_action_id = 1
        self._pending: list[PendingHeightAction] = []

        self._disable_announced = False  # 영구 비활성 알림을 1회만 내보내기 위한 플래그

        if self.enabled:
            self._open()

    @property
    def pending_count(self) -> int:
        return len(self._pending)

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None

    def safe_record_state(self, state: dict[str, Any], context: str) -> None:
        try:
            self.record_state(state, context)
        except Exception as exc:
            self._disable_after_error(f"record_state({context}) failed: {exc!r}")

    def safe_record_episode_metadata(
        self,
        episode_id: str | None = None,
        run_id: str | None = None,
        metadata: dict[str, Any] | None = None,
        record_type: str = "episode_metadata",
    ) -> None:
        try:
            self.record_episode_metadata(
                episode_id=episode_id,
                run_id=run_id,
                metadata=metadata,
                record_type=record_type,
            )
        except Exception as exc:
            self._disable_after_error(f"record_episode_metadata({record_type}) failed: {exc!r}")

    def safe_record_action(
        self,
        action: str,
        state: dict[str, Any],
        metadata: dict[str, Any] | None = None,
    ) -> int | None:
        try:
            return self.record_action(action, state, metadata)
        except Exception as exc:
            self._disable_after_error(f"record_action({action}) failed: {exc!r}")
            return None

    def safe_record_result_if_due(self, state: dict[str, Any]) -> None:
        try:
            self.record_result_if_due(state)
        except Exception as exc:
            self._disable_after_error(f"record_result_if_due failed: {exc!r}")

    def safe_flush_pending_results(self, state: dict[str, Any], reason: str) -> None:
        try:
            self.flush_pending_results(state, reason)
        except Exception as exc:
            self._disable_after_error(f"flush_pending_results({reason}) failed: {exc!r}")

    def record_state(self, state: dict[str, Any], context: str) -> None:
        if not self.enabled:
            return
        self._write_record(
            {
                "schema_version": SCHEMA_VERSION,
                "record_type": "state",
                **self._now_record_fields(),
                "context": context,
                "state": _json_safe(state),
            }
        )

    def record_episode_metadata(
        self,
        episode_id: str | None = None,
        run_id: str | None = None,
        metadata: dict[str, Any] | None = None,
        record_type: str = "episode_metadata",
    ) -> None:
        if not self.enabled:
            return
        if record_type not in METADATA_RECORD_TYPES:
            raise ValueError(f"unsupported metadata record_type: {record_type}")

        safe_metadata = _safe_metadata_payload(
            episode_id=episode_id,
            run_id=run_id,
            metadata=metadata or {},
        )
        self._write_record(
            {
                "schema_version": SCHEMA_VERSION,
                "record_type": record_type,
                **self._now_record_fields(),
                "metadata": safe_metadata,
            }
        )

    def record_action(
        self,
        action: str,
        state: dict[str, Any],
        metadata: dict[str, Any] | None = None,
    ) -> int | None:
        if not self.enabled:
            return None

        action_id = self._next_action_id
        self._next_action_id += 1
        source_state = _json_safe(state)
        safe_metadata = _json_safe(metadata or {})
        now_fields = self._now_record_fields()
        now_sec = now_fields["timestamp_sec"]

        self._pending.append(
            PendingHeightAction(
                action_id=action_id,
                action=action,
                started_at_sec=now_sec,
                source_state=source_state,
                metadata=safe_metadata,
            )
        )
        self._write_record(
            {
                "schema_version": SCHEMA_VERSION,
                "record_type": "action",
                **now_fields,
                "action_id": action_id,
                "action": action,
                "state": source_state,
                "metadata": safe_metadata,
            }
        )
        return action_id

    def record_result_if_due(self, state: dict[str, Any]) -> None:
        if not self.enabled or not self._pending:
            return

        now_fields = self._now_record_fields()
        now_sec = now_fields["timestamp_sec"]
        result_state = _json_safe(state)
        remaining: list[PendingHeightAction] = []
        for pending in self._pending:
            if now_sec - pending.started_at_sec >= self.config.result_delay_sec:
                self._write_result_record(
                    pending, result_state, now_fields, reason="delay_elapsed"
                )
            else:
                remaining.append(pending)
        self._pending = remaining

    def flush_pending_results(self, state: dict[str, Any], reason: str) -> None:
        if not self.enabled or not self._pending:
            return

        now_fields = self._now_record_fields()
        result_state = _json_safe(state)
        for pending in self._pending:
            self._write_result_record(pending, result_state, now_fields, reason=reason)
        self._pending = []

    def _open(self) -> None:
        try:
            output_dir = Path(self.config.output_dir).expanduser()
            if not output_dir.is_absolute():
                output_dir = Path.cwd() / output_dir
            output_dir.mkdir(parents=True, exist_ok=True)
            filename = f"height_ai_dataset_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
            self.path = output_dir / filename
            self._file = self.path.open("a", encoding="utf-8")
        except OSError as exc:
            self._disable_after_error(
                f"dataset file open failed under {self.config.output_dir}: {exc}"
            )

    def _now(self) -> float:
        return float(self.clock())

    def _now_record_fields(self) -> dict[str, Any]:
        """레코드 타임스탬프 필드: monotonic 호환 + monotonic ns + 벽시계 ns.

        ora-3 리뷰 P1-2 수리: 기존 timestamp_sec는 부팅 기준 monotonic이라
        rosbag/plotjuggler 등 외부 시간축과 정합이 원천 불가했다. 벽시계를
        time_ns 정수로 함께 기록해 외부 정합 경로를 만든다.
        timestamp_sec(monotonic)는 기존 컨버터/스크립트 호환을 위해 유지한다.
        """
        mono_sec = self._now()
        return {
            "timestamp_sec": mono_sec,
            "timestamp_monotonic_ns": int(round(mono_sec * 1_000_000_000)),
            "wall_time_ns": time.time_ns(),
        }

    def _write_result_record(
        self,
        pending: PendingHeightAction,
        result_state: dict[str, Any],
        now_fields: dict[str, Any],
        reason: str,
    ) -> None:
        self._write_record(
            {
                "schema_version": SCHEMA_VERSION,
                "record_type": "result",
                **now_fields,
                "action_id": pending.action_id,
                "action": pending.action,
                "source_state": pending.source_state,
                "result_state": result_state,
                "outcome": _build_outcome(pending.source_state, result_state),
                "metadata": pending.metadata,
                "result_reason": reason,
            }
        )

    def _write_record(self, record: dict[str, Any]) -> None:
        if not self.enabled:
            return
        if self._file is None:
            self._open()
        if self._file is None:
            return

        self._file.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
        if self.config.flush_each_write:
            self._file.flush()

    def _disable_after_error(self, reason: str) -> None:
        """치명 오류로 로거를 영구 비활성화한다.

        ora-3 리뷰 P1-1 수리: 이전에는 로그 한 줄 없이 조용히 비활성화되어
        디스크 풀/권한 오류 시 세션 전체가 기록 0건으로 끝나도 운영자가 알 수
        없었다. 최초 1회 반드시 stderr + ERROR 로그로 알린다 (ROS 무의존).
        """
        if not self._disable_announced:
            self._disable_announced = True
            message = f"height AI dataset logger permanently disabled: {reason}"
            LOGGER.error(message)
            print(f"[height_ai_dataset_logger] ERROR: {message}", file=sys.stderr, flush=True)
        self.enabled = False
        self.close()


# result_state 에 측정 윈도우 평균이 있으면 해당 키의 after 값으로 쓴다.
# 없으면 기존처럼 순시 스냅샷을 쓴다 (shutdown flush, 옛 로그).
_OUTCOME_AFTER_WINDOW_KEYS = {
    "ekf_speed": "window_avg_ekf_speed",
    "traction_efficiency": "window_avg_traction_efficiency",
}


def _build_outcome(source_state: dict[str, Any], result_state: dict[str, Any]) -> dict[str, Any]:
    outcome: dict[str, Any] = {}
    for key in (
        "ekf_speed",
        "wheel_odom_speed",
        "traction_efficiency",
        "current_std_avg",
        "height_current_down_mm",
        "probe_angle",
    ):
        before = _as_number(source_state.get(key))
        window_key = _OUTCOME_AFTER_WINDOW_KEYS.get(key)
        after = None
        if window_key is not None:
            after = _as_number(result_state.get(window_key))
        if after is None:
            after = _as_number(result_state.get(key))
        if before is None or after is None:
            continue
        outcome[f"delta_{key}"] = after - before

    delta_ekf_speed = _as_number(outcome.get("delta_ekf_speed"))
    if delta_ekf_speed is not None:
        outcome["improved_ekf_speed"] = delta_ekf_speed > 0.0

    delta_traction = _as_number(outcome.get("delta_traction_efficiency"))
    if delta_traction is not None:
        outcome["improved_traction_efficiency"] = delta_traction > 0.0

    delta_current_std = _as_number(outcome.get("delta_current_std_avg"))
    if delta_current_std is not None:
        outcome["reduced_current_std"] = delta_current_std < 0.0

    return outcome


def _as_number(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _safe_metadata_payload(
    episode_id: str | None,
    run_id: str | None,
    metadata: dict[str, Any],
) -> dict[str, Any]:
    payload: dict[str, Any] = {}
    if episode_id is not None:
        payload["episode_id"] = str(episode_id)
    if run_id is not None:
        payload["run_id"] = str(run_id)

    for key, value in metadata.items():
        key = str(key)
        if key not in SAFE_METADATA_FIELDS or key in {"episode_id", "run_id"}:
            continue
        safe_value = _safe_metadata_scalar(value)
        if safe_value is not None:
            payload[key] = safe_value
    return payload


def _safe_metadata_scalar(value: Any) -> Any:
    if isinstance(value, bool) or isinstance(value, str) or isinstance(value, int):
        return value
    if isinstance(value, float):
        if math.isfinite(value):
            return value
        return None
    return None


def _json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        if math.isfinite(value):
            return value
        return None
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return str(value)
