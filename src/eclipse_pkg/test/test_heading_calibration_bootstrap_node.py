from eclipse_pkg.heading_calibration_bootstrap_node import (
    boot_delay_elapsed,
    joy_shows_operator_activity,
)


def test_joy_shows_operator_activity_ignores_idle_input():
    assert joy_shows_operator_activity(
        axes=[0.0, 0.02, -0.03], buttons=[0, 0, 0], axis_deadband=0.15
    ) is False


def test_joy_shows_operator_activity_detects_button_press():
    assert joy_shows_operator_activity(
        axes=[0.0, 0.0], buttons=[0, 1], axis_deadband=0.15
    ) is True


def test_joy_shows_operator_activity_detects_axis_beyond_deadband():
    assert joy_shows_operator_activity(
        axes=[0.0, 0.4], buttons=[0, 0], axis_deadband=0.15
    ) is True


def test_boot_delay_elapsed_false_before_delay():
    assert boot_delay_elapsed(
        now_sec=10.0, started_at_sec=0.0, boot_delay_sec=30.0
    ) is False


def test_boot_delay_elapsed_true_after_delay():
    assert boot_delay_elapsed(
        now_sec=31.0, started_at_sec=0.0, boot_delay_sec=30.0
    ) is True


# --- creep 재시도 (2026-08-11) -------------------------------------------
#
# 재시도가 없던 시절에는 첫 creep 실패가 곧 영구 실패였다: 부트스트랩이 종료하면
# gps_fix_gate_node 가 /heading_calibration/done 을 영영 못 받아 /gps/fix 를 계속
# 차단했고, map TF 가 안 생겨 자율주행이 불가능해졌다(2026-08-11 docker_4 라이브
# 관측). 아래 테스트는 "재시도는 하되 사람의 개입은 절대 되돌리지 않는다"는
# 두 성질을 고정한다.

from eclipse_pkg.heading_calibration_bootstrap_node import (  # noqa: E402
    CEDE_AUTONOMY_ACTIVE,
    CEDE_OPERATOR,
    END_CALIBRATED,
    RETRYABLE_DISTANCE,
    RETRYABLE_DURATION,
    RETRYABLE_NAVIGATION_STOP,
    is_permanent_cede,
    should_retry,
)


def _retry(reason, attempts_used=0, max_attempts=3,
           total=0.0, max_total=2.0):
    return should_retry(reason, attempts_used, max_attempts, total, max_total)


def test_time_and_distance_failures_are_retryable():
    assert _retry(RETRYABLE_DURATION) is True
    assert _retry(RETRYABLE_DISTANCE) is True


def test_success_never_retries():
    assert _retry(END_CALIBRATED) is False


def test_human_or_autonomy_takeover_is_never_retried():
    """안전 성질: 사람이 뺏은 제어를 기계가 되찾지 않는다."""
    for reason in (CEDE_OPERATOR, CEDE_AUTONOMY_ACTIVE):
        assert is_permanent_cede(reason) is True
        # 예산이 아무리 남아 있어도 재시도하지 않는다.
        assert _retry(reason, attempts_used=0, total=0.0) is False


def test_navigation_stop_is_a_pause_not_a_permanent_cede():
    """navigation_stop 은 사람 전용 신호가 아니므로 영구 양보가 아니다.

    2026-08-12 라이브: gps_health_supervisor 가 기동 시 첫 fix 지연을 GPS 상실로
    오판해 /drive/navigation_stop 을 걸었고, 부트스트랩이 그걸 '사람이 제어를
    가져갔다'로 읽어 창정렬을 영구 포기했다. 정지가 걸린 동안 실제로 움직이지
    않는 것은 _ready_to_creep() 게이트가 따로 보장한다.
    """
    assert is_permanent_cede(RETRYABLE_NAVIGATION_STOP) is False
    assert _retry(RETRYABLE_NAVIGATION_STOP) is True
    # 다만 재시도 예산은 다른 실패와 똑같이 적용된다 — 무한 재시도가 아니다.
    assert _retry(RETRYABLE_NAVIGATION_STOP,
                  attempts_used=3, max_attempts=3) is False
    assert _retry(RETRYABLE_NAVIGATION_STOP,
                  total=2.0, max_total=2.0) is False


def test_retryable_reasons_are_not_classified_as_cede():
    assert is_permanent_cede(RETRYABLE_DURATION) is False
    assert is_permanent_cede(RETRYABLE_DISTANCE) is False
    assert is_permanent_cede(END_CALIBRATED) is False


def test_attempt_budget_is_exhausted_at_the_limit():
    assert _retry(RETRYABLE_DURATION, attempts_used=2, max_attempts=3) is True
    assert _retry(RETRYABLE_DURATION, attempts_used=3, max_attempts=3) is False
    assert _retry(RETRYABLE_DURATION, attempts_used=4, max_attempts=3) is False


def test_total_distance_cap_blocks_retry_even_with_attempts_left():
    """장애물 회피가 없는 creep 이라 누적 이동량이 별도 상한이어야 한다."""
    assert _retry(RETRYABLE_DISTANCE, attempts_used=1,
                  total=1.9, max_total=2.0) is True
    assert _retry(RETRYABLE_DISTANCE, attempts_used=1,
                  total=2.0, max_total=2.0) is False
    assert _retry(RETRYABLE_DISTANCE, attempts_used=1,
                  total=2.5, max_total=2.0) is False


# --- FSM 전이 (duck-typed fake, rclpy 불필요) ----------------------------
# test_heading_calibration_node.py 의 fake-self + unbound 메서드 호출 패턴을
# 그대로 쓴다. 실제 노드는 __init__ 에서 시리얼/토픽을 잡으므로 생성 불가.

from eclipse_pkg.heading_calibration_bootstrap_node import (  # noqa: E402
    PHASE_CREEPING,
    PHASE_DONE,
    PHASE_PAUSED,
    HeadingCalibrationBootstrapNode,
)


class _FakeLogger:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass
    def error(self, *a, **k): pass


class _FakePub:
    def __init__(self): self.published = []
    def publish(self, msg): self.published.append(msg)


class _FakeBootstrap:
    """creep 중이던 노드 상태를 흉내낸다."""

    def __init__(self, attempts_used=1, total=0.0, distance_this_attempt=0.5):
        self._phase = PHASE_CREEPING
        self._attempts_used = attempts_used
        self._total_distance = total
        self._max_attempts = 3
        self._max_total_distance = 2.0
        self._retry_pause = 3.0
        self._exit_at = None
        self._resume_at = None
        self.should_exit = False
        self.cmd_vel_pub = _FakePub()
        self._distance = distance_this_attempt

    def get_logger(self): return _FakeLogger()
    def _now_sec(self): return 100.0
    def _distance_traveled(self): return self._distance


def _finish(fake, reason, error=False):
    HeadingCalibrationBootstrapNode._finish(
        fake, 'test', error=error, reason=reason
    )


def test_retryable_failure_enters_paused_and_schedules_resume():
    fake = _FakeBootstrap(attempts_used=1, total=0.0)
    _finish(fake, RETRYABLE_DURATION)
    assert fake._phase == PHASE_PAUSED
    assert fake._resume_at == 100.0 + 3.0
    assert fake._exit_at is None          # 종료 예약 없음 — 아직 안 끝났다
    assert len(fake.cmd_vel_pub.published) == 1   # 바퀴는 즉시 정지


def test_failed_attempt_accumulates_distance():
    fake = _FakeBootstrap(attempts_used=1, total=0.4, distance_this_attempt=0.6)
    _finish(fake, RETRYABLE_DISTANCE)
    assert fake._total_distance == 1.0


def test_budget_exhausted_goes_done_and_schedules_exit():
    fake = _FakeBootstrap(attempts_used=3, total=1.8)
    _finish(fake, RETRYABLE_DURATION, error=True)
    assert fake._phase == PHASE_DONE
    assert fake._exit_at is not None
    assert fake._resume_at is None


def test_operator_cede_stops_immediately_despite_remaining_budget():
    """예산이 남아도 사람이 개입하면 그 자리에서 끝난다."""
    fake = _FakeBootstrap(attempts_used=1, total=0.1)
    _finish(fake, CEDE_OPERATOR)
    assert fake._phase == PHASE_DONE
    assert fake._exit_at is not None


def test_calibrated_stops_without_retry():
    fake = _FakeBootstrap(attempts_used=1, total=0.1)
    _finish(fake, END_CALIBRATED)
    assert fake._phase == PHASE_DONE
    assert fake._exit_at is not None
