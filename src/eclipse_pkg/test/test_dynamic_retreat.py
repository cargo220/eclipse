"""동적 철수(dynamic retreat) 계산 오프라인 테스트 — 합성 데이터만 사용."""

from datetime import datetime, timedelta

import pytest

from eclipse_pkg.tide_plan import (
    crossing_time,
    dynamic_retreat_level,
    ops_config_with_defaults,
    plan_dynamic_retreat,
    rise_rate_m_per_hour,
)

BASE = datetime(2026, 8, 7, 0, 0)


def linear_points(start=BASE, count=5, step_minutes=60, rate_m_per_hour=1.0):
    """시간당 rate_m_per_hour로 선형 상승하는 (datetime, level) 시계열."""
    return [
        (start + timedelta(minutes=step_minutes * i),
         rate_m_per_hour * (step_minutes * i) / 60.0)
        for i in range(count)
    ]


def test_rise_rate_linear_series_exact():
    samples = linear_points(rate_m_per_hour=1.0)

    # 격자 위(at_dt가 샘플 시각과 일치)와 격자 사이 모두 중앙차분 추정이 정확해야 한다.
    assert rise_rate_m_per_hour(samples, BASE + timedelta(hours=2)) == pytest.approx(1.0, abs=1e-9)
    assert rise_rate_m_per_hour(samples, BASE + timedelta(hours=2, minutes=30)) == pytest.approx(1.0, abs=1e-9)


def test_rise_rate_handles_unsorted_input_and_slope_sign():
    samples = linear_points(rate_m_per_hour=2.5)
    shuffled = list(reversed(samples))

    assert rise_rate_m_per_hour(shuffled, BASE + timedelta(hours=2)) == pytest.approx(2.5, abs=1e-9)

    falling = [(t, -lvl) for t, lvl in samples]
    assert rise_rate_m_per_hour(falling, BASE + timedelta(hours=2)) == pytest.approx(-2.5, abs=1e-9)


def test_rise_rate_returns_none_on_insufficient_data():
    assert rise_rate_m_per_hour([], BASE) is None
    assert rise_rate_m_per_hour([(BASE, 1.0)], BASE) is None
    # window_min=10이면 1시간 간격 샘플이 창 안에 2개 미만
    assert rise_rate_m_per_hour(linear_points(), BASE + timedelta(hours=2), window_min=10) is None


def test_dynamic_retreat_level_reference_numbers():
    # 명세 기준 수치: ground 3.0, margin 0.3, D 300, v 0.6, buffer 10분, r 1.0
    info = dynamic_retreat_level(3.0, 0.3, 300.0, 0.6, 10.0, rise_rate=1.0)

    assert info['danger_level_m'] == pytest.approx(2.7, abs=1e-12)
    assert info['t_return_s'] == pytest.approx(500.0, abs=1e-12)
    # lead = 1.0 × (500초 + 600초) = 0.3056 m (반올림 허용 오차 1e-3)
    assert info['lead_m'] == pytest.approx(0.3056, abs=1e-3)
    # H_retreat = 2.7 - 0.3056 ≈ 2.394 (반올림 허용 오차 1e-3)
    assert info['retreat_level_m'] == pytest.approx(2.394, abs=1e-3)


def test_dynamic_retreat_level_clamps_negative_rise():
    info = dynamic_retreat_level(3.0, 0.3, 300.0, 0.6, 10.0, rise_rate=-0.5)

    assert info['lead_m'] == 0.0
    assert info['retreat_level_m'] == info['danger_level_m']


def test_dynamic_retreat_level_rejects_zero_speed():
    with pytest.raises(ValueError):
        dynamic_retreat_level(3.0, 0.3, 300.0, 0.0, 10.0, rise_rate=1.0)


def test_crossing_time_detects_rising_passage_with_interpolation():
    samples = linear_points(rate_m_per_hour=1.0)  # 시간당 +1.0 m

    assert crossing_time(samples, 1.5, direction='rising') == BASE + timedelta(hours=1, minutes=30)
    # 샘플에 정확히 걸리는 값: 직전 샘플(1.0 @ 01:00)보다 처음 높아지는 02:00
    assert crossing_time(samples, 1.0, direction='rising') == BASE + timedelta(hours=1)
    assert crossing_time(samples, 3.9, direction='falling') is None


def test_crossing_time_none_cases():
    samples = linear_points(rate_m_per_hour=1.0)

    assert crossing_time(samples, 99.0, direction='rising') is None  # 도달 없음
    # 시작부터 이미 초과 → 상승 통과 없음(교차는 시리즈 이전)
    assert crossing_time(samples, -1.0, direction='rising') is None
    with pytest.raises(ValueError):
        crossing_time(samples, 1.0, direction='sideways')


def test_crossing_time_after_dt_skips_earlier_passage():
    # 상승 0→2, 하강 2→1, 상승 1→3: 1.5 m 상승 통과가 0.75 h와 2.25 h 두 번
    samples = [
        (BASE, 0.0),
        (BASE + timedelta(hours=1), 2.0),
        (BASE + timedelta(hours=2), 1.0),
        (BASE + timedelta(hours=3), 3.0),
    ]

    assert crossing_time(samples, 1.5, direction='rising') == BASE + timedelta(hours=0, minutes=45)
    assert crossing_time(samples, 1.5, direction='rising',
                         after_dt=BASE + timedelta(hours=1)) == BASE + timedelta(hours=2, minutes=15)


def test_plan_dynamic_retreat_falls_back_when_ground_null():
    config = ops_config_with_defaults({'retreat': {'mode': 'dynamic', 'ground_elevation_m': None}})
    points = linear_points()

    info = plan_dynamic_retreat(config, points, BASE + timedelta(hours=2))

    assert info['enabled'] is False
    assert info['reason'] == '지상고 캘리브레이션 전'
    assert info['retreat'] is None
    assert info['retreat_crossing'] is None


def test_plan_dynamic_retreat_falls_back_when_mode_fixed():
    config = ops_config_with_defaults({'retreat': {'mode': 'fixed'}})
    points = linear_points()

    info = plan_dynamic_retreat(config, points, BASE + timedelta(hours=2))

    assert info['enabled'] is False
    assert info['reason'] == 'retreat.mode가 dynamic이 아님'


def test_plan_dynamic_retreat_enabled_with_override():
    config = ops_config_with_defaults({
        'retreat': {
            'mode': 'dynamic',
            'ground_elevation_m': None,
            'robot_avg_speed_mps': 0.6,
        }})
    points = linear_points(rate_m_per_hour=1.0)  # 00:00 0.0 m ~ 04:00 4.0 m

    info = plan_dynamic_retreat(
        config, points, BASE + timedelta(hours=2),
        ground_override=3.0, distance_override=300.0,
    )

    assert info['enabled'] is True
    assert info['retreat'] is not None
    assert info['retreat']['rise_rate_m_per_hour'] == pytest.approx(1.0, abs=1e-9)
    assert info['retreat']['retreat_level_m'] == pytest.approx(2.394, abs=1e-3)
    # 철수 조위 상승 통과: 02:00 + 0.3944...시간 ≈ 02:23:40
    offset_s = (info['retreat_crossing'] - (BASE + timedelta(hours=2, minutes=23, seconds=40))).total_seconds()
    assert offset_s == pytest.approx(0.0, abs=0.01)
    # 위험 조위(2.7 m) 도달: 02:42:00
    assert info['danger_crossing'] == BASE + timedelta(hours=2, minutes=42)
