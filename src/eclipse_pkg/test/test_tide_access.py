"""조수선 성장 접근 범위·철수 시각 L1. 합성 시계열만."""

from datetime import datetime, timedelta

import pytest

from eclipse_pkg.tide_plan import (
    accessible_from_coast_m,
    alpha_at_accessible,
    apply_tide_clock_offset,
    clamp_retreat_speed_mps,
    crossing_time,
    dry_width_m,
    earlier_retreat_time,
    plan_tide_access,
    tide_level_from_alpha,
    water_inland_speed_mps,
    wet_progress,
)

BASE = datetime(2026, 8, 18, 0, 0)


def linear_points(start=BASE, count=5, step_minutes=60, rate_m_per_hour=1.0,
                  origin_m=1.0):
    return [
        (start + timedelta(minutes=step_minutes * i),
         origin_m + rate_m_per_hour * (step_minutes * i) / 60.0)
        for i in range(count)
    ]


def test_wet_progress_keepout_is_zero_coast_is_one():
    assert wet_progress(0.0, 400.0) == pytest.approx(0.0)
    assert wet_progress(400.0, 0.0) == pytest.approx(1.0)
    assert wet_progress(300.0, 100.0) == pytest.approx(0.75)


def test_reference_dry_water_and_xmax():
    span = 400.0
    alpha = 0.25
    rate = 1.0
    t_low, t_high = 1.0, 5.0
    speed = 0.15
    buffer_min = 10.0
    margin = 20.0

    dry = dry_width_m(span, alpha, margin)
    water = water_inland_speed_mps(span, rate, t_low, t_high)
    xmax = accessible_from_coast_m(
        span, alpha, speed, water, buffer_min, margin)

    assert dry == pytest.approx(280.0)
    assert water == pytest.approx(400.0 / 14400.0)
    assert xmax == pytest.approx(222.1875, abs=1e-4)


def test_falling_or_flat_water_speed_is_zero():
    assert water_inland_speed_mps(400.0, -0.5, 1.0, 5.0) == 0.0
    assert water_inland_speed_mps(400.0, 1.0, 2.0, 2.0) == 0.0
    xmax = accessible_from_coast_m(400.0, 0.25, 0.15, 0.0, 10.0, 20.0)
    assert xmax == pytest.approx(dry_width_m(400.0, 0.25, 20.0))


def test_inside_xmax_is_accessible():
    points = linear_points(origin_m=1.0, rate_m_per_hour=1.0)
    when = BASE + timedelta(hours=1)  # 2.0 m, t_low=1 t_high=5, alpha=0.25
    info = plan_tide_access(
        points, when,
        span_m=400.0,
        dist_to_exit_m=100.0,
        on_mud=True,
        robot_speed_mps=0.15,
        dist_to_keepout_m=300.0,
        dist_to_coast_m=100.0,
        has_fix=True,
    )
    assert info['phase'] == 'accessible'
    assert info['should_leave'] is False
    assert info['accessible_from_coast_m'] == pytest.approx(222.1875, abs=1.0)


def test_past_xmax_on_mud_is_leave_now():
    points = linear_points(origin_m=1.0, rate_m_per_hour=1.0)
    when = BASE + timedelta(hours=1)
    info = plan_tide_access(
        points, when,
        span_m=400.0,
        dist_to_exit_m=350.0,
        on_mud=True,
        robot_speed_mps=0.15,
        dist_to_keepout_m=50.0,
        dist_to_coast_m=350.0,
        has_fix=True,
    )
    assert info['should_leave'] is True
    assert info['phase'] == 'leave_now'
    assert info['reason'] in ('past_xmax', 'wet', 'retreat_time')


def test_alpha_one_is_flooded():
    points = [
        (BASE, 1.0),
        (BASE + timedelta(hours=1), 5.0),
        (BASE + timedelta(hours=2), 5.0),
    ]
    info = plan_tide_access(
        points, BASE + timedelta(hours=1),
        span_m=400.0,
        dist_to_exit_m=80.0,
        on_mud=True,
        robot_speed_mps=0.15,
        has_fix=True,
    )
    assert info['alpha'] == pytest.approx(1.0)
    assert info['accessible_from_coast_m'] == pytest.approx(0.0)
    assert info['phase'] == 'flooded'
    assert info['should_leave'] is True


def test_retreat_time_matches_crossing_of_retreat_level():
    points = linear_points(origin_m=1.0, rate_m_per_hour=1.0, count=6)
    when = BASE + timedelta(hours=1)
    info = plan_tide_access(
        points, when,
        span_m=400.0,
        dist_to_exit_m=100.0,
        on_mud=True,
        robot_speed_mps=0.15,
        dist_to_keepout_m=300.0,
        dist_to_coast_m=100.0,
        has_fix=True,
    )
    assert info['retreat_level_m'] is not None
    expected = crossing_time(
        points, info['retreat_level_m'], direction='rising', after_dt=when)
    if expected is None:
        assert info['retreat_decision_time'] == when
    else:
        assert info['retreat_decision_time'] == expected


def test_start_above_old_zero_threshold_does_not_force_leave_on_land():
    points = linear_points(origin_m=0.7, rate_m_per_hour=0.4)
    info = plan_tide_access(
        points, BASE,
        span_m=400.0,
        dist_to_exit_m=0.0,
        on_mud=False,
        robot_speed_mps=0.15,
        has_fix=True,
    )
    assert info['should_leave'] is False
    assert info['phase'] in ('accessible', 'wait_ebb')


def test_speed_above_platform_is_clamped():
    assert clamp_retreat_speed_mps(0.6) == pytest.approx(0.2245)
    assert clamp_retreat_speed_mps(0.15) == pytest.approx(0.15)


def test_no_gps_does_not_leave():
    points = linear_points(origin_m=1.0)
    info = plan_tide_access(
        points, BASE + timedelta(hours=2),
        span_m=400.0,
        dist_to_exit_m=200.0,
        on_mud=True,
        robot_speed_mps=0.15,
        has_fix=False,
    )
    assert info['phase'] == 'unknown'
    assert info['reason'] == 'no_gps'
    assert info['should_leave'] is False


def test_earlier_of_access_and_ground():
    early = BASE + timedelta(hours=1)
    late = BASE + timedelta(hours=3)
    assert earlier_retreat_time(late, early) == early
    assert earlier_retreat_time(None, late) == late
    assert earlier_retreat_time(None, None) is None


def test_clock_offset_changes_access_alpha():
    """시각 오프셋이 수위선 alpha 를 바꿔야 한다."""
    points = linear_points(origin_m=1.0, rate_m_per_hour=1.0, count=5)
    when = BASE + timedelta(hours=4)
    kwargs = dict(
        span_m=400.0,
        dist_to_exit_m=0.0,
        on_mud=False,
        robot_speed_mps=0.15,
        has_fix=True,
    )
    now_info = plan_tide_access(points, when, **kwargs)
    offset_info = plan_tide_access(
        points, apply_tide_clock_offset(when, -4.0), **kwargs)
    assert now_info['alpha'] == pytest.approx(1.0)
    assert offset_info['alpha'] == pytest.approx(0.0, abs=0.02)
    assert offset_info['accessible_from_coast_m'] > now_info['accessible_from_coast_m']


def test_alpha_at_accessible_inverts_xmax():
    span = 400.0
    speed = 0.15
    water = 400.0 / 14400.0
    alpha = 0.25
    xmax = accessible_from_coast_m(span, alpha, speed, water, 10.0, 20.0)
    recovered = alpha_at_accessible(span, xmax, speed, water, 10.0, 20.0)
    assert recovered == pytest.approx(alpha, abs=1e-6)
    assert tide_level_from_alpha(0.25, 1.0, 5.0) == pytest.approx(2.0)
