import json
import math
import os
from datetime import datetime, timedelta

import pytest

from shapely.geometry import Point as ShapelyPoint
from shapely.geometry import Polygon as ShapelyPolygon

from eclipse_pkg.tide_plan import (
    apply_tide_clock_offset,
    bbox_of_lines,
    cache_covers_when,
    cache_filename,
    coast_hsl0_keepout,
    compute_window,
    ensure_operational_cache,
    find_nearest,
    first_hsl0_along_ray,
    last_boundary_along_ray,
    last_hsl0_along_ray,
    local_hsl0_hit,
    exterior_rings_from_geometry,
    seaward_boundary_lines,
    interpolate_tide,
    interpolate_waterline,
    keepout_alpha,
    intersect_bboxes,
    is_short_closed_ring,
    load_cache,
    lookup_tide,
    operational_cache_path,
    operational_date_window,
    ops_config_with_defaults,
    parse_tide_response,
    resolve_writable_cache_dir,
    sample_polylines_in_bbox,
    save_cache,
    select_shore_polyline,
    series_to_points,
    tide_alpha,
    tide_range_today,
    walk_one_polyline,
    water_keepout_polygon,
    waterline_keepout_from_coast,
    waterline_segments_along_coast,
    waterline_keepout_from_samples,
    waterline_ray_pairs,
    window_bbox,
)


def make_series(start, levels, step_minutes=10):
    series = []
    for index, level in enumerate(levels):
        when = start + timedelta(minutes=step_minutes * index)
        series.append({'time': when.strftime('%Y-%m-%d %H:%M'), 'tide_level_m': float(level)})
    return series


def absolute_config(threshold, margin_min=30):
    return ops_config_with_defaults({
        'threshold': {'mode': 'absolute', 'tide_level_m': threshold},
        'safety_margin_min': margin_min,
    })


def test_absolute_mode_crossing_and_retreat_margin():
    start = datetime(2026, 8, 6, 0, 0)
    series = make_series(start, [0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4])

    result = compute_window(series, absolute_config(1.0, margin_min=30), start)

    assert result['crossing_time'] == datetime(2026, 8, 6, 0, 50)
    assert result['retreat_decision_time'] == datetime(2026, 8, 6, 0, 20)
    assert result['window_end'] == result['retreat_decision_time']
    assert result['safe_all_day'] is False
    assert result['threshold_used'] == 1.0


def test_rise_mode_threshold_follows_session_start_level():
    start = datetime(2026, 8, 6, 0, 0)
    series = make_series(start, [0.5, 0.6, 0.7, 0.8, 0.9, 1.0])
    config = ops_config_with_defaults({
        'threshold': {'mode': 'rise_from_session_start', 'rise_m': 0.4},
        'safety_margin_min': 30,
    })

    result = compute_window(series, config, start)

    # 임계 = 시작 조위 0.5 + 상승량 0.4 = 0.9 → 최초 초과 00:40
    assert result['start_tide_level_m'] == 0.5
    assert result['threshold_used'] == 0.9
    assert result['crossing_time'] == datetime(2026, 8, 6, 0, 40)
    assert result['retreat_decision_time'] == datetime(2026, 8, 6, 0, 10)


def test_no_crossing_marks_safe_all_day():
    start = datetime(2026, 8, 6, 0, 0)
    series = make_series(start, [0.1, 0.2, 0.15])

    result = compute_window(series, absolute_config(1.0), start)

    assert result['crossing_time'] is None
    assert result['retreat_decision_time'] is None
    assert result['safe_all_day'] is True
    assert result['window_end'] == datetime(2026, 8, 6, 0, 20)  # 시리즈 마지막 시각


def test_session_start_mid_series_ignores_earlier_crossing():
    start = datetime(2026, 8, 6, 0, 0)
    # 01:00에 임계(1.0)를 넘겼다가 내려오고, 03:00에 다시 넘는다.
    levels = [0.2, 0.8, 1.2, 0.8, 0.6, 0.7, 1.1, 1.3]
    series = make_series(start, levels, step_minutes=30)

    result = compute_window(series, absolute_config(1.0), datetime(2026, 8, 6, 2, 10))

    # 시작 조위는 세션 시작(02:10)에 가장 가까운 02:00 샘플(보간 없음)
    assert result['start_tide_level_m'] == 0.6
    # 세션 이전(01:00) 초과는 무시하고 세션 이후 최초 초과인 03:00을 선택
    assert result['crossing_time'] == datetime(2026, 8, 6, 3, 0)


def test_session_start_already_above_threshold_crosses_immediately():
    start = datetime(2026, 8, 6, 0, 0)
    series = make_series(start, [0.5, 1.2, 1.3])

    result = compute_window(series, absolute_config(1.0, margin_min=15), datetime(2026, 8, 6, 0, 12))

    assert result['crossing_time'] == datetime(2026, 8, 6, 0, 12)
    assert result['retreat_decision_time'] == datetime(2026, 8, 6, 0, 12) - timedelta(minutes=15)
    assert result['safe_all_day'] is False


def test_local_extrema_detect_high_and_low_tides():
    start = datetime(2026, 8, 6, 0, 0)
    series = make_series(start, [0.5, 1.0, 1.5, 1.0, 0.5, 0.2, 0.5, 1.2], step_minutes=60)

    result = compute_window(series, absolute_config(5.0), start)

    # 마지막 샘플(1.2)은 내부 극값이 아니므로 만조는 02:00 하나
    assert result['high_tides'] == [{'time': datetime(2026, 8, 6, 2, 0), 'tide_level_m': 1.5}]
    assert result['low_tides'] == [{'time': datetime(2026, 8, 6, 5, 0), 'tide_level_m': 0.2}]


def make_raw_response(item, result_code='00', result_msg='NORMAL_SERVICE'):
    """활용가이드 확정 명세의 응답 구조(response.header/body.items.item)를 만든다."""
    return {
        'response': {
            'header': {'resultCode': result_code, 'resultMsg': result_msg},
            'body': {
                'items': {'item': item},
                'pageNo': 1,
                'numOfRows': 300,
                'totalCount': None,
                'type': 'json',
            },
        },
    }


def test_parse_tide_response_uses_confirmed_schema():
    # 활용가이드 확정 명세: items.item 리스트, predcDt("YYYY-MM-DD HH:MM"),
    # tdlvHgt는 cm 단위라 m로 변환해야 한다.
    raw = make_raw_response([
        {'obsvtrNm': '위도', 'lot': 126.29, 'lat': 35.62, 'predcDt': '2026-08-06 14:32', 'tdlvHgt': 205.01},
        {'obsvtrNm': '위도', 'lot': 126.29, 'lat': 35.62, 'predcDt': '2026-08-06 02:10', 'tdlvHgt': '42'},
    ])

    series = parse_tide_response(raw)

    assert len(series) == 2
    assert series[0] == {'time': '2026-08-06 02:10', 'tide_level_m': 0.42}
    assert series[1]['time'] == '2026-08-06 14:32'
    assert series[1]['tide_level_m'] == pytest.approx(2.0501)  # 205.01 cm → 2.0501 m


def test_parse_tide_response_accepts_unwrapped_json():
    # 실측: data.go.kr JSON 응답은 'response' 래퍼 없이 {'header', 'body'}로 온다.
    raw = make_raw_response([
        {'obsvtrNm': '위도', 'predcDt': '2026-08-06 03:00', 'tdlvHgt': 150.0},
    ])
    unwrapped = raw['response']

    series = parse_tide_response(unwrapped)

    assert series == [{'time': '2026-08-06 03:00', 'tide_level_m': 1.5}]


def test_parse_tide_response_single_item_dict():
    # data.go.kr은 item이 1개면 items.item을 리스트가 아닌 dict로 줄 수 있다.
    raw = make_raw_response({'obsvtrNm': '위도', 'predcDt': '2026-08-06 05:00', 'tdlvHgt': 100.0})

    series = parse_tide_response(raw)

    assert series == [{'time': '2026-08-06 05:00', 'tide_level_m': 1.0}]


def test_parse_tide_response_skips_invalid_items():
    raw = make_raw_response([
        {'obsvtrNm': '위도', 'predcDt': 'not-a-time', 'tdlvHgt': 100.0},  # 잘못된 시각 → 스킵
        {'obsvtrNm': '위도', 'predcDt': '2026-08-06 08:00'},  # 조위 누락 → 스킵
    ])

    assert parse_tide_response(raw) == []


def test_save_and_load_cache_round_trip(tmp_path):
    config = ops_config_with_defaults({'cache_dir': str(tmp_path)})
    series = make_series(datetime(2026, 8, 6, 0, 0), [0.1, 0.2])

    path = save_cache(series, config, 'GOMSO_TEST', '2026-08-06', '2026-08-07')

    assert os.path.basename(path) == 'tide_GOMSO_TEST_2026-08-06_2026-08-07.json'
    doc = load_cache(path)
    assert doc['station'] == 'GOMSO_TEST'
    assert doc['series'] == series


def test_load_cache_accepts_bare_series_list(tmp_path):
    series = make_series(datetime(2026, 8, 6, 0, 0), [0.3, 0.4])
    cache_path = tmp_path / 'bare_series.json'
    cache_path.write_text(json.dumps(series), encoding='utf-8')

    assert load_cache(str(cache_path))['series'] == series


def test_operational_date_window_is_today_and_tomorrow():
    date_from, date_to = operational_date_window(datetime(2026, 8, 17, 15, 30))
    assert date_from == '2026-08-17'
    assert date_to == '2026-08-18'


def test_lookup_tide_rejects_other_calendar_day():
    series = make_series(datetime(2026, 8, 6, 0, 0), [1.9, 2.4, 5.4], step_minutes=60)
    points = series_to_points(series)
    nearest = find_nearest(points, datetime(2026, 8, 17, 10, 0))
    assert nearest[0].date() == datetime(2026, 8, 6).date()
    when, level = lookup_tide(points, datetime(2026, 8, 17, 10, 0))
    assert when is None
    assert level is None
    assert cache_covers_when(points, datetime(2026, 8, 6, 12, 0)) is True
    assert cache_covers_when(points, datetime(2026, 8, 17, 12, 0)) is False


def test_lookup_tide_accepts_same_day_sample():
    series = make_series(datetime(2026, 8, 17, 0, 0), [1.5, 2.0, 2.5], step_minutes=60)
    points = series_to_points(series)
    when, level = lookup_tide(points, datetime(2026, 8, 17, 1, 10))
    assert when == datetime(2026, 8, 17, 1, 0)
    assert level == pytest.approx(2.0)


def test_resolve_writable_cache_dir_falls_back_when_tree_missing(tmp_path):
    missing = str(tmp_path / 'nope' / 'tide_cache')
    fallback = str(tmp_path / 'datasets' / 'tide_cache')
    assert resolve_writable_cache_dir(missing, fallback) == fallback
    existing = tmp_path / 'workspaces' / 'eclipse-test-2' / 'datasets' / 'tide_cache'
    existing.mkdir(parents=True)
    assert resolve_writable_cache_dir(str(existing), fallback) == str(existing)


def test_ensure_operational_cache_reuses_file_that_covers_today(tmp_path):
    now = datetime(2026, 8, 17, 9, 0)
    config = ops_config_with_defaults({
        'cache_dir': str(tmp_path),
        'station_code': 'DT_0068',
    })
    date_from, date_to = operational_date_window(now)
    series = make_series(datetime(2026, 8, 17, 0, 0), [1.2, 1.3], step_minutes=60)
    save_cache(series, config, 'DT_0068', date_from, date_to)
    calls = []

    def fetch_fn(_config, _from, _to):
        calls.append((_from, _to))
        raise AssertionError('오늘을 커버하는 파일이 있으면 fetch 하면 안 된다')

    result = ensure_operational_cache(config, now, fetch_fn=fetch_fn)
    assert result['ok'] is True
    assert result['fetched'] is False
    assert result['reason'] == 'existing_covers_today'
    assert calls == []
    assert os.path.basename(result['path']) == cache_filename(
        'DT_0068', date_from, date_to)


def test_ensure_operational_cache_ignores_stale_other_day_file(tmp_path):
    now = datetime(2026, 8, 17, 9, 0)
    config = ops_config_with_defaults({
        'cache_dir': str(tmp_path),
        'station_code': 'DT_0068',
    })
    stale = make_series(datetime(2026, 8, 6, 0, 0), [1.9, 5.4], step_minutes=60)
    save_cache(stale, config, 'DT_0068', '2026-08-06', '2026-08-07')
    fresh = make_series(datetime(2026, 8, 17, 0, 0), [2.1, 2.2], step_minutes=60)

    def fetch_fn(_config, date_from, date_to):
        assert date_from == '2026-08-17'
        assert date_to == '2026-08-18'
        return fresh

    result = ensure_operational_cache(config, now, fetch_fn=fetch_fn)
    assert result['ok'] is True
    assert result['fetched'] is True
    assert result['reason'] == 'fetched'
    path, _from, _to, _station = operational_cache_path(config, now)
    assert result['path'] == path
    assert load_cache(path)['series'] == fresh
    assert os.path.isfile(
        os.path.join(str(tmp_path), 'tide_DT_0068_2026-08-06_2026-08-07.json')
    )


def test_apply_tide_clock_offset_moves_lookup_only():
    when = datetime(2026, 8, 17, 6, 30)
    assert apply_tide_clock_offset(when, 0.0) == when
    assert apply_tide_clock_offset(when, None) == when
    assert apply_tide_clock_offset(when, -6.0) == datetime(2026, 8, 17, 0, 30)
    assert apply_tide_clock_offset(None, -3.0) is None


def test_interpolate_tide_linear_between_hourly_samples():
    points = series_to_points(make_series(
        datetime(2026, 8, 17, 0, 0), [1.0, 2.0, 3.0], step_minutes=60))
    mid = interpolate_tide(points, datetime(2026, 8, 17, 0, 30))
    assert mid == pytest.approx(1.5)
    assert interpolate_tide(points, datetime(2026, 8, 17, 0, 0)) == pytest.approx(1.0)
    assert interpolate_tide(points, datetime(2026, 8, 16, 23, 0)) is None
    assert interpolate_tide(points, datetime(2026, 8, 17, 3, 0)) == pytest.approx(3.0)


def test_tide_alpha_clamps_and_flat_range():
    assert tide_alpha(1.0, 1.0, 3.0) == 0.0
    assert tide_alpha(3.0, 1.0, 3.0) == 1.0
    assert tide_alpha(2.0, 1.0, 3.0) == pytest.approx(0.5)
    assert tide_alpha(0.0, 1.0, 3.0) == 0.0
    assert tide_alpha(9.0, 1.0, 3.0) == 1.0
    assert tide_alpha(2.0, 2.0, 2.0) == 0.0
    low, high = tide_range_today(
        series_to_points(make_series(datetime(2026, 8, 17, 0, 0), [0.7, 2.1, 6.2], step_minutes=60)),
        datetime(2026, 8, 17, 12, 0),
    )
    assert low == pytest.approx(0.7)
    assert high == pytest.approx(6.2)


def test_keepout_alpha_leaves_low_tide_sliver():
    assert keepout_alpha(0.0) == pytest.approx(0.08)
    assert keepout_alpha(1.0) == pytest.approx(1.0)
    assert keepout_alpha(0.5) == pytest.approx(0.54)
    assert keepout_alpha(0.0, alpha_min=0.0) == pytest.approx(0.0)


def test_keepout_from_coast_survives_alpha_zero():
    main = [(-250.0, 0.0), (0.0, 0.0), (250.0, 0.0)]
    hsl0 = [[(-250.0, -20.98), (250.0, -20.98)]]
    strip = waterline_keepout_from_coast(
        [main], (0.0, -15.0), hsl0, 0.0,
        half_length_m=80.0, interval_m=10.0, max_dist_m=80.0)
    assert strip is not None
    polygon = ShapelyPolygon(strip)
    assert polygon.is_valid
    assert polygon.area > 0.0
    # 간조 잔여: L 바로 안쪽만. 조간대 중간·육지·L 너머는 밖.
    assert polygon.contains(ShapelyPoint(0.0, -20.1))
    assert not polygon.contains(ShapelyPoint(0.0, -15.0))
    assert not polygon.contains(ShapelyPoint(0.0, 5.0))
    assert not polygon.contains(ShapelyPoint(0.0, -25.0))
    high = waterline_keepout_from_coast(
        [main], (0.0, -15.0), hsl0, 1.0,
        half_length_m=80.0, interval_m=10.0, max_dist_m=80.0)
    assert high is not None
    high_poly = ShapelyPolygon(high)
    assert high_poly.contains(ShapelyPoint(0.0, -15.0))
    assert high_poly.area > polygon.area


def test_waterline_alpha_0_is_hsl0_alpha_1_is_coast():
    low = (0.0, 0.0)
    coast = (0.0, 20.0)
    assert interpolate_waterline(low, coast, 0.0) == pytest.approx((0.0, 0.0))
    assert interpolate_waterline(low, coast, 1.0) == pytest.approx((0.0, 20.0))
    assert interpolate_waterline(low, coast, 0.5) == pytest.approx((0.0, 10.0))


def test_first_hsl0_along_ray_hits_first_crossing():
    # 해안선 (0,20), 바다 +y. HSL=0 은 y=0 수평선.
    lines = [[(-10.0, 0.0), (10.0, 0.0)]]
    hit = first_hsl0_along_ray((0.0, 20.0), (0.0, -20.0), lines, max_dist_m=200.0)
    assert hit == pytest.approx((0.0, 0.0))
    assert first_hsl0_along_ray((0.0, 20.0), (0.0, 1.0), lines, max_dist_m=200.0) is None
    far = [[(-10.0, -250.0), (10.0, -250.0)]]
    assert first_hsl0_along_ray((0.0, 20.0), (0.0, -1.0), far, max_dist_m=200.0) is None


def test_hsl0_ray_cap_80_misses_4km_5000_hits():
    # 본갯벌 단면: C→L ≈ 4029 m. 80 m 상한은 못 보고 5000 m는 본다.
    lines = [[(-10.0, -4029.0), (10.0, -4029.0)]]
    origin = (0.0, 0.0)
    seaward = (0.0, -1.0)
    assert first_hsl0_along_ray(
        origin, seaward, lines, max_dist_m=80.0) is None
    hit = first_hsl0_along_ray(
        origin, seaward, lines, max_dist_m=5000.0)
    assert hit is not None
    assert hit[1] == pytest.approx(-4029.0)
    near, _dir = local_hsl0_hit(origin, (1.0, 0.0), lines, max_dist_m=80.0)
    assert near is None
    far, used = local_hsl0_hit(origin, (1.0, 0.0), lines, max_dist_m=5000.0)
    assert far is not None
    assert far[1] == pytest.approx(-4029.0)
    assert used is not None


def test_last_hsl0_skips_creek_keeps_outer():
    # 같은 광선에 갯골 50 m 와 바깥 4029 m. L 은 바깥.
    creek = [[(-10.0, -50.0), (10.0, -50.0)]]
    outer = [[(-10.0, -4029.0), (10.0, -4029.0)]]
    lines = creek + outer
    origin = (0.0, 0.0)
    seaward = (0.0, -1.0)
    first = first_hsl0_along_ray(origin, seaward, lines, max_dist_m=5000.0)
    last = last_hsl0_along_ray(origin, seaward, lines, max_dist_m=5000.0)
    assert first[1] == pytest.approx(-50.0)
    assert last[1] == pytest.approx(-4029.0)
    hit, used = local_hsl0_hit(origin, (1.0, 0.0), lines, max_dist_m=5000.0)
    assert hit[1] == pytest.approx(-4029.0)
    assert used is not None
    # 짧은 쪽 20 m vs 긴 쪽 4029 m → 긴 쪽.
    both = [
        [(-10.0, 20.0), (10.0, 20.0)],
        [(-10.0, -4029.0), (10.0, -4029.0)],
    ]
    hit2, _dir = local_hsl0_hit(origin, (1.0, 0.0), both, max_dist_m=5000.0)
    assert hit2[1] == pytest.approx(-4029.0)


def test_hsl0_ray_cap_5000_misses_14km_20000_hits():
    lines = [[(-10.0, -14576.0), (10.0, -14576.0)]]
    origin = (0.0, 0.0)
    seaward = (0.0, -1.0)
    assert last_hsl0_along_ray(
        origin, seaward, lines, max_dist_m=5000.0) is None
    hit = last_hsl0_along_ray(
        origin, seaward, lines, max_dist_m=20000.0)
    assert hit is not None
    assert hit[1] == pytest.approx(-14576.0)


def test_fixed_seaward_does_not_fan_on_corner():
    # 모서리 해안. L 은 넘긴 바깥 변 최근접. 옆 4 km 선은 넣지 않는다.
    corner = [(0.0, 0.0), (80.0, 0.0), (80.0, 80.0)]
    hsl0 = [[(-20.0, -400.0), (200.0, -400.0)]]
    seaward = (0.0, -15.0)
    segs = waterline_segments_along_coast(
        corner, hsl0, 0.5, max_dist_m=800.0, seaward_xy=seaward)
    assert segs
    lows = [item['l'][1] for seg in segs for item in seg]
    assert lows
    assert max(lows) == pytest.approx(-400.0)
    assert min(lows) == pytest.approx(-400.0)


def test_keepout_box_anchors_at_waterline_not_robot():
    corners = water_keepout_polygon(
        (5.0, 5.0), (1.0, 0.0), length_m=30.0, half_width_m=15.0)
    xs = [pt[0] for pt in corners]
    ys = [pt[1] for pt in corners]
    assert min(xs) == pytest.approx(5.0)
    assert max(xs) == pytest.approx(35.0)
    assert min(ys) == pytest.approx(-10.0)
    assert max(ys) == pytest.approx(20.0)
    # 로봇 (0,0)은 꼭짓점이 아니다.
    assert (0.0, 0.0) not in [(round(pt[0], 6), round(pt[1], 6)) for pt in corners]


def test_coast_hsl0_keepout_moves_from_low_to_coast():
    lines = [[(-20.0, 0.0), (20.0, 0.0)]]
    coast = (0.0, 20.0)
    seaward = (0.0, -1.0)
    low_box = coast_hsl0_keepout(
        coast, seaward, lines, 0.0, 30.0, 15.0)
    high_box = coast_hsl0_keepout(
        coast, seaward, lines, 1.0, 30.0, 15.0)
    # α=0 근변은 HSL=0(y=0), α=1 근변은 해안선(y=20). 바다는 -y.
    assert min(pt[1] for pt in low_box) == pytest.approx(-30.0)
    assert max(pt[1] for pt in low_box) == pytest.approx(0.0)
    assert min(pt[1] for pt in high_box) == pytest.approx(-10.0)
    assert max(pt[1] for pt in high_box) == pytest.approx(20.0)
    assert coast_hsl0_keepout(coast, seaward, [], 0.5, 30.0, 15.0) is None


def _point_in_ring(px, py, ring):
    """TideLayer와 같은 ray-casting. 테스트 전용."""
    inside = False
    count = len(ring)
    j = count - 1
    for i in range(count):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if ((yi > py) != (yj > py)) and (
                px < (xj - xi) * (py - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def test_window_and_hsl0_bbox_reject_far_points():
    hsl0 = [[(-10.0, -20.98), (10.0, -20.98)]]
    bbox = bbox_of_lines(hsl0)
    assert bbox[1] == pytest.approx(-20.98)
    assert intersect_bboxes(window_bbox((0.0, 10000.0), 300.0), bbox) is None
    near = intersect_bboxes(window_bbox((0.0, -10.0), 300.0), bbox)
    assert near is not None


def test_sample_polylines_stays_inside_bbox():
    lines = [[(0.0, 0.0), (100.0, 0.0)], [(0.0, 500.0), (10.0, 500.0)]]
    points = sample_polylines_in_bbox(lines, (0.0, -1.0, 100.0, 1.0), 25.0)
    xs = [pt[0] for pt in points]
    assert min(xs) == pytest.approx(0.0)
    assert max(xs) == pytest.approx(100.0)
    assert all(abs(pt[1]) <= 1.0 for pt in points)
    assert not any(pt[1] == pytest.approx(500.0) for pt in points)


def test_waterline_strip_alpha_and_snap_section():
    # 스냅 단면: C→HSL=0 = 20.98 m, P는 해안에서 15.00 m.
    hsl0 = [[(-40.0, -20.98), (40.0, -20.98)]]
    coasts = [(-20.0, 0.0), (0.0, 0.0), (20.0, 0.0)]
    hint = (0.0, -1.0)
    hit = first_hsl0_along_ray((0.0, 0.0), hint, hsl0)
    assert math.hypot(hit[0], hit[1]) == pytest.approx(20.98)
    assert math.hypot(0.0, -15.0) == pytest.approx(15.00)

    low_pairs = waterline_ray_pairs(coasts, hint, hsl0, 0.0)
    assert low_pairs == []
    assert waterline_keepout_from_samples(coasts, hint, hsl0, 0.0) is None

    high_pairs = waterline_ray_pairs(coasts, hint, hsl0, 1.0)
    assert len(high_pairs) == 3
    for pair in high_pairs:
        assert pair['w'][1] == pytest.approx(0.0)
        assert pair['l'][1] == pytest.approx(-20.98)

    mid_pairs = waterline_ray_pairs(coasts, hint, hsl0, 0.673)
    water_y = (1.0 - 0.673) * (-20.98)
    for pair in mid_pairs:
        assert pair['w'][1] == pytest.approx(water_y, abs=0.02)
        assert pair['w'][1] == pytest.approx(-6.85, abs=0.02)

    strip = waterline_keepout_from_samples(coasts, hint, hsl0, 0.673)
    assert strip is not None
    assert len(strip) >= 4
    # 만조 근처: P는 W보다 바다쪽 → 띠 안. 육지쪽·HSL=0 너머는 밖.
    assert _point_in_ring(0.0, -15.0, strip)
    assert not _point_in_ring(0.0, -3.0, strip)
    assert not _point_in_ring(0.0, -25.0, strip)

    low_strip = waterline_keepout_from_samples(coasts, hint, hsl0, 0.05)
    if low_strip is not None:
        assert not _point_in_ring(0.0, -15.0, low_strip)


def test_waterline_strip_no_rectangle_fallback():
    hsl0 = [[(-10.0, -20.0), (10.0, -20.0)]]
    assert waterline_keepout_from_samples(
        [(0.0, 0.0)], (0.0, -1.0), hsl0, 0.5) is None
    assert waterline_keepout_from_samples([], (0.0, -1.0), hsl0, 0.5) is None
    assert waterline_keepout_from_samples(
        [(-5.0, 0.0), (5.0, 0.0)], (0.0, -1.0), [], 0.5) is None
    assert waterline_keepout_from_coast(
        [[(0.0, 0.0)]], (0.0, 0.0), hsl0, 0.5) is None


def test_select_shore_skips_short_closed_ring():
    ring = [(1.0, -12.0), (4.0, -12.0), (4.0, -15.0),
            (1.0, -15.0), (1.0, -12.0)]
    main = [(-250.0, 0.0), (0.0, 0.0), (250.0, 0.0)]
    assert is_short_closed_ring(ring, 100.0)
    shore = select_shore_polyline([ring, main], (0.0, -15.0), 100.0)
    assert shore is not None
    assert shore['c'][1] == pytest.approx(0.0)
    xs = [pt[0] for pt in shore['points']]
    assert min(xs) <= -250.0
    assert max(xs) >= 250.0


def test_walk_one_polyline_both_sides():
    main = [(-200.0, 0.0), (0.0, 0.0), (200.0, 0.0)]
    walked = walk_one_polyline(main, (0.0, 0.0), 80.0, 10.0)
    xs = [pt[0] for pt in walked]
    assert min(xs) == pytest.approx(-80.0, abs=0.2)
    assert max(xs) == pytest.approx(80.0, abs=0.2)


def test_keepout_uses_main_shore_not_nearby_ring():
    ring = [(1.0, -12.0), (4.0, -12.0), (4.0, -15.0),
            (1.0, -15.0), (1.0, -12.0)]
    main = [(-250.0, 0.0), (0.0, 0.0), (250.0, 0.0)]
    hsl0 = [[(-250.0, -20.98), (250.0, -20.98)]]
    strip = waterline_keepout_from_coast(
        [ring, main], (0.0, -15.0), hsl0, 0.673,
        half_length_m=80.0, interval_m=10.0, max_dist_m=80.0)
    assert strip is not None
    polygon = ShapelyPolygon(strip)
    assert polygon.is_valid
    assert polygon.is_simple
    xs = [pt[0] for pt in strip]
    assert max(xs) - min(xs) >= 140.0
    assert polygon.contains(ShapelyPoint(0.0, -15.0))
    assert polygon.contains(ShapelyPoint(-60.0, -15.0))
    assert not polygon.contains(ShapelyPoint(0.0, 5.0))
    assert not polygon.contains(ShapelyPoint(0.0, -25.0))


def _arc_polyline(center_x, center_y, radius, angle0, angle1, count=21):
    points = []
    for index in range(count):
        angle = angle0 + (angle1 - angle0) * index / (count - 1)
        points.append((
            center_x + radius * math.cos(angle),
            center_y + radius * math.sin(angle),
        ))
    return points


def test_offset_curved_coast_no_self_intersection():
    coast = _arc_polyline(
        0.0, 0.0, 80.0, math.radians(20.0), math.radians(160.0), 25)
    hsl0 = [_arc_polyline(
        0.0, 0.0, 60.0, math.radians(15.0), math.radians(165.0), 25)]
    strip = waterline_keepout_from_coast(
        [coast], (0.0, 80.0), hsl0, 0.5,
        half_length_m=80.0, interval_m=10.0, max_dist_m=80.0)
    assert strip is not None
    polygon = ShapelyPolygon(strip)
    assert polygon.is_valid
    assert polygon.is_simple
    left = (
        65.0 * math.cos(math.radians(50.0)),
        65.0 * math.sin(math.radians(50.0)),
    )
    right = (
        65.0 * math.cos(math.radians(130.0)),
        65.0 * math.sin(math.radians(130.0)),
    )
    assert polygon.contains(ShapelyPoint(*left))
    assert polygon.contains(ShapelyPoint(*right))
    assert not polygon.contains(ShapelyPoint(0.0, 85.0))
    assert not polygon.contains(ShapelyPoint(0.0, 50.0))


def _mudflat_rectangle():
    """해안 y=0, 육지 변 y=-2, 바깥 변 y=-500. 구멍은 y=-200 근처."""
    exterior = [
        (-300.0, -2.0), (300.0, -2.0), (300.0, -500.0),
        (-300.0, -500.0), (-300.0, -2.0),
    ]
    hole = [
        (-20.0, -180.0), (20.0, -180.0), (20.0, -220.0),
        (-20.0, -220.0), (-20.0, -180.0),
    ]
    return exterior, hole


def test_exterior_rings_drop_holes():
    exterior, hole = _mudflat_rectangle()
    geom = ShapelyPolygon(exterior, [hole])
    rings = exterior_rings_from_geometry(geom)
    assert len(rings) == 1
    ys = [pt[1] for pt in rings[0]]
    assert min(ys) == pytest.approx(-500.0)
    assert -200.0 not in ys
    from shapely.geometry import LineString as _LS
    line_rings = exterior_rings_from_geometry(_LS(exterior))
    assert len(line_rings) == 1
    assert line_rings[0][0][1] == pytest.approx(-2.0)


def test_last_boundary_is_outer_not_hole():
    exterior, hole = _mudflat_rectangle()
    # 구멍 링을 넣어도 last 는 바깥 변.
    hit = last_boundary_along_ray(
        (0.0, 0.0), (0.0, -1.0), [exterior, hole], max_dist_m=800.0)
    assert hit[1] == pytest.approx(-500.0)
    outer_only = last_boundary_along_ray(
        (0.0, 0.0), (0.0, -1.0), [exterior], max_dist_m=800.0)
    assert outer_only[1] == pytest.approx(-500.0)


def test_keepout_from_mudflat_edge_alpha():
    coast = [(-250.0, 0.0), (0.0, 0.0), (250.0, 0.0)]
    exterior, hole = _mudflat_rectangle()
    seaward = [[(-300.0, -500.0), (300.0, -500.0)]]
    low = waterline_keepout_from_coast(
        [coast], (0.0, -15.0), seaward, 0.0,
        half_length_m=80.0, interval_m=10.0, max_dist_m=800.0)
    assert low is not None
    low_poly = ShapelyPolygon(low)
    assert low_poly.contains(ShapelyPoint(0.0, -470.0))
    assert not low_poly.contains(ShapelyPoint(0.0, -15.0))
    high = waterline_keepout_from_coast(
        [coast], (0.0, -15.0), seaward, 1.0,
        half_length_m=80.0, interval_m=10.0, max_dist_m=800.0)
    assert high is not None
    high_poly = ShapelyPolygon(high)
    assert high_poly.contains(ShapelyPoint(0.0, -15.0))
    assert high_poly.area > low_poly.area
    # 구멍 링만 있으면 바깥 L 이 아니므로 이 단면의 last 가 짧다.
    hole_only = last_boundary_along_ray(
        (0.0, 0.0), (0.0, -1.0), [hole], max_dist_m=800.0)
    assert hole_only[1] == pytest.approx(-220.0)


def test_seaward_boundary_drops_coast_glued_edge():
    from shapely.geometry import LineString as _LS
    exterior, _hole = _mudflat_rectangle()
    coast = [_LS([(-400.0, 0.0), (400.0, 0.0)])]
    kept = seaward_boundary_lines([exterior], coast, min_dist_m=150.0)
    assert kept
    hit = last_boundary_along_ray(
        (0.0, 0.0), (0.0, -1.0), kept, max_dist_m=800.0)
    assert hit[1] == pytest.approx(-500.0)
    # 육지 변(y=-2)만으로 된 구간은 없어야 한다.
    for seg in kept:
        if all(abs(pt[1] + 2.0) < 1e-6 for pt in seg):
            raise AssertionError('landward-only segment kept')


def test_keepout_is_w_to_l_not_disk():
    coast = [(-250.0, 0.0), (0.0, 0.0), (250.0, 0.0)]
    seaward = [[(-250.0, -500.0), (250.0, -500.0)]]
    high = waterline_keepout_from_coast(
        [coast], (0.0, -15.0), seaward, 1.0,
        half_length_m=80.0, interval_m=10.0, max_dist_m=800.0,
        alpha_min=0.0)
    assert high is not None
    poly = ShapelyPolygon(high)
    xs = [pt[0] for pt in high]
    ys = [pt[1] for pt in high]
    assert max(xs) - min(xs) < 250.0
    assert max(ys) - min(ys) < 550.0
    assert poly.contains(ShapelyPoint(0.0, -250.0))
    assert not poly.contains(ShapelyPoint(0.0, 20.0))
    assert not poly.contains(ShapelyPoint(0.0, -520.0))
