"""바다 방향 헤딩 — PoseWithCovarianceStamped Arrow 용 순수함수."""

import math

from eclipse_pkg.tide_plan import (
    coastline_water_polygon,
    resolve_strtree_nearest,
    seaward_rectangle,
    snap_to_coast_offset,
    yaw_from_direction,
    yaw_to_quat_zw,
)


def test_yaw_from_direction_cardinals():
    assert yaw_from_direction(1.0, 0.0) == 0.0
    assert math.isclose(yaw_from_direction(0.0, 1.0), math.pi / 2.0)
    assert math.isclose(abs(yaw_from_direction(-1.0, 0.0)), math.pi)
    assert math.isclose(yaw_from_direction(0.0, -1.0), -math.pi / 2.0)


def test_yaw_from_direction_rejects_zero_and_nan():
    assert yaw_from_direction(0.0, 0.0) is None
    assert yaw_from_direction(float('nan'), 1.0) is None
    assert yaw_from_direction(1.0, float('inf')) is None


def test_yaw_to_quat_zw_matches_heading_visual_formula():
    for yaw in (0.0, math.pi / 2.0, math.pi, -math.pi / 2.0, 0.3):
        qz, qw = yaw_to_quat_zw(yaw)
        assert math.isclose(qz, math.sin(yaw / 2.0))
        assert math.isclose(qw, math.cos(yaw / 2.0))
        assert math.isclose(qz * qz + qw * qw, 1.0, abs_tol=1e-12)


def test_resolve_strtree_nearest_index_zero_is_valid():
    geoms = ['first', 'second']
    assert resolve_strtree_nearest(0, geoms) == 'first'
    assert resolve_strtree_nearest(1, geoms) == 'second'


def test_resolve_strtree_nearest_none_and_oob():
    geoms = ['only']
    assert resolve_strtree_nearest(None, geoms) is None
    assert resolve_strtree_nearest(-1, geoms) is None
    assert resolve_strtree_nearest(3, geoms) is None
    assert resolve_strtree_nearest(0, None) is None
    assert resolve_strtree_nearest('nope', geoms) is None


class _FakeLine:
    geom_type = 'LineString'


def test_resolve_strtree_nearest_returns_geometry_as_is():
    line = _FakeLine()
    assert resolve_strtree_nearest(line, ['ignored']) is line


def test_seaward_rectangle_east_does_not_cover_robot():
    corners = seaward_rectangle(
        0.0, 0.0, 1.0, 0.0,
        length_m=30.0, half_width_m=15.0, start_offset_m=5.0)
    assert corners is not None
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    assert min(xs) == 5.0
    assert max(xs) == 35.0
    assert min(ys) == -15.0
    assert max(ys) == 15.0
    # 로봇 (0,0) 은 근변보다 육지 쪽
    assert all(c[0] > 0.0 for c in corners)


def test_seaward_rectangle_rejects_bad_inputs():
    assert seaward_rectangle(0.0, 0.0, 0.0, 0.0, 30.0, 15.0, 5.0) is None
    assert seaward_rectangle(0.0, 0.0, 1.0, 0.0, 0.0, 15.0, 5.0) is None
    assert seaward_rectangle(0.0, 0.0, 1.0, 0.0, 30.0, -1.0, 5.0) is None


def test_seaward_rectangle_north_extends_only_that_way():
    corners = seaward_rectangle(
        10.0, 20.0, 0.0, 2.0,
        length_m=30.0, half_width_m=15.0, start_offset_m=5.0)
    ys = [c[1] for c in corners]
    assert min(ys) == 25.0
    assert max(ys) == 55.0
    assert all(c[1] > 20.0 for c in corners)


def test_coastline_water_polygon_is_anchored_at_coast_not_robot():
    # 로봇 (0,0), 해안선은 동쪽 40 m. 물은 해안선에서 더 동쪽으로 30 m.
    corners = coastline_water_polygon(
        0.0, 0.0, 40.0, 0.0, length_m=30.0, half_width_m=15.0)
    xs = [c[0] for c in corners]
    assert min(xs) == 40.0
    assert max(xs) == 70.0
    # 로봇 앞 5~35 m 상자(옛 구현)가 아님
    assert min(xs) != 5.0
    assert all(c[0] >= 40.0 for c in corners)


def test_snap_to_coast_offset_keeps_side_and_distance():
    # 점 x=0, 해안선 x=40 → 15 m 쪽으로 당기면 x=25
    snapped = snap_to_coast_offset(0.0, 0.0, 40.0, 0.0, 15.0)
    assert snapped is not None
    assert snapped[0] == 25.0
    assert snapped[1] == 0.0
    assert snap_to_coast_offset(0.0, 0.0, 0.0, 0.0, 15.0) is None
