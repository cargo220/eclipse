"""L1: 해측 바깥 변 고정 띠. 조위 수위선 없음."""

import os

import pytest
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from eclipse_pkg.tide_waterline import (
    DEFAULT_ALONG_HALF_M,
    DEFAULT_COAST_CLEAR_M,
    DEFAULT_COAST_EDGE_CLEAR_M,
    DEFAULT_CORRIDOR_M,
    DEFAULT_CORRIDOR_OUTER_RATIO,
    DEFAULT_EDGE_INSET_M,
    DEFAULT_EDGE_INSET_RATIO,
    DEFAULT_PERIMETER_RATIO,
    DEFAULT_RADIUS_M,
    DEFAULT_STATION_M,
    _closed_line_to_polygon,
    corridor_outer_keepout,
    domain_width_from_coast,
    dump_keepout_geojson,
    keepout_geojson_filename,
    load_keepout_geojson,
    resolve_keepout_geojson_path,
    load_line_geoms,
    load_mudflat_polygons,
    local_domain,
    mudflat_perimeter_keepout,
    fill_triangles_from_rings,
    grow_keepout_toward_coast,
    keepout_grow_span_m,
    point_on_mudflat,
    rings_5186_to_map,
    seaward_edge_keepout,
    seaward_mudflat_width,
)

_TIDFLT = os.path.join(
    os.path.dirname(__file__), '..', '..', '..',
    'datasets', 'tidflt', 'tidflt_gomso_5186.shp')
_COAST = os.path.join('/home/lee', '2026 해안선', '2026 해안선.shp')
_PIN_LONLAT = (126.551209635, 35.538593516)
_ROAD_LONLAT = (126.55270, 35.53214)


def _strip_coast():
    return [LineString([(-400.0, 0.0), (400.0, 0.0)])]


def _strip_mudflat():
    return [Polygon([
        (-300.0, 0.0), (300.0, 0.0),
        (300.0, 200.0), (-300.0, 200.0),
        (-300.0, 0.0),
    ])]


def _bay_fill():
    coast = [LineString([(-500.0, 0.0), (500.0, 0.0)])]
    mudflat = [Polygon([
        (-400.0, 0.0), (400.0, 0.0),
        (400.0, 4000.0), (-400.0, 4000.0),
        (-400.0, 0.0),
    ])]
    return mudflat, coast


def _as_poly(rings):
    assert rings
    if isinstance(rings[0], tuple):
        rings = [rings]
    polys = []
    for ring in rings:
        poly = Polygon(ring)
        assert poly.is_valid
        assert poly.area > 0.0
        polys.append(poly)
    if len(polys) == 1:
        return polys[0]
    return unary_union(polys)


def test_defaults():
    assert DEFAULT_RADIUS_M == 20000.0
    assert DEFAULT_ALONG_HALF_M == 20000.0
    assert DEFAULT_EDGE_INSET_M == 0.0
    assert DEFAULT_EDGE_INSET_RATIO == 0.10
    assert DEFAULT_COAST_CLEAR_M == 0.0
    assert DEFAULT_STATION_M == 60.0
    assert DEFAULT_CORRIDOR_M == 400.0
    assert DEFAULT_CORRIDOR_OUTER_RATIO == 0.10
    assert DEFAULT_COAST_EDGE_CLEAR_M == 30.0
    assert DEFAULT_PERIMETER_RATIO == 0.10


def test_strip_blocks_outer_edge_not_coast():
    ring = seaward_edge_keepout(
        _strip_mudflat(), _strip_coast(), (0.0, -15.0),
        inset_m=80.0, search_m=300.0, along_half_m=300.0)
    poly = _as_poly(ring)
    assert poly.contains(Point(0.0, 160.0))
    assert not poly.contains(Point(0.0, 40.0))
    assert not poly.contains(Point(0.0, -15.0))
    assert not poly.contains(Point(0.0, -50.0))


def test_strip_width_is_local_opposite_edge():
    domain = local_domain(_strip_mudflat(), (0.0, -15.0), 300.0)
    width = domain_width_from_coast(domain, _strip_coast())
    assert width == pytest.approx(200.0, abs=2.0)


def test_bay_fill_band_is_on_far_edge():
    mudflat, coast = _bay_fill()
    ring = seaward_edge_keepout(
        mudflat, coast, (0.0, 15.0),
        search_m=20000.0, along_half_m=300.0)
    poly = _as_poly(ring)
    # 폭 4000 m → 띠 약 400 m, 바깥 변 근처.
    assert poly.contains(Point(0.0, 3800.0))
    assert not poly.contains(Point(0.0, 200.0))
    assert not poly.contains(Point(0.0, 15.0))
    assert not poly.contains(Point(0.0, 4100.0))
    assert not poly.contains(Point(0.0, -50.0))
    minx, miny, maxx, maxy = poly.bounds
    assert maxy - miny < 550.0
    assert maxy < 4010.0


def test_inset_is_ten_percent_of_width():
    # 폭 200 m → 띠 20 m, 바깥만. 해안선 쪽은 열림.
    ring = seaward_edge_keepout(
        _strip_mudflat(), _strip_coast(), (0.0, -15.0),
        search_m=20000.0, along_half_m=300.0)
    poly = _as_poly(ring)
    assert poly.contains(Point(0.0, 180.0))
    assert not poly.contains(Point(0.0, 20.0))
    assert not poly.contains(Point(0.0, 100.0))


def test_empty_inputs_yield_none():
    assert seaward_edge_keepout([], _strip_coast(), (0.0, 0.0)) is None
    assert seaward_edge_keepout(_strip_mudflat(), [], (0.0, 0.0)) is None
    assert seaward_edge_keepout(
        _strip_mudflat(), _strip_coast(), (0.0, 0.0),
        search_m=0.0) is None


def test_r_max_follows_local_mudflat_width():
    strip_w = seaward_mudflat_width(
        _strip_mudflat()[0], _strip_coast(), (0.0, -15.0),
        (0.0, 1.0), 300.0, 20000.0)
    assert strip_w == pytest.approx(200.0, abs=15.0)
    mudflat, coast = _bay_fill()
    bay_w = seaward_mudflat_width(
        mudflat[0], coast, (0.0, 15.0),
        (0.0, 1.0), 300.0, 20000.0)
    assert bay_w == pytest.approx(4000.0, abs=20.0)


def test_band_follows_coast_not_square_stub():
    mudflat = [Polygon([
        (-800.0, 0.0), (800.0, 0.0),
        (800.0, 800.0), (-800.0, 800.0),
        (-800.0, 0.0),
    ])]
    coast = [LineString([(-800.0, 0.0), (800.0, 0.0)])]
    ring = seaward_edge_keepout(
        mudflat, coast, (0.0, 15.0),
        inset_m=80.0, search_m=500.0, along_half_m=400.0)
    poly = _as_poly(ring)
    assert poly.contains(Point(-300.0, 450.0))
    assert poly.contains(Point(300.0, 450.0))
    minx, _miny, maxx, _maxy = poly.bounds
    assert maxx - minx > 600.0


def test_picks_mudflat_at_nearest_coast_not_robot():
    # 로봇은 육지. 발밑 작은 면이 아니라 C 에 붙은 갯벌을 쓴다.
    coast = _strip_coast()
    mud_at_coast = Polygon([
        (-300.0, 0.0), (300.0, 0.0),
        (300.0, 200.0), (-300.0, 200.0),
        (-300.0, 0.0),
    ])
    decoy = Polygon([
        (-80.0, -120.0), (80.0, -120.0),
        (80.0, -40.0), (-80.0, -40.0),
        (-80.0, -120.0),
    ])
    ring = seaward_edge_keepout(
        [decoy, mud_at_coast], coast, (0.0, -80.0),
        inset_m=80.0, search_m=300.0, along_half_m=300.0)
    poly = _as_poly(ring)
    assert poly.contains(Point(0.0, 160.0))
    assert not poly.contains(Point(0.0, -80.0))
    assert not poly.contains(Point(0.0, -70.0))


def test_multiple_seaward_faces_all_returned():
    coast = [LineString([(-800.0, 0.0), (800.0, 0.0)])]
    left = Polygon([
        (-400.0, 0.0), (-40.0, 0.0),
        (-40.0, 200.0), (-400.0, 200.0),
        (-400.0, 0.0),
    ])
    right = Polygon([
        (40.0, 0.0), (400.0, 0.0),
        (400.0, 200.0), (40.0, 200.0),
        (40.0, 0.0),
    ])
    rings = seaward_edge_keepout(
        [left, right], coast, (0.0, -15.0),
        inset_m=40.0, search_m=300.0, along_half_m=500.0)
    assert rings is not None
    assert len(rings) >= 2
    poly = _as_poly(rings)
    assert poly.contains(Point(-200.0, 180.0))
    assert poly.contains(Point(200.0, 180.0))
    assert not poly.contains(Point(0.0, 20.0))
    assert not poly.contains(Point(0.0, -15.0))


def test_overlap_south_of_coast_is_not_blocked():
    coast = _strip_coast()
    mudflat = [Polygon([
        (-300.0, -40.0), (300.0, -40.0),
        (300.0, 200.0), (-300.0, 200.0),
        (-300.0, -40.0),
    ])]
    ring = seaward_edge_keepout(
        mudflat, coast, (0.0, 15.0),
        inset_m=80.0, search_m=300.0)
    poly = _as_poly(ring)
    assert poly.contains(Point(0.0, 160.0))
    assert not poly.contains(Point(0.0, -20.0))


def test_closed_linestring_becomes_face():
    line = LineString([
        (0.0, 0.0), (100.0, 0.0), (100.0, 80.0),
        (0.0, 80.0), (0.0, 0.0),
    ])
    poly = _closed_line_to_polygon(line)
    assert poly is not None
    assert poly.contains(Point(50.0, 40.0))


@pytest.mark.skipif(
    not os.path.isfile(_TIDFLT) or not os.path.isfile(_COAST),
    reason='tidflt 또는 2026 해안선 shapefile 없음')
def test_real_pin_does_not_paint_wolsan_road():
    import pyproj
    to_5186 = pyproj.Transformer.from_crs(
        'EPSG:4326', 'EPSG:5186', always_xy=True)
    pin = to_5186.transform(_PIN_LONLAT[0], _PIN_LONLAT[1])
    road = to_5186.transform(_ROAD_LONLAT[0], _ROAD_LONLAT[1])
    mudflat = load_mudflat_polygons(_TIDFLT)
    coast = load_line_geoms(_COAST, origin_xy=pin, radius_m=800.0)
    ring = seaward_edge_keepout(
        mudflat, coast, pin,
        inset_m=80.0, search_m=300.0, along_half_m=300.0)
    if ring is None:
        return
    poly = _as_poly(ring)
    assert not poly.contains(Point(road[0], road[1]))
    assert not poly.contains(Point(pin[0], pin[1]))


def test_variable_width_follows_far_edge():
    # 폭 100→300. 고정 C 버퍼면 한쪽만 맞다. 로컬 폭이면 바깥 변을 따른다.
    coast = [LineString([(-400.0, 0.0), (400.0, 0.0)])]
    mudflat = [Polygon([
        (-400.0, 0.0), (400.0, 0.0),
        (400.0, 300.0), (-400.0, 100.0),
        (-400.0, 0.0),
    ])]
    rings = seaward_edge_keepout(
        mudflat, coast, (0.0, 15.0),
        search_m=500.0, along_half_m=350.0, station_m=40.0)
    poly = _as_poly(rings)
    assert poly.contains(Point(300.0, 255.0))
    assert poly.contains(Point(-300.0, 110.0))
    assert not poly.contains(Point(300.0, 40.0))
    assert not poly.contains(Point(-300.0, 20.0))
    assert not poly.contains(Point(0.0, 15.0))


def test_gap_in_mudflat_makes_two_pieces():
    coast = [LineString([(-500.0, 0.0), (500.0, 0.0)])]
    left = Polygon([
        (-400.0, 0.0), (-80.0, 0.0),
        (-80.0, 200.0), (-400.0, 200.0),
        (-400.0, 0.0),
    ])
    right = Polygon([
        (80.0, 0.0), (400.0, 0.0),
        (400.0, 200.0), (80.0, 200.0),
        (80.0, 0.0),
    ])
    rings = seaward_edge_keepout(
        [left, right], coast, (0.0, -15.0),
        inset_m=40.0, search_m=300.0, along_half_m=450.0, station_m=40.0)
    assert rings is not None
    assert len(rings) >= 2
    poly = _as_poly(rings)
    assert poly.contains(Point(-200.0, 180.0))
    assert poly.contains(Point(200.0, 180.0))
    assert not poly.contains(Point(0.0, 180.0))


@pytest.mark.skipif(
    not os.path.isfile(_TIDFLT) or not os.path.isfile(_COAST),
    reason='tidflt 또는 2026 해안선 shapefile 없음')
def test_real_pin_far_edge_is_ten_percent_band():
    import pyproj
    to_5186 = pyproj.Transformer.from_crs(
        'EPSG:4326', 'EPSG:5186', always_xy=True)
    pin = to_5186.transform(_PIN_LONLAT[0], _PIN_LONLAT[1])
    road = to_5186.transform(_ROAD_LONLAT[0], _ROAD_LONLAT[1])
    mudflat = load_mudflat_polygons(_TIDFLT)
    coast = load_line_geoms(_COAST, origin_xy=pin, radius_m=5500.0)
    ring = seaward_edge_keepout(
        mudflat, coast, pin,
        search_m=20000.0, along_half_m=2000.0)
    poly = _as_poly(ring)
    pin_pt = Point(pin[0], pin[1])
    land_n = to_5186.transform(126.537436, 35.57480)
    assert not poly.contains(Point(road[0], road[1]))
    assert not poly.contains(pin_pt)
    assert not poly.contains(Point(land_n[0], land_n[1]))
    # 로컬 폭이라 핀 근처 짧은 면도 조각이 된다. 만 채움 바깥 변 조각은 남는다.
    far = max(Polygon(part).distance(pin_pt) for part in ring)
    assert far > 2500.0
    minx, miny, maxx, maxy = poly.bounds
    assert max(maxx - minx, maxy - miny) > 600.0
    assert maxy < pin[1] + 8000.0


def _wide_strip_mud():
    return [Polygon([
        (-500.0, -10.0), (500.0, -10.0),
        (500.0, 500.0), (-500.0, 500.0),
        (-500.0, -10.0),
    ])]


def test_corridor_outer_is_360_to_400_on_wide_strip():
    rings = corridor_outer_keepout(
        _wide_strip_mud(), _strip_coast(),
        corridor_m=400.0, outer_ratio=0.10, simplify_m=1.0)
    poly = _as_poly(rings)
    assert poly.contains(Point(0.0, 380.0))
    assert not poly.contains(Point(0.0, 200.0))
    assert not poly.contains(Point(0.0, 20.0))
    assert not poly.contains(Point(0.0, 420.0))


def test_corridor_empty_when_mud_narrower_than_inner():
    rings = corridor_outer_keepout(
        _strip_mudflat(), _strip_coast(), corridor_m=400.0)
    assert rings == []


def test_corridor_geojson_roundtrip(tmp_path):
    rings = corridor_outer_keepout(
        _wide_strip_mud(), _strip_coast(),
        corridor_m=400.0, outer_ratio=0.10, simplify_m=1.0)
    path = str(tmp_path / 'keepout.geojson')
    count = dump_keepout_geojson(
        path, rings, {'rule': 'corridor_outer', 'corridor_m': 400.0})
    assert count >= 1
    loaded = load_keepout_geojson(path)
    assert len(loaded) == count
    poly = _as_poly(loaded)
    assert poly.contains(Point(0.0, 380.0))
    assert not poly.contains(Point(0.0, 20.0))


def test_keepout_filename_from_site_name():
    assert keepout_geojson_filename('jebu') == (
        'keepout_jebu_perimeter.geojson')
    assert keepout_geojson_filename('test') == (
        'keepout_test_perimeter.geojson')
    assert keepout_geojson_filename('../x') == ''
    found = resolve_keepout_geojson_path(site='jebu')
    assert found.endswith('keepout_jebu_perimeter.geojson')
    assert os.path.isfile(found)


def test_rings_5186_to_map_shifts_by_pin():
    rings = [[(100.0, 50.0), (110.0, 50.0), (110.0, 60.0)]]
    mapped = rings_5186_to_map(rings, (100.0, 50.0), (3.0, 4.0))
    assert mapped[0][0] == pytest.approx((3.0, 4.0))
    assert mapped[0][1] == pytest.approx((13.0, 4.0))
    assert rings_5186_to_map(rings, None) == []


def test_perimeter_drops_coast_and_shared_edges():
    # 두 면이 x=0 에서 맞닿음. 합치면 공유 변은 없어야 한다.
    left = Polygon([
        (-200.0, 0.0), (0.0, 0.0),
        (0.0, 200.0), (-200.0, 200.0),
        (-200.0, 0.0),
    ])
    right = Polygon([
        (0.0, 0.0), (200.0, 0.0),
        (200.0, 200.0), (0.0, 200.0),
        (0.0, 0.0),
    ])
    coast = [LineString([(-250.0, 0.0), (250.0, 0.0)])]
    rings = mudflat_perimeter_keepout(
        [left, right], coast,
        coast_clear_m=30.0, inset_m=20.0, simplify_m=0.5,
        min_line_m=50.0)
    poly = _as_poly(rings)
    assert poly.contains(Point(0.0, 190.0))
    assert poly.contains(Point(-150.0, 190.0))
    assert poly.contains(Point(150.0, 190.0))
    assert not poly.contains(Point(0.0, 100.0))
    assert not poly.contains(Point(0.0, 15.0))
    assert not poly.contains(Point(0.0, -10.0))


def test_perimeter_continues_on_narrow_tip():
    # 남쪽 끝이 150 m 로 좁다. C+360 고리면 비지만 바깥 변은 이어진다.
    mud = [Polygon([
        (-80.0, 0.0), (80.0, 0.0),
        (20.0, 150.0), (-20.0, 150.0),
        (-80.0, 0.0),
    ])]
    coast = [LineString([(-120.0, 0.0), (120.0, 0.0)])]
    rings = mudflat_perimeter_keepout(
        mud, coast, coast_clear_m=30.0, inset_m=20.0, simplify_m=0.5,
        min_line_m=30.0)
    poly = _as_poly(rings)
    assert poly.contains(Point(0.0, 140.0))
    assert not poly.contains(Point(0.0, 20.0))
    assert corridor_outer_keepout(
        mud, coast, corridor_m=400.0) == []


def test_perimeter_drops_short_specks():
    mud = [Polygon([
        (-400.0, 0.0), (400.0, 0.0),
        (400.0, 200.0), (-400.0, 200.0),
        (-400.0, 0.0),
    ])]
    # 짧은 고립 해안 조각이 작은 잔편을 만들 수 있다.
    coast = [
        LineString([(-450.0, 0.0), (450.0, 0.0)]),
        LineString([(50.0, 80.0), (70.0, 80.0)]),
    ]
    rings = mudflat_perimeter_keepout(
        mud, coast, coast_clear_m=30.0, inset_m=20.0, simplify_m=0.5,
        min_line_m=200.0)
    poly = _as_poly(rings)
    assert poly.contains(Point(0.0, 190.0))
    # 짧은 조각 근처 점은 긴 바깥 변만 남으므로 안쪽은 비어 있다.
    assert not poly.contains(Point(60.0, 80.0))


def test_keepout_grows_toward_coast_with_alpha():
    mud = _strip_mudflat()
    coast = _strip_coast()
    keepout = [[
        (-80.0, 160.0), (80.0, 160.0),
        (80.0, 190.0), (-80.0, 190.0),
    ]]
    grow_m = keepout_grow_span_m(keepout, coast, fallback_m=200.0)
    assert grow_m == pytest.approx(175.0, abs=20.0)
    low = _as_poly(grow_keepout_toward_coast(keepout, mud, 0.0, grow_m))
    high = _as_poly(grow_keepout_toward_coast(keepout, mud, 1.0, grow_m))
    assert low.contains(Point(0.0, 175.0))
    assert not low.contains(Point(0.0, 40.0))
    assert high.contains(Point(0.0, 80.0))
    assert high.area > low.area
    assert point_on_mudflat((0.0, 80.0), mud) is True
    assert point_on_mudflat((0.0, -20.0), mud) is False


def test_fill_triangles_cover_square():
    ring = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    tris = fill_triangles_from_rings([ring])
    assert len(tris) >= 6
    assert len(tris) % 3 == 0
    inside = Point(5.0, 5.0)
    covered = False
    for i in range(0, len(tris), 3):
        tri = Polygon([tris[i], tris[i + 1], tris[i + 2]])
        if tri.covers(inside):
            covered = True
            break
    assert covered is True
