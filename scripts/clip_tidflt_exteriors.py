"""WGIS_TIDFLT 외곽만 잘라 EPSG:5186 LineString 으로 저장한다.

구멍을 쓰지 않는다. 박스 클립으로 가짜 변을 만들지 않는다.
창과 겹치는 폴리곤의 외곽 전체를 넣는다.
"""

import argparse
from pathlib import Path

import fiona
import pyproj
from shapely.geometry import box, shape
from shapely.ops import transform as shp_transform

SNAP_LON = 126.265655206
SNAP_LAT = 35.610849735
PIN_LON = 126.551209635
PIN_LAT = 35.538593516
UTMK = (
    '+proj=tmerc +lat_0=38 +lon_0=127.5 +k=0.9996 '
    '+x_0=1000000 +y_0=2000000 +ellps=WGS84 +units=m +no_defs'
)


def _window_union(radius_m):
    to_utmk = pyproj.Transformer.from_crs('EPSG:4326', UTMK, always_xy=True)
    boxes = []
    for lon, lat in ((SNAP_LON, SNAP_LAT), (PIN_LON, PIN_LAT)):
        sx, sy = to_utmk.transform(lon, lat)
        boxes.append(box(
            sx - radius_m, sy - radius_m, sx + radius_m, sy + radius_m))
    return boxes[0].union(boxes[1])


def clip_tidflt_exteriors(src_path, out_path, radius_m=35000.0):
    to_5186 = pyproj.Transformer.from_crs(UTMK, 'EPSG:5186', always_xy=True)
    win = _window_union(radius_m)
    kept = []
    with fiona.open(src_path) as src:
        for rec in src:
            geom = shape(rec['geometry'])
            if geom.is_empty or not geom.intersects(win):
                continue
            polys = []
            if geom.geom_type == 'Polygon':
                polys = [geom]
            elif geom.geom_type == 'MultiPolygon':
                polys = list(geom.geoms)
            for poly in polys:
                if poly.is_empty:
                    continue
                exterior = poly.exterior
                if exterior.is_empty or exterior.length <= 0.0:
                    continue
                reproj = shp_transform(
                    lambda x, y, z=None: to_5186.transform(x, y), exterior)
                coords = list(reproj.coords)
                if len(coords) >= 2:
                    kept.append(coords)

    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    for ext in ('.shp', '.shx', '.dbf', '.prj', '.cpg'):
        sibling = out.with_suffix(ext)
        if sibling.exists():
            sibling.unlink()
    schema = {'geometry': 'LineString', 'properties': {'SRC': 'str:16'}}
    with fiona.open(
            out, 'w', driver='ESRI Shapefile', crs='EPSG:5186',
            schema=schema, encoding='utf-8') as dest:
        for coords in kept:
            dest.write({
                'geometry': {'type': 'LineString', 'coordinates': coords},
                'properties': {'SRC': 'TIDFLT_EXT'},
            })
    return len(kept)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--src', default='/home/lee/WGIS_TIDFLT.shp')
    parser.add_argument(
        '--out', default='datasets/tidflt/tidflt_gomso_5186.shp')
    args = parser.parse_args()
    count = clip_tidflt_exteriors(args.src, args.out)
    print(f'wrote {args.out} n={count}')


if __name__ == '__main__':
    main()
