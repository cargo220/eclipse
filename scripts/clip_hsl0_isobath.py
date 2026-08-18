"""WGIS_ISOBATH에서 HSL=0만 잘라 EPSG:5186으로 저장한다."""

import argparse
from pathlib import Path

import fiona
import pyproj
from shapely.geometry import Point, box, shape
from shapely.ops import transform as shp_transform

SNAP_LON = 126.265655206
SNAP_LAT = 35.610849735
UTMK = (
    '+proj=tmerc +lat_0=38 +lon_0=127.5 +k=0.9996 '
    '+x_0=1000000 +y_0=2000000 +ellps=WGS84 +units=m +no_defs'
)


def clip_hsl0(src_path, out_path, lon=SNAP_LON, lat=SNAP_LAT, radius_m=30000.0):
    to_utmk = pyproj.Transformer.from_crs('EPSG:4326', UTMK, always_xy=True)
    to_5186 = pyproj.Transformer.from_crs(UTMK, 'EPSG:5186', always_xy=True)
    sx, sy = to_utmk.transform(lon, lat)
    win = box(sx - radius_m, sy - radius_m, sx + radius_m, sy + radius_m)
    kept = []
    with fiona.open(src_path) as src:
        for rec in src:
            value = rec['properties'].get('HSL')
            if value is None or int(value) != 0:
                continue
            geom = shape(rec['geometry'])
            if geom.is_empty or not geom.intersects(win):
                continue
            clipped = geom.intersection(win)
            if clipped.is_empty:
                continue
            if clipped.geom_type == 'LineString':
                parts = [clipped]
            elif clipped.geom_type == 'MultiLineString':
                parts = list(clipped.geoms)
            elif clipped.geom_type == 'GeometryCollection':
                parts = [part for part in clipped.geoms if part.geom_type == 'LineString']
            else:
                parts = []
            for part in parts:
                if part.is_empty or part.length == 0:
                    continue
                reproj = shp_transform(lambda x, y, z=None: to_5186.transform(x, y), part)
                coords = list(reproj.coords)
                if len(coords) >= 2:
                    kept.append(coords)

    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    for ext in ('.shp', '.shx', '.dbf', '.prj', '.cpg'):
        sibling = out.with_suffix(ext)
        if sibling.exists():
            sibling.unlink()
    schema = {'geometry': 'LineString', 'properties': {'HSL': 'int'}}
    with fiona.open(out, 'w', driver='ESRI Shapefile', crs='EPSG:5186',
                    schema=schema, encoding='utf-8') as dest:
        for coords in kept:
            dest.write({
                'geometry': {'type': 'LineString', 'coordinates': coords},
                'properties': {'HSL': 0},
            })
    to_5186_ll = pyproj.Transformer.from_crs('EPSG:4326', 'EPSG:5186', always_xy=True)
    px, py = to_5186_ll.transform(lon, lat)
    nearest = None
    with fiona.open(out) as src:
        for rec in src:
            dist = shape(rec['geometry']).distance(Point(px, py))
            if nearest is None or dist < nearest:
                nearest = dist
    return len(kept), nearest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--src', required=True)
    parser.add_argument(
        '--out', default='datasets/isobath/hsl0_gomso_5186.shp')
    args = parser.parse_args()
    count, nearest = clip_hsl0(args.src, args.out)
    print(f'wrote {args.out} n={count} nearest_m={nearest}')


if __name__ == '__main__':
    main()
