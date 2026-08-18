"""갯벌 시뮬용 가짜 GPS. /gps/fix 에는 절대 발행하지 않는다.

tide_watch 만 /gps/fix_tide_sim 을 구독하게 한 뒤 이 노드를 켠다.
EKF / navsat 은 실 /gps/fix 를 그대로 쓴다.
"""

import os

import pyproj
import rclpy
import shapefile as pyshp
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from shapely.geometry import LineString
from shapely.geometry import Point as ShapelyPoint
from shapely.ops import nearest_points
from shapely.strtree import STRtree

from eclipse_pkg.tide_plan import resolve_strtree_nearest, snap_to_coast_offset

_BLOCKED_TOPICS = frozenset({
    '/gps/fix',
    'gps/fix',
    '/gps/fix_gated',
    'gps/fix_gated',
})


class TideSimGps(Node):
    """해안선 근처 가짜 NavSatFix 를 tide_watch 전용 토픽으로 발행한다."""

    def __init__(self):
        super().__init__('tide_sim_gps')
        self.declare_parameter('topic', '/gps/fix_tide_sim')
        self.declare_parameter('latitude', 35.6200)
        self.declare_parameter('longitude', 126.2500)
        self.declare_parameter('rate_hz', 5.0)
        self.declare_parameter('snap_offset_m', 15.0)
        self.declare_parameter(
            'coastline_shapefile',
            '/workspaces/eclipse-test-2/datasets/coastline/2026 해안선.shp',
        )

        topic = str(self.get_parameter('topic').value or '')
        if topic.rstrip('/') in _BLOCKED_TOPICS or topic in _BLOCKED_TOPICS:
            raise SystemExit(
                'tide_sim_gps 는 /gps/fix 에 발행할 수 없다. '
                '기본 /gps/fix_tide_sim 을 쓰고 tide_watch gps_topic 을 그쪽으로 돌려라.'
            )

        lat = float(self.get_parameter('latitude').value)
        lon = float(self.get_parameter('longitude').value)
        offset = float(self.get_parameter('snap_offset_m').value)
        shp = str(self.get_parameter('coastline_shapefile').value or '')

        self._lat, self._lon, dist = self._maybe_snap(lat, lon, shp, offset)
        self.get_logger().info(
            f'tide_sim_gps topic={topic} lat={self._lat:.7f} lon={self._lon:.7f} '
            f'coast_dist={dist:.1f}m (polygon 은 로봇 map 위치에서 이 거리만큼 떨어짐)'
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self._pub = self.create_publisher(NavSatFix, topic, qos)
        rate = float(self.get_parameter('rate_hz').value)
        if rate <= 0.0:
            rate = 5.0
        self.create_timer(1.0 / rate, self._tick)

    def _maybe_snap(self, lat, lon, shp, offset):
        if not shp or not os.path.isfile(shp) or offset <= 0.0:
            return lat, lon, float('nan')
        to_5186 = pyproj.Transformer.from_crs(
            'EPSG:4326', 'EPSG:5186', always_xy=True)
        to_ll = pyproj.Transformer.from_crs(
            'EPSG:5186', 'EPSG:4326', always_xy=True)
        reader = pyshp.Reader(shp)
        lines = [LineString(shape.points) for shape in reader.shapes()]
        reader.close()
        tree = STRtree(lines)
        x, y = to_5186.transform(lon, lat)
        query = ShapelyPoint(x, y)
        line = resolve_strtree_nearest(tree.nearest(query), lines)
        if line is None or line.is_empty:
            return lat, lon, float('nan')
        coast = nearest_points(query, line)[1]
        snapped = snap_to_coast_offset(x, y, coast.x, coast.y, offset)
        if snapped is None:
            return lat, lon, float('nan')
        sx, sy = snapped
        slon, slat = to_ll.transform(sx, sy)
        dist = ((coast.x - sx) ** 2 + (coast.y - sy) ** 2) ** 0.5
        return slat, slon, dist

    def _tick(self):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gps_link'
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = float(self._lat)
        msg.longitude = float(self._lon)
        msg.altitude = 0.0
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TideSimGps()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
