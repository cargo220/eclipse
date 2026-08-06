"""Route one manual, Nav2, or person-parking velocity source to the motors."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from eclipse_pkg.cmd_vel_logic import (
    SOURCE_MANUAL,
    SOURCE_NAV,
    SOURCE_PERSON,
    selected_source,
)


class CmdVelRouter(Node):
    """Publish only the command belonging to the current drive mode."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_router')
        self.declare_parameter('source_timeout_sec', 0.5)
        self.source_timeout_sec = float(
            self.get_parameter('source_timeout_sec').value
        )

        self.autonomy_active = False
        self.person_state = 'IDLE'
        self.active_source = None
        self.latest = {}

        self.output_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            Twist,
            '/cmd_vel/manual',
            lambda msg: self._velocity_callback(SOURCE_MANUAL, msg),
            10,
        )
        self.create_subscription(
            Twist,
            '/cmd_vel/nav',
            lambda msg: self._velocity_callback(SOURCE_NAV, msg),
            10,
        )
        self.create_subscription(
            Twist,
            '/cmd_vel/person',
            lambda msg: self._velocity_callback(SOURCE_PERSON, msg),
            10,
        )
        self.create_subscription(
            Bool,
            '/drive/autonomy_active',
            self._autonomy_callback,
            10,
        )
        self.create_subscription(
            String,
            '/person_park/status',
            self._status_callback,
            10,
        )
        self.create_timer(0.05, self._publish_selected)
        self.get_logger().info(
            'cmd_vel router ready: manual/nav/person -> /cmd_vel'
        )

    def _velocity_callback(self, source: str, msg: Twist) -> None:
        self.latest[source] = (msg, self._now_sec())

    def _autonomy_callback(self, msg: Bool) -> None:
        self.autonomy_active = bool(msg.data)

    def _status_callback(self, msg: String) -> None:
        self.person_state = msg.data

    def _publish_selected(self) -> None:
        source = selected_source(self.autonomy_active, self.person_state)
        if source != self.active_source:
            # 소스 전환 경계에서는 반드시 정지 명령을 한 번 보낸다.
            self.output_pub.publish(Twist())
            self.active_source = source
            self.get_logger().info(f'cmd_vel source -> {source}')
            return

        item = self.latest.get(source)
        if item is None or self._now_sec() - item[1] > self.source_timeout_sec:
            self.output_pub.publish(Twist())
            return
        self.output_pub.publish(item[0])

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelRouter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
