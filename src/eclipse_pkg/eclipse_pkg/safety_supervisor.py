"""Robot-wide motion permit heartbeat and E-stop latch for TARS.

Publishes /safety/motion_permit at a fixed period; cmd_vel_router treats
both an explicit False and permit silence as "stopped" (fail-safe). The
latch is set by a manual /safety/estop call or by losing the controller's
/motor/safety_state heartbeat, and can only be cleared via /safety/estop_reset
after that heartbeat is confirmed alive again.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

# eclipse_test_controller publishes /motor/safety_state every MOTOR_SAFETY_DT
# (0.5s); 3x that period tolerates one missed cycle before declaring it dead.
CONTROLLER_LIVENESS_TIMEOUT_SEC = 1.5
MOTION_PERMIT_PERIOD_SEC = 0.2


class SafetySupervisor(Node):
    """Latch /safety/motion_permit False on manual e-stop or lost controller heartbeat."""

    def __init__(self) -> None:
        super().__init__('safety_supervisor')

        self.estopped = True  # 부팅 직후에는 항상 정지 상태로 시작한다.
        self.estop_reason = 'boot'
        self.controller_last_seen = None

        permit_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.permit_pub = self.create_publisher(
            Bool, '/safety/motion_permit', permit_qos
        )

        self.create_subscription(
            String, '/motor/safety_state', self._controller_state_callback, 10
        )
        self.create_service(Trigger, '/safety/estop', self._estop_callback)
        self.create_service(
            Trigger, '/safety/estop_reset', self._estop_reset_callback
        )

        self.create_timer(MOTION_PERMIT_PERIOD_SEC, self._tick)
        self.get_logger().warn(
            'safety_supervisor booted latched; call /safety/estop_reset '
            'once /motor/safety_state is confirmed live'
        )

    def _controller_state_callback(self, msg: String) -> None:
        self.controller_last_seen = self._now_sec()
        if msg.data.startswith('FAULT_') and not self.estopped:
            self._latch(f'controller_fault:{msg.data}')

    def _controller_alive(self) -> bool:
        if self.controller_last_seen is None:
            return False
        return (
            self._now_sec() - self.controller_last_seen
        ) <= CONTROLLER_LIVENESS_TIMEOUT_SEC

    def _latch(self, reason: str) -> None:
        if not self.estopped:
            self.get_logger().error(f'motion permit revoked: {reason}')
        self.estopped = True
        self.estop_reason = reason

    def _estop_callback(self, request, response):
        self._latch('manual_estop')
        response.success = True
        response.message = 'estop latched'
        return response

    def _estop_reset_callback(self, request, response):
        # 조건 재확인 후에만 해제한다 — reset은 권한만 복원하지, 정지된 동작을
        # 대신 재생하지 않는다 (움직이려면 각 소스가 다시 명령을 보내야 한다).
        if not self._controller_alive():
            response.success = False
            response.message = (
                'refused: /motor/safety_state heartbeat not seen recently'
            )
            return response
        self.estopped = False
        self.estop_reason = ''
        self.get_logger().warn('motion permit reset')
        response.success = True
        response.message = 'motion permit restored'
        return response

    def _tick(self) -> None:
        if not self._controller_alive():
            self._latch('controller_heartbeat_lost')
        msg = Bool()
        msg.data = not self.estopped
        self.permit_pub.publish(msg)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetySupervisor()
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
