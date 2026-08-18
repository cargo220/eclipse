"""MCP call_service/send_action_goal gate for TARS.

Proxies every service/action name audited in ``mcp_gate_policy.POLICY``
under ``/mcp_gate/<name>``, resolving message/action types dynamically via
``rosidl_runtime_py`` so no per-type wiring lives here — the policy table is
the single source of truth for what exists and at what tier. Every tier
(including DENY) gets a proxy: a DENY entry still exists under
``/mcp_gate/*`` and rejects cleanly with a logged reason, rather than being
absent — an absent name would just push a client back onto the raw,
un-gated name instead of a clear refusal.

**This node alone does not stop a client from calling the raw dangerous
name directly** (e.g. ``/navigate_to_pose`` instead of
``/mcp_gate/navigate_to_pose``) if it can already reach the ROS graph —
gating only works if whatever bridges MCP to ROS (rosbridge / ros-mcp-server)
is configured to expose *only* the ``/mcp_gate/*`` names, or the MCP-facing
DDS participant is restricted via SROS2 permissions. Neither of those exists
yet (see AGENTS.md, `send_action_goal`/`call_service` 게이팅 상태). Source-only
today: nothing calls these names yet — not wired into any launch file.

Every proxy callback re-checks ``mcp_gate_policy.decision_for`` at call time
(not just at wiring time) as defense in depth, and PERMIT_GATED entries are
additionally gated on ``/safety/motion_permit`` (see safety_supervisor.py).
POLICY currently has zero PERMIT_GATED entries — every entry is either
always-safe ALLOW or DENY — so that check is exercised by no live traffic
today, but the node deliberately proxies both tiers uniformly.

Async service/action callbacks + call_async/send_goal_async, never a
blocking client.call() from inside a callback (see
ros2-engineering-skills/references/nodes-executors.md, "Critical pattern:
calling a service from a callback" — waiting synchronously inside a callback
deadlocks the executor). Requires a ReentrantCallbackGroup and
MultiThreadedExecutor because the proxy client and its owning service/action
server share this node.
"""

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rosidl_runtime_py.utilities import get_action, get_service
from std_msgs.msg import Bool

from eclipse_pkg.mcp_gate_policy import (
    KIND_ACTION,
    KIND_SERVICE,
    POLICY,
    decision_for,
    requires_permit,
)

GATE_PREFIX = '/mcp_gate'
# safety_supervisor publishes /safety/motion_permit every 0.2s; 3x that
# period tolerates one missed heartbeat before treating permit as lost
# (same margin as cmd_vel_router.py).
MOTION_PERMIT_TIMEOUT_SEC = 0.6
SERVICE_WAIT_TIMEOUT_SEC = 1.0


class McpActionGate(Node):
    """Forward only policy-allowed service/action calls, permit-gated when required."""

    def __init__(self) -> None:
        super().__init__('mcp_action_gate')

        self.motion_permit = False
        self.motion_permit_last_seen = None
        permit_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, '/safety/motion_permit', self._motion_permit_callback, permit_qos
        )

        # 프록시 클라이언트와 그 서버가 같은 노드에 있으므로 async 콜백이라도
        # ReentrantCallbackGroup + MultiThreadedExecutor가 필요하다.
        self._gate_group = ReentrantCallbackGroup()
        self._service_clients = {}
        self._action_clients = {}

        wired = 0
        for name, entry in POLICY.items():
            gated_name = GATE_PREFIX + name
            if entry.kind == KIND_SERVICE:
                self._wire_service(name, gated_name, entry)
            elif entry.kind == KIND_ACTION:
                self._wire_action(name, gated_name, entry)
            else:
                continue
            wired += 1

        self.get_logger().info(
            f'mcp_action_gate ready: {wired} audited name(s) proxied under '
            f"{GATE_PREFIX}/* (raw names remain reachable outside this node "
            '— see module docstring)'
        )

    def _motion_permit_callback(self, msg: Bool) -> None:
        self.motion_permit = bool(msg.data)
        self.motion_permit_last_seen = self._now_sec()

    def _permit_ok(self) -> bool:
        # 퍼밋 메시지를 아직 못 봤거나 supervisor가 침묵 중이면 둘 다 "정지"로
        # 취급한다 — 침묵을 허가로 읽으면 안 된다 (cmd_vel_router.py와 동일 원칙).
        if self.motion_permit_last_seen is None:
            return False
        if self._now_sec() - self.motion_permit_last_seen > MOTION_PERMIT_TIMEOUT_SEC:
            return False
        return self.motion_permit

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def _blocked(self, decision) -> bool:
        if decision.tier == 'deny':
            return True
        return requires_permit(decision.tier) and not self._permit_ok()

    # -- services ---------------------------------------------------------

    def _wire_service(self, real_name: str, gated_name: str, entry) -> None:
        srv_cls = get_service(entry.type)
        client = self.create_client(
            srv_cls, real_name, callback_group=self._gate_group
        )
        self._service_clients[real_name] = client

        async def _callback(request, response, real_name=real_name, entry=entry, client=client):
            decision = decision_for(real_name, entry.type)
            if self._blocked(decision):
                self.get_logger().warn(
                    f'mcp_gate denied service {real_name}: {decision.reason}'
                )
                return response  # 기본값(0/False 등) 그대로 반환, 실제 호출 없음
            if not client.wait_for_service(timeout_sec=SERVICE_WAIT_TIMEOUT_SEC):
                self.get_logger().error(f'mcp_gate: {real_name} unreachable')
                return response
            return await client.call_async(request)

        self.create_service(
            srv_cls, gated_name, _callback, callback_group=self._gate_group
        )

    # -- actions ------------------------------------------------------------

    def _wire_action(self, real_name: str, gated_name: str, entry) -> None:
        action_cls = get_action(entry.type)
        client = ActionClient(
            self, action_cls, real_name, callback_group=self._gate_group
        )
        self._action_clients[real_name] = client

        def _goal_callback(goal_request, real_name=real_name, entry=entry):
            decision = decision_for(real_name, entry.type)
            if self._blocked(decision):
                self.get_logger().warn(
                    f'mcp_gate rejected goal for {real_name}: {decision.reason}'
                )
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT

        def _cancel_callback(goal_handle):
            return CancelResponse.ACCEPT

        async def _execute_callback(
            goal_handle, real_name=real_name, client=client, action_cls=action_cls
        ):
            if not client.wait_for_server(timeout_sec=SERVICE_WAIT_TIMEOUT_SEC):
                self.get_logger().error(f'mcp_gate: {real_name} unreachable')
                goal_handle.abort()
                return action_cls.Result()
            send_goal_future = client.send_goal_async(
                goal_handle.request,
                feedback_callback=lambda fb: goal_handle.publish_feedback(fb.feedback),
            )
            real_goal_handle = await send_goal_future
            if not real_goal_handle.accepted:
                goal_handle.abort()
                return action_cls.Result()
            result = await real_goal_handle.get_result_async()
            goal_handle.succeed()
            return result.result

        ActionServer(
            self,
            action_cls,
            gated_name,
            execute_callback=_execute_callback,
            goal_callback=_goal_callback,
            cancel_callback=_cancel_callback,
            callback_group=self._gate_group,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = McpActionGate()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
