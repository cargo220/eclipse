#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool


class GpsWaypointCommander(Node):
    def __init__(self):
        super().__init__('gps_waypoint_commander')

        # Foxglove /goal_pose 기본 QoS와 맞춘다.
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Subscriber for Foxglove's 3D panel click — 구조 대상 목적지.
        # 도착하면 person_park_node에게 사람 탐색/접근/주차를 이어서 시킨다.
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_pose_callback,
            qos_profile
        )

        # 단순 이동 목적지 (예: 구조자를 태우고 이동할 병원 등). 별도 Foxglove
        # Publish 패널에서 이 토픽으로 보낸다. 도착하면 사람 탐색 없이 바로
        # 자율주행을 종료하고 원격조종으로 넘긴다.
        self.goal_dropoff_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose_dropoff',
            self.goal_pose_dropoff_callback,
            qos_profile
        )

        self._needs_person_search = False
        self._last_feedback_log_sec = None

        # Action Client for Nav2 NavigateToPose
        self.nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose'
        )

        # eclipse_test_controller가 이 토픽을 구독해 Nav2 주행부터 사람 접근/주차가
        # 끝날 때까지(자율주행 전체 시퀀스 동안) heading_hold(원격조종용 직진 보조)를
        # 실시간으로 끈다. False로 돌리는 건 person_park_node 쪽 책임이다
        # (목적지 도착만으로는 자율주행 시퀀스가 끝난 게 아니라서).
        self.autonomy_active_pub = self.create_publisher(
            Bool, '/drive/autonomy_active', 10
        )
        # Nav2 도착 성공 시 사람 접근/주차 단계로 넘기는 트리거.
        self.person_park_trigger_pub = self.create_publisher(
            Bool, '/person_park/start', 10
        )

        self.get_logger().info(
            'GPS Waypoint Commander initialized. '
            'Waiting for /goal_pose from Foxglove...'
        )

    def goal_pose_callback(self, msg):
        self.get_logger().info(
            'Received rescue-target goal from Foxglove! '
            f'[X: {msg.pose.position.x:.2f}, '
            f'Y: {msg.pose.position.y:.2f}]'
        )
        self._send_nav2_goal(msg, needs_person_search=True)

    def goal_pose_dropoff_callback(self, msg):
        self.get_logger().info(
            'Received drop-off goal from Foxglove! '
            f'[X: {msg.pose.position.x:.2f}, '
            f'Y: {msg.pose.position.y:.2f}]'
        )
        self._send_nav2_goal(msg, needs_person_search=False)

    def _send_nav2_goal(self, msg, needs_person_search: bool):
        if not self._goal_is_valid(msg):
            return

        # Wait for Action Server to be ready
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(
                'Nav2 NavigateToPose action server not available!'
            )
            return

        self._needs_person_search = needs_person_search
        # 목표를 보내는 순간부터 수동 명령을 차단한다.
        self._publish_autonomy_active(True)

        # Prepare Action Goal
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg

        # Send Action Goal
        self.get_logger().info('Sending goal to Nav2...')
        self.send_goal_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Nav2 rejected the goal!')
            self._publish_autonomy_active(False)
            return

        self.get_logger().info('Nav2 accepted the goal. Navigating...')
        self._publish_autonomy_active(True)
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        now_sec = self.get_clock().now().nanoseconds / 1_000_000_000.0
        if (
            self._last_feedback_log_sec is None
            or now_sec - self._last_feedback_log_sec >= 1.0
        ):
            self._last_feedback_log_sec = now_sec
            self.get_logger().info(
                f'Nav2 distance remaining: {feedback.distance_remaining:.2f} m'
            )

    def get_result_callback(self, future):
        status = future.result().status
        self.get_logger().info(f'Navigation finished with status: {status}')

        if status == 4:  # GoalStatus.STATUS_SUCCEEDED
            if self._needs_person_search:
                # 구조 대상 목적지 도착. 자율주행 모드는 유지한 채 사람 접근/주차
                # 단계로 넘긴다. autonomy_active를 여기서 끄지 않는다 —
                # person_park_node가 주차 성공/실패를 판단한 뒤에 끈다.
                self.get_logger().info(
                    'Arrived at destination. '
                    'Handing off to person_park_node...'
                )
                self._publish_person_park_trigger()
            else:
                # 단순 이동 목적지(드롭오프) 도착. 사람 탐색 없이 바로 자율주행
                # 시퀀스를 종료하고 원격조종으로 넘긴다.
                self.get_logger().info(
                    'Arrived at drop-off point. Ending autonomy sequence.'
                )
                self._publish_autonomy_active(False)
        else:
            # Nav2 자체가 실패/취소된 경우에는 자율주행 시퀀스를 바로 중단하고
            # 원격조종 가능 상태로 되돌린다.
            self._publish_autonomy_active(False)

    def _publish_person_park_trigger(self) -> None:
        msg = Bool()
        msg.data = True
        self.person_park_trigger_pub.publish(msg)

    def _publish_autonomy_active(self, active: bool) -> None:
        msg = Bool()
        msg.data = active
        self.autonomy_active_pub.publish(msg)

    def _goal_is_valid(self, msg: PoseStamped) -> bool:
        if msg.header.frame_id != 'map':
            self.get_logger().error(
                f'Rejecting goal frame {msg.header.frame_id!r}; '
                'expected "map".'
            )
            return False

        values = (
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error(
                'Rejecting goal containing a non-finite value.'
            )
            return False

        q = msg.pose.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if norm < 1e-6:
            self.get_logger().error('Rejecting goal with a zero quaternion.')
            return False

        q.x /= norm
        q.y /= norm
        q.z /= norm
        q.w /= norm
        self.get_logger().info(
            f'Validated map goal: X={msg.pose.position.x:.2f}, '
            f'Y={msg.pose.position.y:.2f}'
        )
        return True


def main(args=None):
    rclpy.init(args=args)
    node = GpsWaypointCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
