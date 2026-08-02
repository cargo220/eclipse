#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose

class GpsWaypointCommander(Node):
    def __init__(self):
        super().__init__('gps_waypoint_commander')

        # QoS Profile matching Foxglove's default /goal_pose (Reliable, Volatile, Depth 10)
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Subscriber for Foxglove's 3D panel click
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_pose_callback,
            qos_profile
        )

        # Action Client for Nav2 NavigateToPose
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('GPS Waypoint Commander initialized. Waiting for /goal_pose from Foxglove...')

    def goal_pose_callback(self, msg):
        self.get_logger().info(f'Received new goal from Foxglove! [X: {msg.pose.position.x:.2f}, Y: {msg.pose.position.y:.2f}]')
        
        # Wait for Action Server to be ready
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 NavigateToPose action server not available!')
            return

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
            return

        self.get_logger().info('Nav2 accepted the goal. Navigating...')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        # Optional: Print distance remaining
        feedback = feedback_msg.feedback
        # self.get_logger().info(f'Distance remaining: {feedback.distance_remaining:.2f} m')
        pass

    def get_result_callback(self, future):
        result = future.result().result
        status = future.result().status
        self.get_logger().info(f'Navigation finished with status: {status}')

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
