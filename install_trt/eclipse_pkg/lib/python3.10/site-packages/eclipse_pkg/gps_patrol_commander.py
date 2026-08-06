#!/usr/bin/env python3

import json
import math
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String, ColorRGBA
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker, MarkerArray


class GpsPatrolCommander(Node):
    """Dual-mode Nav2 Commander: Single Goal Pose or Waypoint Patrol Loop."""

    def __init__(self) -> None:
        super().__init__('gps_patrol_commander')

        # Parameters
        self.declare_parameter('dwell_time_sec', 3.0)
        self.declare_parameter('loop_patrol', True)
        self.declare_parameter('auto_start_patrol', False)
        self.declare_parameter('frame_id', 'map')

        self.dwell_time_sec = float(self.get_parameter('dwell_time_sec').value)
        self.loop_patrol = bool(self.get_parameter('loop_patrol').value)
        self.auto_start = bool(self.get_parameter('auto_start_patrol').value)
        self.frame_id = str(self.get_parameter('frame_id').value)

        # QoS Profiles
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Subscriptions
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self._goal_pose_callback, qos_reliable
        )
        self.add_wp_sub = self.create_subscription(
            PoseStamped, '/patrol/add_waypoint', self._add_wp_callback, qos_reliable
        )
        self.control_sub = self.create_subscription(
            String, '/patrol/control', self._control_callback, qos_reliable
        )

        # Publishers
        self.status_pub = self.create_publisher(String, '/patrol/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/patrol/markers', 10)

        # Action Client for Nav2
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # State Variables
        self.mode = 'single'  # 'single' or 'patrol'
        self.patrol_state = 'IDLE'  # 'IDLE', 'NAVIGATING', 'DWELLING', 'PAUSED'
        self.waypoints: List[PoseStamped] = []
        self.current_wp_idx = 0
        self.dwell_timer = None
        self.active_goal_handle = None
        self.navigating_future = None

        # Timer for periodic status & marker publishing
        self.create_timer(1.0, self._publish_status_and_markers)

        self.get_logger().info(
            f'GPS Patrol Commander initialized. Dwell: {self.dwell_time_sec}s, Loop: {self.loop_patrol}'
        )

    # -------------------------------------------------------------------------
    # Callbacks
    # -------------------------------------------------------------------------

    def _goal_pose_callback(self, msg: PoseStamped) -> None:
        """Handle incoming /goal_pose from Foxglove or manual command."""
        if self.mode == 'single':
            self.get_logger().info(
                f'[Single Mode] Received goal: X={msg.pose.position.x:.2f}, Y={msg.pose.position.y:.2f}'
            )
            self._send_nav2_goal(msg)
        else: # Patrol Mode: append waypoint to list
            self.waypoints.append(msg)
            idx = len(self.waypoints) - 1
            self.get_logger().info(
                f'[Patrol Mode] Waypoint #{idx+1} added: X={msg.pose.position.x:.2f}, Y={msg.pose.position.y:.2f}'
            )
            if self.auto_start and self.patrol_state == 'IDLE' and len(self.waypoints) == 1:
                self._start_patrol()

    def _add_wp_callback(self, msg: PoseStamped) -> None:
        """Explicitly add a waypoint to patrol list."""
        self.waypoints.append(msg)
        idx = len(self.waypoints) - 1
        self.get_logger().info(
            f'Explicit Waypoint #{idx+1} added: X={msg.pose.position.x:.2f}, Y={msg.pose.position.y:.2f}'
        )

    def _control_callback(self, msg: String) -> None:
        """Handle control commands: start, pause, resume, clear, next, mode:single, mode:patrol."""
        cmd = msg.data.strip().lower()
        self.get_logger().info(f'Control command received: "{cmd}"')

        if cmd == 'start':
            self.mode = 'patrol'
            self._start_patrol()
        elif cmd == 'pause':
            self._pause_patrol()
        elif cmd == 'resume':
            self._resume_patrol()
        elif cmd == 'clear':
            self._clear_patrol()
        elif cmd == 'next':
            self._skip_to_next_waypoint()
        elif cmd in ('mode:single', 'single'):
            self.mode = 'single'
            self._clear_patrol()
            self.get_logger().info('Switched to Single Goal Mode.')
        elif cmd in ('mode:patrol', 'patrol'):
            self.mode = 'patrol'
            self.get_logger().info('Switched to Patrol Mode. Add waypoints via /goal_pose or /patrol/add_waypoint')
        else:
            self.get_logger().warning(f'Unknown control command: "{cmd}"')

    # -------------------------------------------------------------------------
    # Patrol State Machine Actions
    # -------------------------------------------------------------------------

    def _start_patrol(self) -> None:
        if not self.waypoints:
            self.get_logger().warn('Cannot start patrol: Waypoint list is empty!')
            return
        self.mode = 'patrol'
        self.current_wp_idx = 0
        self.patrol_state = 'NAVIGATING'
        self.get_logger().info(f'Starting Patrol with {len(self.waypoints)} waypoints...')
        self._navigate_to_current_waypoint()

    def _pause_patrol(self) -> None:
        if self.patrol_state == 'NAVIGATING' and self.active_goal_handle:
            self.active_goal_handle.cancel_goal_async()
            self.get_logger().info('Patrol paused: Nav2 goal canceled.')
        if self.dwell_timer:
            self.dwell_timer.cancel()
            self.dwell_timer = None
        self.patrol_state = 'PAUSED'

    def _resume_patrol(self) -> None:
        if self.patrol_state == 'PAUSED' and self.waypoints:
            self.patrol_state = 'NAVIGATING'
            self.get_logger().info(f'Resuming patrol from waypoint #{self.current_wp_idx + 1}...')
            self._navigate_to_current_waypoint()

    def _clear_patrol(self) -> None:
        if self.active_goal_handle:
            self.active_goal_handle.cancel_goal_async()
        if self.dwell_timer:
            self.dwell_timer.cancel()
            self.dwell_timer = None
        self.waypoints.clear()
        self.current_wp_idx = 0
        self.patrol_state = 'IDLE'
        self.get_logger().info('Patrol list cleared.')

    def _skip_to_next_waypoint(self) -> None:
        if not self.waypoints:
            return
        if self.active_goal_handle:
            self.active_goal_handle.cancel_goal_async()
        if self.dwell_timer:
            self.dwell_timer.cancel()
            self.dwell_timer = None

        self.current_wp_idx = (self.current_wp_idx + 1) % len(self.waypoints)
        self.patrol_state = 'NAVIGATING'
        self.get_logger().info(f'Skipping to next waypoint #{self.current_wp_idx + 1}...')
        self._navigate_to_current_waypoint()

    def _navigate_to_current_waypoint(self) -> None:
        if not self.waypoints or self.current_wp_idx >= len(self.waypoints):
            self.patrol_state = 'IDLE'
            return

        target_pose = self.waypoints[self.current_wp_idx]
        self.get_logger().info(
            f'[Patrol {self.current_wp_idx + 1}/{len(self.waypoints)}] Navigating to X={target_pose.pose.position.x:.2f}, Y={target_pose.pose.position.y:.2f}'
        )
        self._send_nav2_goal(target_pose)

    # -------------------------------------------------------------------------
    # Nav2 Action Handling
    # -------------------------------------------------------------------------

    def _send_nav2_goal(self, pose_msg: PoseStamped) -> None:
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 NavigateToPose action server not available!')
            if self.mode == 'patrol':
                self.patrol_state = 'PAUSED'
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_msg

        self.send_goal_future = self.nav_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback
        )
        self.send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Nav2 rejected the goal!')
            if self.mode == 'patrol':
                # Retry next waypoint or pause
                self.get_logger().warn('Skipping rejected patrol waypoint...')
                self._skip_to_next_waypoint()
            return

        self.active_goal_handle = goal_handle
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self._get_result_callback)

    def _feedback_callback(self, feedback_msg) -> None:
        pass

    def _get_result_callback(self, future) -> None:
        status = future.result().status
        self.active_goal_handle = None
        self.get_logger().info(f'Nav2 goal finished with status: {status}')

        if self.mode == 'patrol' and self.patrol_state == 'NAVIGATING':
            if status == 4:  # STATUS_SUCCEEDED
                self.get_logger().info(
                    f'Reached Waypoint #{self.current_wp_idx + 1}! Dwelling for {self.dwell_time_sec}s...'
                )
                self.patrol_state = 'DWELLING'
                self.dwell_timer = self.create_timer(self.dwell_time_sec, self._on_dwell_finished)
            else:
                self.get_logger().warn(f'Waypoint #{self.current_wp_idx + 1} failed or canceled (status {status}). Moving to next...')
                self._advance_patrol_idx()
                self._navigate_to_current_waypoint()

    def _on_dwell_finished(self) -> None:
        if self.dwell_timer:
            self.dwell_timer.cancel()
            self.dwell_timer = None

        if self.patrol_state == 'DWELLING':
            self._advance_patrol_idx()
            if self.patrol_state != 'IDLE':
                self.patrol_state = 'NAVIGATING'
                self._navigate_to_current_waypoint()

    def _advance_patrol_idx(self) -> None:
        if not self.waypoints:
            self.patrol_state = 'IDLE'
            return

        self.current_wp_idx += 1
        if self.current_wp_idx >= len(self.waypoints):
            if self.loop_patrol:
                self.current_wp_idx = 0
                self.get_logger().info('Looping patrol back to Waypoint #1...')
            else:
                self.get_logger().info('Patrol completed (loop_patrol=False).')
                self.patrol_state = 'IDLE'

    # -------------------------------------------------------------------------
    # Status & Marker Visualization
    # -------------------------------------------------------------------------

    def _publish_status_and_markers(self) -> None:
        # 1. Publish JSON Status
        status_dict = {
            'mode': self.mode,
            'state': self.patrol_state,
            'current_idx': self.current_wp_idx if self.waypoints else -1,
            'total_waypoints': len(self.waypoints),
            'dwell_time_sec': self.dwell_time_sec,
            'loop_patrol': self.loop_patrol,
        }
        msg = String()
        msg.data = json.dumps(status_dict)
        self.status_pub.publish(msg)

        # 2. Publish MarkerArray for Foxglove / Rviz
        marker_array = MarkerArray()

        # Delete previous markers
        del_marker = Marker()
        del_marker.action = Marker.DELETEALL
        marker_array.markers.append(del_marker)

        if not self.waypoints:
            self.marker_pub.publish(marker_array)
            return

        # Waypoint Spheres & Path Lines
        for i, wp in enumerate(self.waypoints):
            m = Marker()
            m.header.frame_id = wp.header.frame_id or self.frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'patrol_waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = wp.pose
            m.scale.x = 0.5
            m.scale.y = 0.5
            m.scale.z = 0.5

            if i == self.current_wp_idx and self.patrol_state in ('NAVIGATING', 'DWELLING'):
                # Active target: Bright Yellow
                m.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.9)
            else:
                # Inactive waypoints: Cyan/Blue
                m.color = ColorRGBA(r=0.0, g=0.7, b=1.0, a=0.7)

            marker_array.markers.append(m)

        # Line Strip for Path Connections
        if len(self.waypoints) >= 2:
            line_m = Marker()
            line_m.header.frame_id = self.waypoints[0].header.frame_id or self.frame_id
            line_m.header.stamp = self.get_clock().now().to_msg()
            line_m.ns = 'patrol_path'
            line_m.id = 9999
            line_m.type = Marker.LINE_STRIP
            line_m.action = Marker.ADD
            line_m.scale.x = 0.08  # Line width
            line_m.color = ColorRGBA(r=0.2, g=1.0, b=0.2, a=0.8)  # Green path

            for wp in self.waypoints:
                line_m.points.append(wp.pose.position)

            if self.loop_patrol:
                # Close the loop
                line_m.points.append(self.waypoints[0].pose.position)

            marker_array.markers.append(line_m)

        self.marker_pub.publish(marker_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsPatrolCommander()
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
