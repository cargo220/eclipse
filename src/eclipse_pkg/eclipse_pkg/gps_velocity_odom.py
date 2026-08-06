import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GpsVelocityOdom(Node):
    def __init__(self):
        super().__init__("gps_velocity_odom")

        self.declare_parameter("gps_velocity_topic", "/gps/vel")
        self.declare_parameter("gps_fix_topic", "/gps/fix")
        self.declare_parameter("wheel_odom_topic", "/odom")
        self.declare_parameter("output_topic", "/odometry/gps_velocity")
        self.declare_parameter("output_frame", "odom")
        self.declare_parameter("child_frame", "base_link")
        self.declare_parameter("require_valid_fix", True)
        self.declare_parameter("fix_timeout", 1.0)
        self.declare_parameter("wheel_odom_timeout", 1.0)
        self.declare_parameter("min_wheel_speed_for_sign", 0.02)
        self.declare_parameter("stationary_speed_threshold", 0.02)
        self.declare_parameter("speed_variance", 0.004)
        self.declare_parameter("lateral_velocity_variance", 10.0)
        self.declare_parameter("angular_velocity_variance", 10.0)

        self.output_frame = self.get_parameter("output_frame").value
        self.child_frame = self.get_parameter("child_frame").value
        self.require_valid_fix = bool(self.get_parameter("require_valid_fix").value)
        self.fix_timeout = float(self.get_parameter("fix_timeout").value)
        self.wheel_odom_timeout = float(self.get_parameter("wheel_odom_timeout").value)
        self.min_wheel_speed_for_sign = float(
            self.get_parameter("min_wheel_speed_for_sign").value
        )
        self.stationary_speed_threshold = float(
            self.get_parameter("stationary_speed_threshold").value
        )
        self.speed_variance = float(self.get_parameter("speed_variance").value)
        self.lateral_velocity_variance = float(
            self.get_parameter("lateral_velocity_variance").value
        )
        self.angular_velocity_variance = float(
            self.get_parameter("angular_velocity_variance").value
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.last_fix_time = None
        self.last_fix_status = NavSatStatus.STATUS_NO_FIX
        self.last_wheel_odom_time = None
        self.last_wheel_vx = 0.0
        self.logged_waiting_for_fix = False
        self.logged_waiting_for_wheel_sign = False

        self.create_subscription(
            NavSatFix,
            self.get_parameter("gps_fix_topic").value,
            self.gps_fix_callback,
            qos,
        )
        self.create_subscription(
            TwistStamped,
            self.get_parameter("gps_velocity_topic").value,
            self.gps_velocity_callback,
            qos,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter("wheel_odom_topic").value,
            self.wheel_odom_callback,
            10,
        )
        self.odom_pub = self.create_publisher(
            Odometry,
            self.get_parameter("output_topic").value,
            10,
        )

    def gps_fix_callback(self, msg):
        self.last_fix_time = self.get_clock().now()
        self.last_fix_status = msg.status.status

    def wheel_odom_callback(self, msg):
        self.last_wheel_odom_time = self.get_clock().now()
        self.last_wheel_vx = msg.twist.twist.linear.x

    def gps_velocity_callback(self, msg):
        if self.require_valid_fix and not self.has_valid_fix():
            if not self.logged_waiting_for_fix:
                self.get_logger().warn("Waiting for valid GPS fix before publishing GPS velocity odom.")
                self.logged_waiting_for_fix = True
            return
        self.logged_waiting_for_fix = False

        gps_speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        if not math.isfinite(gps_speed):
            return

        if gps_speed < self.stationary_speed_threshold:
            signed_speed = 0.0
        else:
            wheel_sign = self.get_wheel_sign()
            if wheel_sign == 0:
                if not self.logged_waiting_for_wheel_sign:
                    self.get_logger().warn(
                        "Waiting for wheel odom direction before publishing nonzero GPS velocity odom."
                    )
                    self.logged_waiting_for_wheel_sign = True
                return
            self.logged_waiting_for_wheel_sign = False
            signed_speed = wheel_sign * gps_speed

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.output_frame
        odom.child_frame_id = self.child_frame
        odom.pose.covariance = self.disabled_pose_covariance()
        odom.twist.twist.linear.x = signed_speed
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = 0.0
        odom.twist.covariance[0] = self.speed_variance
        odom.twist.covariance[7] = self.lateral_velocity_variance
        odom.twist.covariance[35] = self.angular_velocity_variance
        self.odom_pub.publish(odom)

    def has_valid_fix(self):
        if self.last_fix_time is None:
            return False
        age = (self.get_clock().now() - self.last_fix_time).nanoseconds / 1e9
        return age <= self.fix_timeout and self.last_fix_status >= NavSatStatus.STATUS_FIX

    def get_wheel_sign(self):
        if self.last_wheel_odom_time is None:
            return 0
        age = (self.get_clock().now() - self.last_wheel_odom_time).nanoseconds / 1e9
        if age > self.wheel_odom_timeout:
            return 0
        if abs(self.last_wheel_vx) < self.min_wheel_speed_for_sign:
            return 0
        return 1 if self.last_wheel_vx > 0.0 else -1

    def disabled_pose_covariance(self):
        covariance = [0.0] * 36
        covariance[0] = 1.0e6
        covariance[7] = 1.0e6
        covariance[14] = 1.0e6
        covariance[21] = 1.0e6
        covariance[28] = 1.0e6
        covariance[35] = 1.0e6
        return covariance


def main(args=None):
    rclpy.init(args=args)
    node = GpsVelocityOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
