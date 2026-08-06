import math

from eclipse_pkg.eclipse_test_config import GPS_POSE_COVARIANCE_FLOOR


def apply_pose_covariance_floor(covariance, floor):
    corrected = list(covariance)
    corrected[0] = max(float(corrected[0]), floor)
    corrected[7] = max(float(corrected[7]), floor)
    return corrected


def import_ros_dependencies():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    return rclpy, Odometry, Node


try:
    rclpy, Odometry, RosNode = import_ros_dependencies()
except ModuleNotFoundError:
    rclpy = None
    Odometry = None
    RosNode = object


class GpsPoseCovarianceOdom(RosNode):
    def __init__(self):
        if rclpy is None or Odometry is None:
            raise RuntimeError("ROS2 Python modules are required to run this node")

        super().__init__("gps_pose_covariance_odom")

        self.declare_parameter("input_topic", "/odometry/gps_raw")
        self.declare_parameter("output_topic", "/odometry/gps")
        self.declare_parameter("pose_covariance_floor", GPS_POSE_COVARIANCE_FLOOR)

        self.pose_covariance_floor = float(
            self.get_parameter("pose_covariance_floor").value
        )
        if (
            not math.isfinite(self.pose_covariance_floor)
            or self.pose_covariance_floor < 0.0
        ):
            raise ValueError("pose_covariance_floor must be a finite non-negative value")

        self.odom_pub = self.create_publisher(
            Odometry,
            self.get_parameter("output_topic").value,
            10,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter("input_topic").value,
            self.odom_callback,
            10,
        )

    def odom_callback(self, msg):
        msg.pose.covariance = apply_pose_covariance_floor(
            msg.pose.covariance,
            self.pose_covariance_floor,
        )
        self.odom_pub.publish(msg)


def main(args=None):
    rclpy, _, _ = import_ros_dependencies()
    rclpy.init(args=args)
    node = GpsPoseCovarianceOdom()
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
