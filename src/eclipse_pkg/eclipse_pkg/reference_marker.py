"""Manual reference line marker publisher for rosbag speed calibration."""

import json
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32, String


KEY_BINDINGS = {
    "1": ("0.5m", 0.5),
    "2": ("1.0m", 1.0),
    "3": ("1.5m", 1.5),
    "4": ("2.0m", 2.0),
    "5": ("2.5m", 2.5),
    "6": ("3.0m", 3.0),
    "7": ("3.5m", 3.5),
    "8": ("4.0m", 4.0),
}

EVENT_CODE_LINE_CROSS = 1
EVENT_CODE_UNDO = -1
EVENT_CODE_UNKNOWN = 0


class ReferenceMarker(Node):
    """Publish line-crossing marker events from single-key terminal input."""

    def __init__(self):
        super().__init__("reference_marker")
        self.declare_parameter("marker_topic", "/reference/marker")
        self.marker_topic = (
            self.get_parameter("marker_topic").get_parameter_value().string_value
        )
        self.declare_parameter("marker_position_topic", "/reference/marker_position_m")
        self.marker_position_topic = (
            self.get_parameter("marker_position_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter("marker_sequence_topic", "/reference/marker_sequence")
        self.marker_sequence_topic = (
            self.get_parameter("marker_sequence_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter(
            "marker_event_code_topic",
            "/reference/marker_event_code",
        )
        self.marker_event_code_topic = (
            self.get_parameter("marker_event_code_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter(
            "segment_distance_topic",
            "/reference/segment_distance_m",
        )
        self.segment_distance_topic = (
            self.get_parameter("segment_distance_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter(
            "segment_elapsed_topic",
            "/reference/segment_elapsed_sec",
        )
        self.segment_elapsed_topic = (
            self.get_parameter("segment_elapsed_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter(
            "segment_speed_topic",
            "/reference/segment_speed_mps",
        )
        self.segment_speed_topic = (
            self.get_parameter("segment_speed_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter(
            "segment_speed_valid_topic",
            "/reference/segment_speed_valid",
        )
        self.segment_speed_valid_topic = (
            self.get_parameter("segment_speed_valid_topic")
            .get_parameter_value()
            .string_value
        )
        self.declare_parameter("marker_state_publish_rate_hz", 10.0)
        self.marker_state_publish_rate_hz = (
            self.get_parameter("marker_state_publish_rate_hz")
            .get_parameter_value()
            .double_value
        )
        self.marker_pub = self.create_publisher(String, self.marker_topic, 10)
        self.marker_position_pub = self.create_publisher(
            Float32,
            self.marker_position_topic,
            10,
        )
        self.marker_sequence_pub = self.create_publisher(
            Int32,
            self.marker_sequence_topic,
            10,
        )
        self.marker_event_code_pub = self.create_publisher(
            Int32,
            self.marker_event_code_topic,
            10,
        )
        self.segment_distance_pub = self.create_publisher(
            Float32,
            self.segment_distance_topic,
            10,
        )
        self.segment_elapsed_pub = self.create_publisher(
            Float32,
            self.segment_elapsed_topic,
            10,
        )
        self.segment_speed_pub = self.create_publisher(
            Float32,
            self.segment_speed_topic,
            10,
        )
        self.segment_speed_valid_pub = self.create_publisher(
            Bool,
            self.segment_speed_valid_topic,
            10,
        )
        self.sequence = 0
        self.marker_stack = []
        self.marker_state_position_m = 0.0
        self.marker_state_sequence = 0
        self.marker_state_event_code = EVENT_CODE_UNKNOWN
        self.segment_state_distance_m = 0.0
        self.segment_state_elapsed_sec = 0.0
        self.segment_state_speed_mps = 0.0
        self.segment_state_speed_valid = False
        timer_period = 1.0 / max(1.0, self.marker_state_publish_rate_hz)
        self.create_timer(timer_period, self.publish_numeric_state)
        self.print_help()

    def print_help(self):
        print("")
        print("Reference marker keys:")
        for key, (label, _) in KEY_BINDINGS.items():
            print(f"  {key}: {label} line crossing")
        print("  u: undo last line marker")
        print("  q: quit marker terminal")
        print("")
        print(f"Publishing marker events to {self.marker_topic}")
        print(f"Publishing numeric marker position to {self.marker_position_topic}")
        print(f"Publishing numeric marker sequence to {self.marker_sequence_topic}")
        print(f"Publishing numeric marker event code to {self.marker_event_code_topic}")
        print(f"Publishing segment distance to {self.segment_distance_topic}")
        print(f"Publishing segment elapsed time to {self.segment_elapsed_topic}")
        print(f"Publishing segment speed to {self.segment_speed_topic}")
        print(f"Publishing segment speed valid flag to {self.segment_speed_valid_topic}")
        print("")

    def publish_event(self, payload):
        if "stamp_sec" not in payload or "stamp_nanosec" not in payload:
            stamp = self.get_clock().now().to_msg()
            payload["stamp_sec"] = int(stamp.sec)
            payload["stamp_nanosec"] = int(stamp.nanosec)
        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self.marker_pub.publish(msg)
        self.get_logger().info(msg.data)
        return payload

    def publish_numeric_event(self, payload):
        position_m = payload.get("position_m", payload.get("target_position_m", 0.0))
        event = payload.get("event", "")
        event_code = EVENT_CODE_UNKNOWN
        if event == "line_cross":
            event_code = EVENT_CODE_LINE_CROSS
        elif event == "undo":
            event_code = EVENT_CODE_UNDO

        self.marker_state_position_m = float(position_m)
        self.marker_state_sequence = int(payload.get("sequence", 0))
        self.marker_state_event_code = int(event_code)
        self.publish_numeric_state()

    def publish_numeric_state(self):
        position_msg = Float32()
        position_msg.data = float(self.marker_state_position_m)
        self.marker_position_pub.publish(position_msg)

        sequence_msg = Int32()
        sequence_msg.data = int(self.marker_state_sequence)
        self.marker_sequence_pub.publish(sequence_msg)

        event_msg = Int32()
        event_msg.data = int(self.marker_state_event_code)
        self.marker_event_code_pub.publish(event_msg)

        distance_msg = Float32()
        distance_msg.data = float(self.segment_state_distance_m)
        self.segment_distance_pub.publish(distance_msg)

        elapsed_msg = Float32()
        elapsed_msg.data = float(self.segment_state_elapsed_sec)
        self.segment_elapsed_pub.publish(elapsed_msg)

        speed_msg = Float32()
        speed_msg.data = float(self.segment_state_speed_mps)
        self.segment_speed_pub.publish(speed_msg)

        valid_msg = Bool()
        valid_msg.data = bool(self.segment_state_speed_valid)
        self.segment_speed_valid_pub.publish(valid_msg)

    def update_segment_state(self, position_m, event_time_sec):
        previous = self.marker_stack[-1] if self.marker_stack else None
        if previous is None:
            self.segment_state_distance_m = 0.0
            self.segment_state_elapsed_sec = 0.0
            self.segment_state_speed_mps = 0.0
            self.segment_state_speed_valid = False
            return

        previous_position_m = float(previous["position_m"])
        previous_time_sec = marker_time_sec(previous)
        elapsed_sec = event_time_sec - previous_time_sec
        distance_m = float(position_m) - previous_position_m
        self.segment_state_distance_m = distance_m
        self.segment_state_elapsed_sec = max(0.0, elapsed_sec)
        self.segment_state_speed_valid = self.segment_state_elapsed_sec > 0.0
        if self.segment_state_speed_valid:
            self.segment_state_speed_mps = (
                self.segment_state_distance_m / self.segment_state_elapsed_sec
            )
        else:
            self.segment_state_speed_mps = 0.0

    def reset_segment_state(self):
        self.segment_state_distance_m = 0.0
        self.segment_state_elapsed_sec = 0.0
        self.segment_state_speed_mps = 0.0
        self.segment_state_speed_valid = False

    def publish_line_marker(self, key):
        label, position_m = KEY_BINDINGS[key]
        self.sequence += 1
        event_time = self.get_clock().now().to_msg()
        event_time_sec = time_msg_to_sec(event_time)
        self.update_segment_state(position_m, event_time_sec)
        payload = {
            "event": "line_cross",
            "key": key,
            "label": label,
            "position_m": position_m,
            "sequence": self.sequence,
        }
        payload["stamp_sec"] = int(event_time.sec)
        payload["stamp_nanosec"] = int(event_time.nanosec)
        self.publish_event(payload)
        self.marker_stack.append(payload)
        self.publish_numeric_event(payload)

    def publish_undo(self):
        if not self.marker_stack:
            self.get_logger().warning("No marker to undo.")
            return
        target = self.marker_stack.pop()
        self.sequence += 1
        payload = {
            "event": "undo",
            "target_sequence": target["sequence"],
            "target_label": target["label"],
            "target_position_m": target["position_m"],
            "sequence": self.sequence,
        }
        self.reset_segment_state()
        self.publish_event(payload)
        self.publish_numeric_event(payload)


def time_msg_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0


def marker_time_sec(payload):
    return float(payload["stamp_sec"]) + float(payload["stamp_nanosec"]) / 1_000_000_000.0


def read_key(timeout_sec=0.1):
    ready, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    if not ready:
        return None
    return sys.stdin.read(1)


def main(args=None):
    rclpy.init(args=args)
    node = ReferenceMarker()
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = read_key()
            if key is None:
                continue
            if key in KEY_BINDINGS:
                node.publish_line_marker(key)
            elif key == "u":
                node.publish_undo()
            elif key == "q":
                break
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
