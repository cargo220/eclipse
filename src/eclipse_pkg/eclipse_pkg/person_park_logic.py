"""Person-search yaw tracking and position-filter helpers."""

from dataclasses import dataclass
import math


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def normalize_angle(angle: float) -> float:
    """Normalize an angle to the [-pi, pi] interval."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class SearchSweepTracker:
    """Measure one counter-clockwise and one clockwise yaw lap."""

    directions: tuple[int, int] = (1, -1)
    direction_index: int = 0
    accumulated_rad: float = 0.0
    last_yaw: float | None = None

    @property
    def direction(self) -> int:
        if self.complete:
            return 0
        return self.directions[self.direction_index]

    @property
    def complete(self) -> bool:
        return self.direction_index >= len(self.directions)

    def reset(self, current_yaw: float) -> None:
        self.direction_index = 0
        self.accumulated_rad = 0.0
        self.last_yaw = current_yaw

    def update(self, current_yaw: float) -> bool:
        """Update progress and return True when the current lap completes."""
        if self.complete:
            return False
        if self.last_yaw is None:
            self.last_yaw = current_yaw
            return False

        yaw_delta = normalize_angle(current_yaw - self.last_yaw)
        self.last_yaw = current_yaw
        self.accumulated_rad += max(0.0, self.direction * yaw_delta)
        if self.accumulated_rad < 2.0 * math.pi:
            return False

        self.direction_index += 1
        self.accumulated_rad = 0.0
        return True


def filter_point(
    previous: tuple[float, float] | None,
    measured: tuple[float, float],
    alpha: float,
    max_jump_m: float,
) -> tuple[tuple[float, float], bool]:
    """Reject a large jump, then apply an exponential moving average."""
    if previous is None:
        return measured, True

    jump_distance = math.hypot(
        measured[0] - previous[0],
        measured[1] - previous[1],
    )
    if jump_distance > max_jump_m:
        return previous, False

    alpha = clamp(alpha, 0.0, 1.0)
    filtered = (
        previous[0] + alpha * (measured[0] - previous[0]),
        previous[1] + alpha * (measured[1] - previous[1]),
    )
    return filtered, True


def approach_speed(
    error_m: float,
    kp: float,
    minimum: float,
    maximum: float,
) -> float:
    """Return a bounded nonzero speed magnitude while error remains."""
    if error_m <= 0.0:
        return 0.0
    return clamp(kp * error_m, minimum, maximum)


def point_in_odom(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    forward: float,
    left: float,
) -> tuple[float, float]:
    """Transform a planar base-frame point into odom coordinates."""
    return (
        robot_x + math.cos(robot_yaw) * forward - math.sin(robot_yaw) * left,
        robot_y + math.sin(robot_yaw) * forward + math.cos(robot_yaw) * left,
    )


def target_from_robot(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    target_x: float,
    target_y: float,
) -> tuple[float, float, float]:
    """Return target forward, left, and radial distance in the robot frame."""
    dx = target_x - robot_x
    dy = target_y - robot_y
    forward = math.cos(robot_yaw) * dx + math.sin(robot_yaw) * dy
    left = -math.sin(robot_yaw) * dx + math.cos(robot_yaw) * dy
    return forward, left, math.hypot(dx, dy)
