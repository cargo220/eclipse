"""Height actuator tick table helpers for the TARS prototype."""

HEIGHT_POSITION_TABLE = (
    (20.0, 883, 2824),
    (25.0, 944, 2810),
    (30.0, 1019, 2788),
    (35.0, 1129, 2771),
    (40.0, 1207, 2750),
    (45.0, 1325, 2722),
    (50.0, 1465, 2696),
)

HEIGHT_MIN_DOWN_MM = HEIGHT_POSITION_TABLE[0][0]
HEIGHT_MAX_DOWN_MM = HEIGHT_POSITION_TABLE[-1][0]
HEIGHT_INITIAL_DOWN_MM = 45.0


def clamp_height_down_mm(down_mm):
    """Clamp a requested wheel-axis down distance into the calibrated range."""
    down_mm = float(down_mm)
    return max(HEIGHT_MIN_DOWN_MM, min(down_mm, HEIGHT_MAX_DOWN_MM))


def height_ticks_for_down_mm(down_mm):
    """Return front and rear Dynamixel target ticks for a down distance."""
    down_mm = clamp_height_down_mm(down_mm)

    for index in range(len(HEIGHT_POSITION_TABLE) - 1):
        low_down, low_front, low_rear = HEIGHT_POSITION_TABLE[index]
        high_down, high_front, high_rear = HEIGHT_POSITION_TABLE[index + 1]
        if low_down <= down_mm <= high_down:
            ratio = (down_mm - low_down) / (high_down - low_down)
            front_pos = low_front + ratio * (high_front - low_front)
            rear_pos = low_rear + ratio * (high_rear - low_rear)
            return int(round(front_pos)), int(round(rear_pos))

    _, front_pos, rear_pos = HEIGHT_POSITION_TABLE[-1]
    return int(front_pos), int(rear_pos)
