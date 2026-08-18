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


def height_down_mm_for_ticks(front_pos, rear_pos):
    """Invert measured front/rear servo ticks back to a down distance (mm).

    각 축의 테이블 컬럼을 선형 보간해 mm로 역변환한 뒤 두 값의 평균을 반환한다.
    높이 FSM이 서보 실측 위치로 기준선(base_down_mm)을 갱신할 때 사용한다.
    테이블 범위를 벗어난 틱은 양 끝 mm 값으로 클램프된다.
    """
    front_axis = tuple((row[0], row[1]) for row in HEIGHT_POSITION_TABLE)
    rear_axis = tuple((row[0], row[2]) for row in HEIGHT_POSITION_TABLE)
    front_mm = _down_mm_for_axis(float(front_pos), front_axis)
    rear_mm = _down_mm_for_axis(float(rear_pos), rear_axis)
    return (front_mm + rear_mm) / 2.0


def _down_mm_for_axis(pos, axis):
    """Convert one servo axis tick to mm by interpolating (down_mm, ticks) rows.

    ``axis``는 down_mm 오름차순으로 정렬된 (down_mm, ticks) 튜플이다.
    ticks는 축에 따라 증가(전륜) 또는 감소(후륜)할 수 있으므로
    부호에 관계없이 구간 포함 여부로 보간한다.
    """
    lower_mm, lower_ticks = axis[0]
    upper_mm, upper_ticks = axis[-1]
    if lower_ticks <= upper_ticks:
        if pos <= lower_ticks:
            return lower_mm
        if pos >= upper_ticks:
            return upper_mm
    else:
        if pos >= lower_ticks:
            return lower_mm
        if pos <= upper_ticks:
            return upper_mm

    for index in range(len(axis) - 1):
        low_down, low_ticks = axis[index]
        high_down, high_ticks = axis[index + 1]
        low_bound = min(low_ticks, high_ticks)
        high_bound = max(low_ticks, high_ticks)
        if low_bound <= pos <= high_bound:
            span = high_ticks - low_ticks
            if span == 0:
                return (low_down + high_down) / 2.0
            ratio = (pos - low_ticks) / span
            return low_down + ratio * (high_down - low_down)

    # 구간 밖(부동소수 경계) 안전 폴백
    return clamp_height_down_mm(lower_mm if pos < min(lower_ticks, upper_ticks) else upper_mm)
