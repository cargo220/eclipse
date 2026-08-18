import pytest

from eclipse_pkg.height_table import (
    HEIGHT_INITIAL_DOWN_MM,
    HEIGHT_MAX_DOWN_MM,
    HEIGHT_MIN_DOWN_MM,
    clamp_height_down_mm,
    height_down_mm_for_ticks,
    height_ticks_for_down_mm,
)


def test_height_range_constants():
    assert HEIGHT_MIN_DOWN_MM == 20.0
    assert HEIGHT_MAX_DOWN_MM == 50.0
    assert HEIGHT_INITIAL_DOWN_MM == 45.0


def test_clamp_height_down_mm():
    assert clamp_height_down_mm(10.0) == 20.0
    assert clamp_height_down_mm(35.0) == 35.0
    assert clamp_height_down_mm(80.0) == 50.0


def test_height_ticks_for_exact_table_values():
    assert height_ticks_for_down_mm(20.0) == (883, 2824)
    assert height_ticks_for_down_mm(25.0) == (944, 2810)
    assert height_ticks_for_down_mm(50.0) == (1465, 2696)


def test_height_ticks_for_interpolated_value():
    assert height_ticks_for_down_mm(22.5) == (914, 2817)
    assert height_ticks_for_down_mm(47.5) == (1395, 2709)


def test_height_ticks_clamp_out_of_range_values():
    assert height_ticks_for_down_mm(0.0) == height_ticks_for_down_mm(20.0)
    assert height_ticks_for_down_mm(100.0) == height_ticks_for_down_mm(50.0)


def test_inverse_ticks_to_mm_roundtrip_at_table_points():
    """테이블 정점과 보간점에서 정변환→역변환 왕복이 0.5mm 이내로 닫힌다.

    역변환은 서보 실측 틱으로 기준선(base_down_mm)을 복원하는 경로라
    왕복 오차가 테이블 간격(5mm)보다 훨씬 작아야 한다.
    """
    for down_mm in (20.0, 22.5, 25.0, 31.3, 40.0, 45.0, 47.5, 50.0):
        front, rear = height_ticks_for_down_mm(down_mm)
        recovered = height_down_mm_for_ticks(front, rear)
        assert recovered == pytest.approx(down_mm, abs=0.5)


def test_inverse_ticks_to_mm_clamps_out_of_range():
    below_front, below_rear = height_ticks_for_down_mm(20.0)
    above_front, above_rear = height_ticks_for_down_mm(50.0)
    # 테이블 양끝을 벗어난 틱은 범위 끝값으로 클램프
    assert height_down_mm_for_ticks(below_front - 50, below_rear + 50) == pytest.approx(
        20.0, abs=0.5
    )
    assert height_down_mm_for_ticks(above_front + 50, above_rear - 50) == pytest.approx(
        50.0, abs=0.5
    )
