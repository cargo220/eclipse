from eclipse_pkg.height_table import (
    HEIGHT_INITIAL_DOWN_MM,
    HEIGHT_MAX_DOWN_MM,
    HEIGHT_MIN_DOWN_MM,
    clamp_height_down_mm,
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
