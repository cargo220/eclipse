from eclipse_pkg.height_recovery_fsm import (
    recovery_candidate_down_mms,
    select_recovery_candidate,
)


def test_recovery_candidates_from_low_base():
    assert recovery_candidate_down_mms(20.0, 50.0, 5.0, 2) == (25.0, 30.0)
    assert recovery_candidate_down_mms(40.0, 50.0, 5.0, 2) == (45.0, 50.0)


def test_recovery_candidates_near_upper_boundary():
    assert recovery_candidate_down_mms(45.0, 50.0, 5.0, 2) == (40.0, 50.0)
    assert recovery_candidate_down_mms(50.0, 50.0, 5.0, 2) == (45.0,)


def test_select_recovery_candidate_uses_ekf_first():
    result = select_recovery_candidate(
        candidates=[
            (25.0, 0.90, 0.10),
            (30.0, 0.70, 0.15),
        ],
        base_down_mm=20.0,
        degraded_ekf_speed=0.08,
        ekf_tie_delta=0.01,
        traction_tie_delta=0.03,
    )
    assert not result.invalid
    assert result.selected_down_mm == 30.0
    assert result.selected_score == 0.70
    assert result.selected_ekf_speed == 0.15
    assert result.result == "improved"


def test_select_recovery_candidate_uses_traction_then_shallow_tie_break():
    result = select_recovery_candidate(
        candidates=[
            (25.0, 0.80, 0.150),
            (30.0, 0.82, 0.155),
            (35.0, 0.50, 0.156),
        ],
        base_down_mm=20.0,
        degraded_ekf_speed=0.16,
        ekf_tie_delta=0.01,
        traction_tie_delta=0.03,
    )
    assert not result.invalid
    assert result.selected_down_mm == 25.0
    assert result.result == "not_improved"


def test_select_recovery_candidate_invalid_zero_ekf_returns_first_measured():
    result = select_recovery_candidate(
        candidates=[
            (20.0, 0.40, 0.0),
            (25.0, 0.60, 0.0),
            (30.0, 0.70, 0.0),
        ],
        base_down_mm=20.0,
        degraded_ekf_speed=0.0,
        ekf_tie_delta=0.01,
        traction_tie_delta=0.03,
    )
    assert result.invalid
    assert result.selected_down_mm == 25.0
    assert result.selected_score == 0.0
    assert result.selected_ekf_speed == 0.0
