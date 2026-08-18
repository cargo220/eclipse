from eclipse_pkg.height_ai_arbitration import (
    APPLIED_FULL_STEP,
    APPLIED_RATE_LIMITED,
    HELD_MANUAL_PRIORITY,
    HELD_STALE_PROPOSAL,
    HELD_WITHIN_DEADBAND,
    arbitrate_height_ai_command,
)
from eclipse_pkg.height_table import HEIGHT_MAX_DOWN_MM, HEIGHT_MIN_DOWN_MM

MANUAL = "MANUAL_HEIGHT"
OTHER = "FIXED_45MM"


def test_manual_state_always_wins_regardless_of_proposal():
    result = arbitrate_height_ai_command(
        current_down_mm=30.0,
        height_state=MANUAL,
        manual_state=MANUAL,
        proposal_down_mm=45.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert not result.apply
    assert result.target_down_mm == 30.0
    assert result.reason == HELD_MANUAL_PRIORITY


def test_missing_proposal_is_held_stale():
    result = arbitrate_height_ai_command(
        current_down_mm=30.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=None,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert not result.apply
    assert result.reason == HELD_STALE_PROPOSAL


def test_non_fresh_proposal_is_held_stale():
    result = arbitrate_height_ai_command(
        current_down_mm=30.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=45.0,
        proposal_fresh=False,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert not result.apply
    assert result.reason == HELD_STALE_PROPOSAL


def test_proposal_within_deadband_is_held():
    result = arbitrate_height_ai_command(
        current_down_mm=30.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=30.3,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert not result.apply
    assert result.reason == HELD_WITHIN_DEADBAND
    assert result.target_down_mm == 30.0


def test_large_delta_is_rate_limited_toward_proposal():
    # max_step = 5.0 mm/s * 0.5 s = 2.5 mm; requested delta is 15 mm.
    result = arbitrate_height_ai_command(
        current_down_mm=30.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=45.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert result.apply
    assert result.reason == APPLIED_RATE_LIMITED
    assert result.target_down_mm == 32.5


def test_large_negative_delta_is_rate_limited_toward_proposal():
    result = arbitrate_height_ai_command(
        current_down_mm=45.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=20.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert result.apply
    assert result.reason == APPLIED_RATE_LIMITED
    assert result.target_down_mm == 42.5


def test_small_delta_within_rate_limit_applies_full_step():
    result = arbitrate_height_ai_command(
        current_down_mm=30.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=32.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert result.apply
    assert result.reason == APPLIED_FULL_STEP
    assert result.target_down_mm == 32.0


def test_proposal_above_table_max_is_clamped_before_rate_limiting():
    result = arbitrate_height_ai_command(
        current_down_mm=HEIGHT_MAX_DOWN_MM,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=999.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    # clamped proposal == current (both at table max) -> deadband hold, not
    # a runaway step toward the unclamped 999.0 value.
    assert not result.apply
    assert result.reason == HELD_WITHIN_DEADBAND


def test_proposal_below_table_min_is_clamped_before_rate_limiting():
    result = arbitrate_height_ai_command(
        current_down_mm=HEIGHT_MIN_DOWN_MM,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=-999.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    assert not result.apply
    assert result.reason == HELD_WITHIN_DEADBAND


def test_second_clamp_defends_against_out_of_range_current_state():
    # current_down_mm below the table min should never happen in practice
    # (write_height_down_mm always clamps on write), but the second clamp
    # after the rate-limited step exists so a corrupted/out-of-range current
    # state can't be pushed further out of range through this function.
    result = arbitrate_height_ai_command(
        current_down_mm=15.0,
        height_state=OTHER,
        manual_state=MANUAL,
        proposal_down_mm=25.0,
        proposal_fresh=True,
        dt_sec=0.5,
        max_rate_mm_per_s=5.0,
        deadband_mm=0.5,
    )
    # unclamped step would be 15.0 + 2.5 = 17.5, still below the table min.
    assert result.apply
    assert result.reason == APPLIED_RATE_LIMITED
    assert result.target_down_mm == HEIGHT_MIN_DOWN_MM
