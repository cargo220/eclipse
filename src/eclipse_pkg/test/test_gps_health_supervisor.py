"""Readiness-chain reporting in gps_health_supervisor.

The chain these tests pin down is:

  bootstrap creep -> GPS displacement -> heading yaw align
    -> /heading_calibration/done -> gps_fix_gate opens -> /gps/fix_gated
    -> navsat_transform -> EKF map->odom -> map->base_link

Nav2 reports lifecycle 'active' for the whole chain regardless, which is why
this topic exists at all (see 2026-08-12 incident in tars_history.md).
"""

from eclipse_pkg.gps_health_supervisor import (
    GATED_FIX_STALE_SEC,
    evaluate_navigation_readiness,
    should_start_tide_return,
)


def test_ready_only_when_the_whole_chain_is_met():
    stage, text = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=30.0,
        gated_fix_age_sec=0.2,
        map_tf_available=True,
    )
    assert stage == 'READY'
    assert text.startswith('READY')


def test_map_tf_without_calibration_is_not_ready():
    """A resolvable map->base_link is necessary but NOT sufficient.

    Regression test for live behaviour observed 2026-08-12: ekf_filter_node
    runs with world_frame: map and publishes map->odom regardless of GPS, so
    map->base_link resolved 56 s before heading calibration finished. The
    transform was real; the map frame's yaw datum was still the arbitrary
    boot-time IMU heading. Reporting READY there tells the operator to drive
    on a datum that points the wrong way — worse than reporting BLOCKED.
    """
    stage, text = evaluate_navigation_readiness(
        heading_done=False,
        heading_wait_sec=300.0,
        gated_fix_age_sec=None,
        map_tf_available=True,
    )
    assert stage == 'HEADING'
    assert text.startswith('BLOCKED')


def test_gate_stall_is_reported_even_with_a_usable_transform():
    """GPS having stopped still matters once the datum is calibrated."""
    stage, _ = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=80.0,
        gated_fix_age_sec=GATED_FIX_STALE_SEC + 5.0,
        map_tf_available=True,
    )
    assert stage == 'GATE_STALLED'


def test_heading_is_the_first_reported_gap():
    stage, text = evaluate_navigation_readiness(
        heading_done=False,
        heading_wait_sec=74.0,
        gated_fix_age_sec=None,
        map_tf_available=False,
    )
    assert stage == 'HEADING'
    assert '/heading_calibration/done' in text
    assert '74s' in text
    # The operator-facing hint matters: the overwhelmingly common cause is
    # that the robot is on a stand, so the creep produces no displacement.
    assert 'stand' in text


def test_gate_open_but_never_forwarded_anything():
    stage, text = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=80.0,
        gated_fix_age_sec=None,
        map_tf_available=False,
    )
    assert stage == 'GATE_SILENT'
    assert '/gps/fix_gated' in text


def test_gate_stalled_after_forwarding_earlier():
    stage, text = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=80.0,
        gated_fix_age_sec=GATED_FIX_STALE_SEC + 9.0,
        map_tf_available=False,
    )
    assert stage == 'GATE_STALLED'
    assert '12s ago' in text


def test_fresh_gated_fix_is_not_reported_as_stalled():
    stage, _ = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=80.0,
        gated_fix_age_sec=GATED_FIX_STALE_SEC - 0.5,
        map_tf_available=False,
    )
    assert stage == 'MAP_TF'


def test_last_link_blames_navsat_ekf_and_carries_tf_detail():
    stage, text = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=80.0,
        gated_fix_age_sec=0.2,
        map_tf_available=False,
        tf_detail='canTransform: target_frame map does not exist',
    )
    assert stage == 'MAP_TF'
    assert 'navsat_transform/EKF' in text
    assert 'map does not exist' in text


def test_missing_tf_detail_does_not_leave_empty_parentheses():
    _, text = evaluate_navigation_readiness(
        heading_done=True,
        heading_wait_sec=80.0,
        gated_fix_age_sec=0.2,
        map_tf_available=False,
        tf_detail='',
    )
    assert '()' not in text


def test_every_stage_is_single_line():
    """Foxglove and `ros2 topic echo` both render this inline."""
    cases = [
        (False, None, False),
        (True, None, False),
        (True, 30.0, False),
        (True, 0.2, False),
        (True, 0.2, True),
    ]
    for heading_done, gated_age, tf_ok in cases:
        _, text = evaluate_navigation_readiness(
            heading_done=heading_done,
            heading_wait_sec=10.0,
            gated_fix_age_sec=gated_age,
            map_tf_available=tf_ok,
        )
        assert '\n' not in text


def test_stage_ids_are_distinct_per_chain_link():
    """Stage ids drive log-on-change, so collisions would hide transitions."""
    seen = set()
    cases = [
        (False, None, False),
        (True, None, False),
        (True, GATED_FIX_STALE_SEC + 5.0, False),
        (True, 0.2, False),
        (True, 0.2, True),
    ]
    for heading_done, gated_age, tf_ok in cases:
        stage, _ = evaluate_navigation_readiness(
            heading_done=heading_done,
            heading_wait_sec=10.0,
            gated_fix_age_sec=gated_age,
            map_tf_available=tf_ok,
        )
        seen.add(stage)
    assert len(seen) == len(cases)


def test_tide_return_only_from_ok_with_home():
    assert should_start_tide_return('OK', True, False, True) is True
    assert should_start_tide_return('OK', True, True, True) is False
    assert should_start_tide_return('OK', True, False, False) is False
    assert should_start_tide_return('OK', False, False, True) is False
    assert should_start_tide_return('LOST_WAIT', True, False, True) is False
    assert should_start_tide_return('RETURN_HOME', True, False, True) is False
