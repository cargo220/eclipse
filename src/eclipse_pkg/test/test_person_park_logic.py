import math

from eclipse_pkg.cmd_vel_logic import selected_source
from eclipse_pkg.person_park_logic import (
    SearchSweepTracker,
    approach_speed,
    filter_point,
    point_in_odom,
    target_from_robot,
)


def test_search_sweep_completes_ccw_then_cw_across_yaw_wrap():
    tracker = SearchSweepTracker()
    yaw = 0.0
    tracker.reset(yaw)

    first_lap_completed = False
    for _ in range(64):
        yaw += 0.1
        wrapped = math.atan2(math.sin(yaw), math.cos(yaw))
        first_lap_completed |= tracker.update(wrapped)

    assert first_lap_completed is True
    assert tracker.direction == -1
    assert tracker.complete is False

    second_lap_completed = False
    for _ in range(64):
        yaw -= 0.1
        wrapped = math.atan2(math.sin(yaw), math.cos(yaw))
        second_lap_completed |= tracker.update(wrapped)

    assert second_lap_completed is True
    assert tracker.complete is True


def test_filter_smooths_small_motion():
    filtered, accepted = filter_point((1.0, 2.0), (1.4, 2.0), 0.25, 0.75)
    assert accepted is True
    assert filtered == (1.1, 2.0)


def test_filter_rejects_large_position_jump():
    filtered, accepted = filter_point((1.0, 2.0), (3.0, 2.0), 0.25, 0.75)
    assert accepted is False
    assert filtered == (1.0, 2.0)


def test_person_point_round_trip_between_base_and_odom():
    target = point_in_odom(2.0, 3.0, math.pi / 2.0, 1.0, 0.5)
    forward, left, distance = target_from_robot(
        2.0, 3.0, math.pi / 2.0, target[0], target[1]
    )
    assert math.isclose(forward, 1.0)
    assert math.isclose(left, 0.5)
    assert math.isclose(distance, math.hypot(1.0, 0.5))


def test_approach_speed_uses_requested_minimum_and_maximum():
    assert approach_speed(0.01, 0.4, 0.10, 0.22) == 0.10
    assert approach_speed(2.0, 0.4, 0.10, 0.22) == 0.22
    assert approach_speed(0.0, 0.4, 0.10, 0.22) == 0.0


def test_cmd_vel_source_selection_separates_drive_modes():
    assert selected_source(False, 'IDLE') == 'manual'
    assert selected_source(True, 'IDLE') == 'nav'
    assert selected_source(True, 'SEARCHING') == 'person'
    assert selected_source(True, 'REVERSING_TO_PARK') == 'person'
    assert selected_source(False, 'PARKED') == 'manual'
