from eclipse_pkg.mcp_gate_policy import (
    POLICY,
    TIER_ALLOW,
    TIER_DENY,
    decision_for,
    requires_permit,
)


def test_motion_triggering_actions_are_denied():
    for name in (
        '/navigate_to_pose',
        '/navigate_through_poses',
        '/follow_path',
        '/follow_waypoints',
    ):
        entry = POLICY[name]
        assert decision_for(name, entry.type).tier == TIER_DENY


def test_gps_goal_and_set_pose_are_denied():
    for name in ('/navigation/gps_goal', '/set_pose'):
        entry = POLICY[name]
        assert decision_for(name, entry.type).tier == TIER_DENY


def test_lifecycle_change_state_is_denied_for_every_managed_node():
    for name, entry in POLICY.items():
        if name.endswith('/change_state'):
            assert decision_for(name, entry.type).tier == TIER_DENY


def test_cancel_and_path_planning_are_allowed():
    for name in (
        '/navigation/cancel',
        '/compute_path_to_pose',
        '/compute_path_through_poses',
        '/smooth_path',
        '/wait',
        '/mud_assess',
    ):
        entry = POLICY[name]
        assert decision_for(name, entry.type).tier == TIER_ALLOW


def test_unaudited_name_defaults_to_deny():
    decision = decision_for('/some/unaudited_service', 'std_srvs/srv/Trigger')
    assert decision.tier == TIER_DENY
    assert decision.reason == 'unaudited_name'


def test_get_parameters_suffix_is_allowed_without_explicit_entry():
    decision = decision_for('/some_node/get_parameters', 'rcl_interfaces/srv/GetParameters')
    assert decision.tier == TIER_ALLOW


def test_set_parameters_suffix_is_denied_without_explicit_entry():
    for suffix_name in (
        '/some_node/set_parameters',
        '/some_node/set_parameters_atomically',
    ):
        decision = decision_for(suffix_name, 'rcl_interfaces/srv/SetParameters')
        assert decision.tier == TIER_DENY
        assert decision.reason == 'runtime_parameter_write'


def test_type_mismatch_on_known_name_is_denied_even_if_tier_is_allow():
    # /navigation/cancel is TIER_ALLOW for std_srvs/srv/Trigger — spoofing a
    # different type string for that same name must still be refused.
    decision = decision_for('/navigation/cancel', 'nav2_msgs/action/NavigateToPose')
    assert decision.tier == TIER_DENY
    assert decision.reason == 'type_mismatch'


def test_requires_permit_matches_tier_gate_only():
    assert requires_permit('permit_gated') is True
    assert requires_permit(TIER_ALLOW) is False
    assert requires_permit(TIER_DENY) is False


def test_every_policy_entry_type_string_is_resolvable():
    # eclipse_pkg_msgs/robot_localization types are only importable once the
    # workspace is built — this test only checks the string shape, not that
    # rosidl can resolve it, so it runs even outside a built workspace.
    for name, entry in POLICY.items():
        parts = entry.type.split('/')
        assert len(parts) == 3, f'{name}: malformed type string {entry.type!r}'
        assert parts[1] in ('srv', 'action'), f'{name}: unexpected middle segment {entry.type!r}'
