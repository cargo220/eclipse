"""Pure allowlist/tier policy for the MCP call_service/send_action_goal gate.

Every service and action discovered live on TARS (Jetson `ewooni_docker_5`,
container `eclipse_test3_autonomy_live`, audited 2026-08-10 via read-only
`ros2 service list -t` / `ros2 action list -t`) is tiered here. A name that
is NOT in this table is DENY by default (`decision_for` never assumes an
unaudited name is safe) — see AGENTS.md "안전 원칙" for why: /cmd_vel
arbitration (cmd_vel_router.py) does not cover this path at all, since these
are goal/service calls, not velocity commands.
"""

from typing import NamedTuple

TIER_DENY = 'deny'
TIER_ALLOW = 'allow'          # always safe, no motion_permit needed
TIER_PERMIT = 'permit_gated'  # forwarded only while /safety/motion_permit is true

KIND_SERVICE = 'service'
KIND_ACTION = 'action'


class Entry(NamedTuple):
    kind: str
    type: str
    tier: str
    note: str


class Decision(NamedTuple):
    tier: str
    reason: str


# 2026-08-10 라이브 감사(Jetson ewooni_docker_5, eclipse_test3_autonomy_live,
# 재기동 2분 경과 시점). 발견된 액추에이션 관련 서비스/액션 전부를 명시적으로
# 등급 매긴다 — 이 표에 없는 이름은 항상 DENY(아래 decision_for).
POLICY = {
    # --- 자율주행 트리거: 전부 차단. gps_waypoint_commander/gps_fix_gate의
    # 게이팅을 완전히 우회해서 로봇을 직접 움직일 수 있는 경로들이다. ---
    '/navigate_to_pose': Entry(
        KIND_ACTION, 'nav2_msgs/action/NavigateToPose', TIER_DENY,
        'gps_waypoint_commander의 GPS-fix 게이팅을 우회하는 직접 목표 주입',
    ),
    '/navigate_through_poses': Entry(
        KIND_ACTION, 'nav2_msgs/action/NavigateThroughPoses', TIER_DENY,
        'navigate_to_pose와 동일 우회 경로, 다중 웨이포인트',
    ),
    '/follow_path': Entry(
        KIND_ACTION, 'nav2_msgs/action/FollowPath', TIER_DENY,
        'controller_server에 직접 경로 실행 지시 — 상위 게이팅 전부 우회',
    ),
    '/follow_waypoints': Entry(
        KIND_ACTION, 'nav2_msgs/action/FollowWaypoints', TIER_DENY,
        'navigate_to_pose 체인 호출, 동일 위험',
    ),
    '/navigation/gps_goal': Entry(
        KIND_SERVICE, 'eclipse_pkg_msgs/srv/GpsGoal', TIER_DENY,
        'GPS 좌표로 자율주행 시작 트리거',
    ),
    '/set_pose': Entry(
        KIND_SERVICE, 'robot_localization/srv/SetPose', TIER_DENY,
        'EKF 추정 위치 강제 리셋 — 틀리면 이후 내비게이션 전체가 잘못된 좌표계로 주행',
    ),
    '/lifecycle_manager_navigation/manage_nodes': Entry(
        KIND_SERVICE, 'nav2_msgs/srv/ManageLifecycleNodes', TIER_DENY,
        'Nav2 스택 전체를 기동 중 startup/shutdown/reset 가능',
    ),

    # --- 정지: 항상 허용. 모션을 만들지 않고 취소만 하므로 permit 불필요. ---
    '/navigation/cancel': Entry(
        KIND_SERVICE, 'std_srvs/srv/Trigger', TIER_ALLOW,
        '현재 내비게이션 목표를 취소만 함 — 정지 방향이라 permit 불필요',
    ),

    # --- 경로 계산: 모션 없음, 계획만 수행 ---
    '/compute_path_to_pose': Entry(
        KIND_ACTION, 'nav2_msgs/action/ComputePathToPose', TIER_ALLOW,
        '플래너 조회뿐, 로봇을 움직이지 않음',
    ),
    '/compute_path_through_poses': Entry(
        KIND_ACTION, 'nav2_msgs/action/ComputePathThroughPoses', TIER_ALLOW,
        '플래너 조회뿐, 로봇을 움직이지 않음',
    ),
    '/smooth_path': Entry(
        KIND_ACTION, 'nav2_msgs/action/SmoothPath', TIER_ALLOW,
        '경로 스무딩 계산뿐, 로봇을 움직이지 않음',
    ),

    # --- Wait 계열: recovery v1에서 유일하게 남은 behavior_server 플러그인,
    # 모션 없음(spin/backup/drive_on_heading은 이미 제거됨) ---
    '/wait': Entry(
        KIND_ACTION, 'nav2_msgs/action/Wait', TIER_ALLOW,
        'Wait 비헤이비어 — 모션 없음',
    ),
    '/mud_assess': Entry(
        KIND_ACTION, 'nav2_msgs/action/Wait', TIER_ALLOW,
        'Wait 비헤이비어 별칭 — 모션 없음',
    ),

    # --- lifecycle change_state: 주행 중 노드 자체를 비활성화/리셋 가능 ---
    '/behavior_server/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '주행 중 behavior_server 비활성화 가능',
    ),
    '/bt_navigator/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '주행 중 bt_navigator 비활성화 가능',
    ),
    '/controller_server/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '주행 중 controller_server 비활성화 — cmd_vel 출력 정지 위험',
    ),
    '/planner_server/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '주행 중 planner_server 비활성화 가능',
    ),
    '/smoother_server/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '주행 중 smoother_server 비활성화 가능',
    ),
    '/velocity_smoother/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '비활성화 시 cmd_vel_smoothed 출력 정지 — cmd_vel_router nav 입력 소멸',
    ),
    '/waypoint_follower/change_state': Entry(
        KIND_SERVICE, 'lifecycle_msgs/srv/ChangeState', TIER_DENY,
        '주행 중 waypoint_follower 비활성화 가능',
    ),
}

# get_state/parameters 조회 계열은 노드 수만큼 이름이 늘어나므로 표에 개별
# 등재하지 않고 접미사로 판정한다 — 전부 조회 전용, 항상 ALLOW.
_ALWAYS_ALLOW_SUFFIXES = (
    '/get_state',
    '/describe_parameters',
    '/get_parameter_types',
    '/get_parameters',
    '/list_parameters',
)

# set_parameters(_atomically)도 노드 수만큼 늘어나지만 위험 등급은 전부
# 같다 — costmap/속도/게이트 임계값 등 안전 관련 파라미터를 런타임에 바꿀
# 수 있어 항상 DENY.
_ALWAYS_DENY_SUFFIXES = (
    '/set_parameters',
    '/set_parameters_atomically',
)


def decision_for(name: str, requested_type: str) -> Decision:
    """Fail-closed lookup.

    An unaudited name is DENY. A type mismatch on a *known* name is also
    DENY regardless of that entry's tier — this defends against a caller
    spoofing the type string to dodge the entry that was actually audited
    for that name.
    """
    entry = POLICY.get(name)
    if entry is None:
        for suffix in _ALWAYS_ALLOW_SUFFIXES:
            if name.endswith(suffix):
                return Decision(TIER_ALLOW, 'read_only_introspection')
        for suffix in _ALWAYS_DENY_SUFFIXES:
            if name.endswith(suffix):
                return Decision(TIER_DENY, 'runtime_parameter_write')
        return Decision(TIER_DENY, 'unaudited_name')
    if entry.type != requested_type:
        return Decision(TIER_DENY, 'type_mismatch')
    return Decision(entry.tier, entry.note)


def requires_permit(tier: str) -> bool:
    return tier == TIER_PERMIT
