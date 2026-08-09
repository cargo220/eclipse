from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_name = 'eclipse_pkg'

    # Configuration files
    nav2_params_path = PathJoinSubstitution([
        FindPackageShare(pkg_name),
        'config',
        'nav2_params_mudflat.yaml'
    ])

    # Launch Arguments
    declare_enable_yolo = DeclareLaunchArgument(
        'enable_yolo',
        default_value='false',
        description='Launch YOLOv8 detection node'
    )

    declare_enable_foxglove = DeclareLaunchArgument(
        'enable_foxglove',
        default_value='true',
        description='Launch Foxglove Bridge for remote monitoring'
    )

    # 1. Base Hardware & Localization (Includes EKF, GPS, Motors)
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(pkg_name),
                'launch',
                'description.launch.py',
            ])
        ]),
        launch_arguments={
            'enable_front_camera': 'false',  # RealSense replaces usb_cam.
            'enable_gamepad_drive': 'true',
            'gamepad_cmd_vel_topic': '/cmd_vel',
        }.items()
    )

    # 2. Perception (RealSense Depth Camera for Costmap)
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(pkg_name),
                'launch',
                'realsense_d435.launch.py',
            ])
        ])
    )

    # 3. Nav2 Navigation Stack (Mapless, Phase 2)
    nav2_launch = GroupAction(
        actions=[
            # bt_navigator의 기본 /goal_pose 구독을 격리한다.
            # Foxglove 목표는 gps_waypoint_commander만 검증/변환한다.
            SetRemap(src='goal_pose', dst='/nav2/goal_pose'),
            # 2026-08-09 Lee 승인: Nav2 bond heartbeat(관리 노드 7개 + lifecycle_manager,
            # /bond 토픽 RELIABLE ~90Hz)가 CPU 과부하 상황에서 lifecycle_manager CPU의
            # 상당 부분을 차지하는 것으로 확인되어 비활성화. 관리 노드와 lifecycle_manager
            # 양쪽 다 bond_timeout을 명시적으로 설정하지 않으므로 이 글로벌 기본값이
            # 양쪽 모두에 적용된다(한쪽만 끄면 반대쪽이 "unreachable by bond"로 오판해
            # 전체 shutdown을 유발할 수 있어 반드시 함께 꺼야 함).
            SetParameter(name='bond_timeout', value=0.0),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('nav2_bringup'),
                        'launch',
                        'navigation_launch.py',
                    ])
                ]),
                launch_arguments={
                    'use_sim_time': 'false',
                    'params_file': nav2_params_path,
                    'autostart': 'true'
                }.items()
            ),
        ]
    )

    # 4. Commander Node (Phase 3: Click-to-Navigate)
    gps_commander_node = Node(
        package=pkg_name,
        executable='gps_waypoint_commander',
        name='gps_waypoint_commander',
        output='screen'
    )

    # 4b. One-shot EKF yaw alignment using GPS motion-based heading, so the
    # map frame's yaw does not stay pinned to whichever direction the robot
    # happened to face at boot.
    heading_calibration_node = Node(
        package=pkg_name,
        executable='heading_calibration_node',
        name='heading_calibration_node',
        output='screen'
    )

    # 4c. Withholds /gps/fix from navsat_transform_node (see
    # description.launch.py's navsat_transform_node remap) until
    # heading_calibration_node above reports EKF yaw is corrected, so
    # navsat_transform_node's one-shot orientation datum lock is not baked
    # in from the arbitrary boot-time IMU yaw.
    gps_fix_gate_node = Node(
        package=pkg_name,
        executable='gps_fix_gate_node',
        name='gps_fix_gate_node',
        output='screen'
    )

    # 5. Remote UI (Foxglove Bridge)
    foxglove_bridge_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        condition=IfCondition(LaunchConfiguration('enable_foxglove')),
        output='screen',
        parameters=[{
            'port': 8765,
            'send_buffer_limit': 10000000,
            # Limits to prevent crushing LTE bandwidth
            'min_qos_depth': 1,
            'max_qos_depth': 10,
            # /goal_pose와 호환 별칭을 click-to-navigate에 사용한다.
            'capabilities': ['clientPublish', 'services'],
            'service_whitelist': [
                '/navigation/cancel',
            ],
            'client_topic_whitelist': [
                '/goal_pose',
                '/goal_pose_dropoff',
                '/clicked_point',
                '/initialpose',
            ]
        }]
    )

    # 6. Optional: YOLOv8 Integration
    yolo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(pkg_name),
                'launch',
                'yolo_detect.launch.py',
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_yolo'))
    )

    pointcloud_filter = ExecuteProcess(
        cmd=['python3',
             '/workspaces/eclipse-test-2/src/eclipse_pkg/eclipse_pkg/'
             'pointcloud_filter_node.py'],
        output='screen',
    )

    return LaunchDescription([
        declare_enable_yolo,
        declare_enable_foxglove,
        base_launch,
        realsense_launch,
        pointcloud_filter,
        nav2_launch,
        gps_commander_node,
        heading_calibration_node,
        gps_fix_gate_node,
        foxglove_bridge_node,
        yolo_launch
    ])
