from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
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

    return LaunchDescription([
        declare_enable_yolo,
        declare_enable_foxglove,
        base_launch,
        realsense_launch,
        nav2_launch,
        gps_commander_node,
        heading_calibration_node,
        foxglove_bridge_node,
        yolo_launch
    ])
