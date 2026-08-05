import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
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
        default_value='true',
        description=(
            'Launch YOLOv8 detection node. person_park_node depends on '
            '/yolo/detections_3d to find the rescue target, so this defaults on.'
        )
    )
    
    declare_enable_foxglove = DeclareLaunchArgument(
        'enable_foxglove',
        default_value='true',
        description='Launch Foxglove Bridge for remote monitoring'
    )

    # 1. Base Hardware & Localization (Includes EKF, GPS, Motors)
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare(pkg_name), 'launch', 'description.launch.py'])
        ]),
        launch_arguments={
            'enable_front_camera': 'false', # Use RealSense instead of usb_cam
            'enable_gamepad_drive': 'true',
            'gamepad_cmd_vel_topic': '/cmd_vel/manual',
        }.items()
    )

    # 2. Perception (RealSense Depth Camera for Costmap)
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare(pkg_name), 'launch', 'realsense_d435.launch.py'])
        ])
    )

    # 3. Nav2 Navigation Stack (Mapless, Phase 2)
    nav2_launch = GroupAction(
        actions=[
            SetRemap(src='/cmd_vel', dst='/cmd_vel/nav'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])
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

    # 4b. Person search-and-park (구조 대상 목적지 도착 후 사람 접근/주차)
    person_park_node = Node(
        package=pkg_name,
        executable='person_park_node',
        name='person_park_node',
        output='screen',
        parameters=[{
            'cmd_vel_topic': '/cmd_vel/person',
            'camera_forward_offset_m': 0.27,
            'rear_overhang_m': 0.57,
            'park_distance_m': 0.30,
            'search_radius_m': 0.30,
        }]
    )

    cmd_vel_router_node = Node(
        package=pkg_name,
        executable='cmd_vel_router',
        name='cmd_vel_router',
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
            # Allow Foxglove to publish /goal_pose(구조 대상)와
            # /goal_pose_dropoff(단순 이동 목적지)로 click-to-navigate
            'capabilities': ['clientPublish'],
            'client_topic_whitelist': [
                '/goal_pose', '/goal_pose_dropoff', '/clicked_point', '/initialpose'
            ]
        }]
    )

    # 6. Optional: YOLOv8 Integration
    yolo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare(pkg_name), 'launch', 'yolo_detect.launch.py'])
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
        person_park_node,
        cmd_vel_router_node,
        foxglove_bridge_node,
        yolo_launch
    ])
