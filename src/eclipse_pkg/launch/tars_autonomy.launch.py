import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch_ros.actions import Node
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
            PathJoinSubstitution([FindPackageShare(pkg_name), 'launch', 'description.launch.py'])
        ]),
        launch_arguments={
            'enable_front_camera': 'false', # Use RealSense instead of usb_cam
            'enable_gamepad_drive': 'true'
        }.items()
    )

    # 2. Perception (RealSense Depth Camera for Costmap)
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare(pkg_name), 'launch', 'realsense_d435.launch.py'])
        ])
    )

    # 3. Nav2 Navigation Stack (Mapless, Phase 2)
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': 'false',
            'params_file': nav2_params_path,
            'autostart': 'true'
        }.items()
    )

    # 4. Commander Node (Phase 3: Click-to-Navigate + Patrol Loop)
    gps_commander_node = Node(
        package=pkg_name,
        executable='gps_patrol_commander',
        name='gps_patrol_commander',
        output='screen'
    )

    # 5. Remote UI (Foxglove Bridge & ROSBridge WebSocket)
    foxglove_bridge_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        condition=IfCondition(LaunchConfiguration('enable_foxglove')),
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'client_topic_whitelist': [
                '/goal_pose',
                '/initialpose',
                '/patrol/control',
                '/patrol/add_waypoint'
            ]
        }]
    )

    # NOTE: rosbridge_server is launched as a standalone sidecar container
    # by run_jetson_autonomy.sh to avoid asyncio event loop conflicts.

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
        foxglove_bridge_node,
        yolo_launch
    ])
