import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = 'eclipse_pkg'
    enable_front_camera = LaunchConfiguration('enable_front_camera')
    enable_gamepad_drive = LaunchConfiguration('enable_gamepad_drive')
    enable_joy_node = LaunchConfiguration('enable_joy_node')
    enable_keyboard_teleop = LaunchConfiguration('enable_keyboard_teleop')
    front_camera_device = LaunchConfiguration('front_camera_device')
    joy_device = LaunchConfiguration('joy_device')
    joy_deadzone = LaunchConfiguration('joy_deadzone')
    joy_autorepeat_rate = LaunchConfiguration('joy_autorepeat_rate')
    gamepad_cmd_vel_topic = LaunchConfiguration('gamepad_cmd_vel_topic')

    ekf_config_path = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'ekf.yaml',
    )
    navsat_config_path = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'navsat_transform_node.yaml',
    )
    urdf_path = os.path.join(
        get_package_share_directory(pkg_name),
        'urdf',
        'robot.urdf',
    )
    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()
    return LaunchDescription([
        DeclareLaunchArgument(
            'gamepad_cmd_vel_topic',
            default_value='/cmd_vel',
            description='Velocity topic published by gamepad_drive.',
        ),

        DeclareLaunchArgument(
            'enable_front_camera',
            default_value='false',
            description='Start the front usb_cam image_raw publisher.',
        ),

        DeclareLaunchArgument(
            'front_camera_device',
            default_value='/dev/video4',
            description='Video device path for the front camera.',
        ),

        DeclareLaunchArgument(
            'enable_keyboard_teleop',
            default_value='false',
            description='Start keyboard teleop. Off by default when gamepad_drive publishes /cmd_vel.',
        ),

        DeclareLaunchArgument(
            'enable_gamepad_drive',
            default_value='true',
            description='Start gamepad_drive to convert /joy into /cmd_vel.',
        ),

        DeclareLaunchArgument(
            'enable_joy_node',
            default_value='true',
            description='Start ROS joy_node for a local joystick device.',
        ),

        DeclareLaunchArgument(
            'joy_device',
            default_value='/dev/input/js0',
            description='Joystick device path used by joy_node.',
        ),

        DeclareLaunchArgument(
            'joy_deadzone',
            default_value='0.05',
            description='Deadzone passed to joy_node.',
        ),

        DeclareLaunchArgument(
            'joy_autorepeat_rate',
            default_value='20.0',
            description='Autorepeat rate passed to joy_node.',
        ),

        # GPS node handles NGII VRS NTRIP RTCM injection and UBX/NMEA parsing.
        Node(
            package=pkg_name,
            executable='gps_node',
            name='gps_node',
            output='screen',
            parameters=[{
                'port': '/dev/ttyGPS',
                'baudrate': 38400,
                'frame_id': 'gps_link',
                'fix_topic': '/gps/fix',
                'vel_topic': '/gps/vel',
                'ntrip_host': 'RTS2.ngii.go.kr',
                'ntrip_port': 2101,
                'ntrip_user': 'tars260223',
                'ntrip_pass': 'ngii',
                'mountpoint': 'VRS-RTCM32',
                'heading_min_speed_mps': 0.15,
            }],
        ),

        Node(
            package='eclipse_pkg',
            executable='iahrs',
            name='iahrs_driver',
            output='screen',
        ),

        # URDF 고정 TF(base_link->camera_link 등)를 공급한다.
        # camera_link가 없으면 RealSense 포인트클라우드의 TF 조회가
        # 전부 실패해서 Nav2 costmap 마킹이 동작하지 않는다.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
            }],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu_tf',
            arguments=[
                '--x', '0.2853',
                '--y', '0.0',
                '--z', '0.0',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'imu_link',
            ],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_gps_tf',
            arguments=[
                '--x', '0.2896',
                '--y', '0.045',
                '--z', '0.0',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'gps_link',
            ],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config_path],
            respawn=True,
            respawn_delay=2.0,
        ),

        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[navsat_config_path],
            remappings=[
                ('/imu', '/imu/data'),
                # gps_fix_gate_node (tars_autonomy.launch.py) withholds raw
                # /gps/fix until heading_calibration_node has corrected EKF
                # yaw, so this node's one-shot orientation datum lock uses
                # the calibrated yaw instead of the arbitrary boot-time IMU
                # yaw. See gps_fix_gate_node.py docstring for the full
                # reasoning.
                ('/gps/fix', '/gps/fix_gated'),
                ('/odometry/filtered', '/odometry/filtered'),
                ('/odometry/gps', '/odometry/gps_raw'),
            ],
            respawn=True,
            respawn_delay=2.0,
        ),

        Node(
            package='eclipse_pkg',
            executable='gps_pose_covariance_odom',
            name='gps_pose_covariance_odom',
            output='screen',
            parameters=[{
                'input_topic': '/odometry/gps_raw',
                'output_topic': '/odometry/gps',
                'pose_covariance_floor': 0.004,
            }],
        ),

        Node(
            package='eclipse_pkg',
            executable='gps_velocity_odom',
            name='gps_velocity_odom',
            output='screen',
            parameters=[{
                'gps_velocity_topic': '/gps/vel',
                'gps_fix_topic': '/gps/fix',
                'wheel_odom_topic': '/odom',
                'output_topic': '/odometry/gps_velocity',
                'output_frame': 'odom',
                'child_frame': 'base_link',
            }],
        ),

        Node(
            package='eclipse_pkg',
            executable='eclipse_test_controller',
            name='eclipse_test_controller',
            output='screen',
        ),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            condition=IfCondition(enable_joy_node),
            output='screen',
            parameters=[{
                'dev': joy_device,
                'deadzone': ParameterValue(joy_deadzone, value_type=float),
                'autorepeat_rate': ParameterValue(joy_autorepeat_rate, value_type=float),
            }],
        ),

        Node(
            package='eclipse_pkg',
            executable='gamepad_drive',
            name='gamepad_drive',
            condition=IfCondition(enable_gamepad_drive),
            output='screen',
            parameters=[{
                'button_linear_step': 0.02,
                'cmd_vel_topic': gamepad_cmd_vel_topic,
            }],
        ),

        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            namespace='camera',
            name='front_camera',
            condition=IfCondition(enable_front_camera),
            output='screen',
            parameters=[{
                'video_device': front_camera_device,
                'image_width': 640,
                'image_height': 480,
                'framerate': 30.0,
                'pixel_format': 'yuyv',
                'frame_id': 'camera_link',
                'skip_device_check': True,
            }],
        ),

        Node(
            package='plotjuggler',
            executable='plotjuggler',
            name='plotjuggler',
            output='screen',
            arguments=['-n'],
            parameters=[{
                'topics': [
                    '/odometry/filtered',
                    '/odometry/gps_velocity',
                    '/cmd_vel',
                    '/joy',
                    '/drive/state',
                    '/drive/height_allowed',
                    '/gps/fix',
                    '/gps/vel',
                    '/imu/data',
                    '/odom',
                    '/present_current',
                    '/height/state',
                    '/height/down_mm',
                    '/height/front/target_position',
                    '/height/front/present_position',
                    '/height/rear/target_position',
                    '/height/rear/present_position',
                ],
            }],
        ),

        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop',
            condition=IfCondition(enable_keyboard_teleop),
            prefix='xterm -e',
            output='screen',
        ),

    ])
