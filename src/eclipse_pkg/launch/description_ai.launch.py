import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# AI 데이터 수집 변형 (description.launch.py 기반).
#
# 원본과의 차이:
#   1. 주 컨트롤러를 eclipse_test_controller -> eclipse_ai_controller 로 교체.
#      eclipse_ai_controller 는 EclipseTestController 를 상속하고, 주행 중 무작위
#      높이(20~50mm) 탐사 FSM + 트랙션 샘플링 + JSONL 로깅을 추가한다.
#   2. probe_sensor 노드 추가. eclipse_ai_config.HEIGHT_REQUIRE_PROBE_CONTACT=True
#      라서 FSM 사이클은 /probe/angle 수신을 요구한다. 프로브 Arduino 가 실제로
#      연결·발행돼야 높이 탐사가 진행된다.
#   3. probe_port 런치 인수 추가 (기본 고정 /dev/ttyPROBE, 필요 시 실차 포트에 맞게 덮어쓰기).
#
# 실행 환경: eclipse-test-2:humble 이미지(robot_localization 포함) +
# install_trt/setup.bash source (eclipse_ai_controller·probe_sensor 실행파일은
# install_trt 에만 있음). scripts/run_jetson_description_ai.sh 참조.
#
# 주의: eclipse_test_controller 와 동시 실행 금지 (같은 Dynamixel 버스).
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
    probe_port = LaunchConfiguration('probe_port')
    probe_baudrate = LaunchConfiguration('probe_baudrate')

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
    return LaunchDescription([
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

        DeclareLaunchArgument(
            'probe_port',
            default_value='/dev/ttyPROBE',
            description='Serial port of the probe angle Arduino.',
        ),

        DeclareLaunchArgument(
            'probe_baudrate',
            default_value='115200',
            description='Baudrate of the probe angle Arduino.',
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
            }],
        ),

        Node(
            package='eclipse_pkg',
            executable='iahrs',
            name='iahrs_driver',
            output='screen',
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
        ),

        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[navsat_config_path],
            remappings=[
                ('/imu', '/imu/data'),
                ('/gps/fix', '/gps/fix'),
                ('/odometry/filtered', '/odometry/filtered'),
                ('/odometry/gps', '/odometry/gps_raw'),
            ],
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

        # Probe angle sensor (Arduino). Required by the AI controller FSM gate
        # (HEIGHT_REQUIRE_PROBE_CONTACT=True): no /probe/angle -> no height cycle.
        Node(
            package='eclipse_pkg',
            executable='probe_sensor',
            name='probe_sensor_node',
            output='screen',
            parameters=[{
                'port': probe_port,
                'baudrate': ParameterValue(probe_baudrate, value_type=int),
                'publish_prefix': '/probe',
            }],
        ),

        # AI data-collection controller (replaces eclipse_test_controller).
        Node(
            package='eclipse_pkg',
            executable='eclipse_ai_controller',
            name='eclipse_ai_controller',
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
                    '/height/ai_state',
                    '/height/front/target_position',
                    '/height/front/present_position',
                    '/height/rear/target_position',
                    '/height/rear/present_position',
                    '/probe/angle',
                    '/probe/raw',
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
