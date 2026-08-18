import os
from setuptools import find_packages, setup
from glob import glob

package_name = 'eclipse_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml') + glob('config/*.geojson')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=False,
    maintainer='lee',
    maintainer_email='lee@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'eclipse_test_controller = eclipse_pkg.eclipse_test_controller:main',
            'iahrs = eclipse_pkg.iahrs:main',
            'gps_node = eclipse_pkg.GPS_node:main',
            'gps_velocity_odom = eclipse_pkg.gps_velocity_odom:main',
            'gps_pose_covariance_odom = eclipse_pkg.gps_pose_covariance_odom:main',
            'gamepad_drive = eclipse_pkg.gamepad_drive:main',
            'yolo_detect_node = eclipse_pkg.yolo_detect_node:main',
            'yolo_3d_node = eclipse_pkg.yolo_3d_node:main',
            'gps_waypoint_commander = eclipse_pkg.gps_waypoint_commander:main',
'gps_health_supervisor = eclipse_pkg.gps_health_supervisor:main',
             'tide_watch_node = eclipse_pkg.tide_watch_node:main',
            'tide_sim_gps = eclipse_pkg.tide_sim_gps:main',
             'heading_calibration_node = eclipse_pkg.heading_calibration_node:main',
            'heading_calibration_bootstrap_node = eclipse_pkg.heading_calibration_bootstrap_node:main',
            'mag_heading_calibration_node = eclipse_pkg.mag_heading_calibration_node:main',
            'gps_fix_gate_node = eclipse_pkg.gps_fix_gate_node:main',
            'probe_sensor = eclipse_pkg.probe_sensor:main',
            'gps_patrol_commander = eclipse_pkg.gps_patrol_commander:main',
            'eclipse_ai_controller = eclipse_pkg.eclipse_ai_controller:main',
            'safety_supervisor = eclipse_pkg.safety_supervisor:main',
            'mcp_action_gate = eclipse_pkg.mcp_action_gate:main',
        ],
    },
)
