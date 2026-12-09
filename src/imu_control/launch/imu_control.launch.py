import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('imu_control')
    default_params_file = os.path.join(pkg_share, 'config', 'imu_control.yaml')

    params_file = LaunchConfiguration('params_file')

    bno08x_node = Node(
        package='bno08x_driver',
        executable='bno08x_driver',
        name='bno08x_driver',
        output='screen',
        parameters=[params_file],
        remappings=[
            ('imu', '/imu/data'),
            ('magnetic_field', '/imu/mag'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Path to imu_control YAML configuration file',
        ),
        bno08x_node,
    ])
