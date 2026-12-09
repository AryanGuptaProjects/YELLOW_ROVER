import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('camera_control')
    default_params_file = os.path.join(pkg_share, 'config', 'camera_control.yaml')

    params_file = LaunchConfiguration('params_file')
    camera_ns = LaunchConfiguration('camera_ns')

    v4l2_camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='camera_control_node',
        namespace=camera_ns,
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Path to camera_control YAML configuration file',
        ),
        DeclareLaunchArgument(
            'camera_ns',
            default_value='camera',
            description='ROS 2 namespace for camera topics (e.g., /camera/image_raw)',
        ),
        v4l2_camera_node,
    ])
