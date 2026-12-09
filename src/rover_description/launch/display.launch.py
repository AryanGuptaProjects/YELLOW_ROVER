import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_description')
    description_launch = os.path.join(pkg_share, 'launch', 'description.launch.py')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'view_rover.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(description_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_gazebo': 'false',
            'use_ros2_control': 'false',
        }.items(),
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        robot_description_include,
        joint_state_publisher_gui_node,
        rviz_node,
    ])
