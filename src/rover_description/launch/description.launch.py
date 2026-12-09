import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_gazebo = LaunchConfiguration('use_gazebo')
    use_ros2_control = LaunchConfiguration('use_ros2_control')
    rover_ns = LaunchConfiguration('rover_ns')

    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' use_gazebo:=',
        use_gazebo,
        ' use_ros2_control:=',
        use_ros2_control,
        ' rover_ns:=',
        rover_ns,
    ])

    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'use_gazebo',
            default_value='false',
            description='Include Gazebo Harmonic sensor and drive plugins if true',
        ),
        DeclareLaunchArgument(
            'use_ros2_control',
            default_value='false',
            description='Include ros2_control hardware tags if true',
        ),
        DeclareLaunchArgument(
            'rover_ns',
            default_value='',
            description='Optional namespace prefix for topics and frames',
        ),
        robot_state_publisher_node,
    ])
