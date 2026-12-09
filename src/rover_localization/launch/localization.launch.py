import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_localization')
    default_ekf_params = os.path.join(pkg_share, 'config', 'ekf.yaml')
    default_rf2o_params = os.path.join(pkg_share, 'config', 'rf2o.yaml')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    use_rf2o = LaunchConfiguration('use_rf2o')
    ekf_params_file = LaunchConfiguration('ekf_params_file')
    rf2o_params_file = LaunchConfiguration('rf2o_params_file')

    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry_node',
        output='screen',
        condition=IfCondition(use_rf2o),
        parameters=[
            rf2o_params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (/clock) if true (Gazebo)',
        ),
        DeclareLaunchArgument(
            'use_rf2o',
            default_value='true',
            description='Enable rf2o_laser_odometry alongside wheel odom + IMU',
        ),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=default_ekf_params,
            description='Path to robot_localization EKF YAML file',
        ),
        DeclareLaunchArgument(
            'rf2o_params_file',
            default_value=default_rf2o_params,
            description='Path to rf2o_laser_odometry YAML file',
        ),
        rf2o_node,
        ekf_node,
    ])
