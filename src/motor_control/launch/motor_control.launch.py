import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_node(context):
    params_file = LaunchConfiguration('params_file').perform(context)
    mock_override = LaunchConfiguration('mock_hardware').perform(context).strip()
    tf_override = LaunchConfiguration('publish_odom_tf').perform(context).strip()

    # Load all defaults from YAML; only override if explicitly passed on the CLI.
    parameters = [params_file]
    cli_overrides = {}
    if mock_override:
        cli_overrides['mock_hardware'] = mock_override.lower() == 'true'
    if tf_override:
        cli_overrides['publish_odom_tf'] = tf_override.lower() == 'true'
    if cli_overrides:
        parameters.append(cli_overrides)

    return [
        Node(
            package='motor_control',
            executable='motor_control_node',
            name='motor_control_node',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('motor_control')
    default_params_file = os.path.join(pkg_share, 'config', 'motor_control.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Path to motor_control YAML configuration file',
        ),
        DeclareLaunchArgument(
            'mock_hardware',
            default_value='',
            description='Optional override for YAML mock_hardware (true/false)',
        ),
        DeclareLaunchArgument(
            'publish_odom_tf',
            default_value='',
            description='Optional override for YAML publish_odom_tf (true/false)',
        ),
        OpaqueFunction(function=_build_node),
    ])
