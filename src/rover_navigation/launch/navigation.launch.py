import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _select_nav2_launch(context):
    nav2_bringup_share = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    map_file = LaunchConfiguration('map').perform(context).strip()

    if map_file:
        # Saved map mode: launches map_server + AMCL + full Nav2 stack
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
                ),
                launch_arguments={
                    'slam': 'False',
                    'map': map_file,
                    'use_sim_time': use_sim_time,
                    'params_file': params_file,
                }.items(),
            )
        ]

    # Live SLAM mode (or external /map provider): launches Nav2 controllers/planners only
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': params_file,
            }.items(),
        )
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_navigation')
    default_nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (/clock) if true (Gazebo)',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_nav2_params,
            description='Path to Nav2 YAML parameters file',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Optional path to saved map YAML; leave empty when running with slam.launch.py',
        ),
        OpaqueFunction(function=_select_nav2_launch),
    ])
