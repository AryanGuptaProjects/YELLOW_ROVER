import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
import yaml


def _is_true(value: str) -> bool:
    return value.strip().lower() == 'true'


def _to_launch_str(value) -> str:
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return '' if value is None else str(value)


def _load_modes_config() -> dict:
    try:
        modes_path = Path(get_package_share_directory('rover')) / 'config' / 'modes.yaml'
    except Exception:
        modes_path = Path(__file__).resolve().parent.parent / 'config' / 'modes.yaml'

    with modes_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return data.get('modes', {})


def _include_launch(package: str, launch_file: str, launch_arguments: dict | None = None):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    use_description = _is_true(LaunchConfiguration('use_description').perform(context))
    use_motors = _is_true(LaunchConfiguration('use_motors').perform(context))
    mock_hardware = LaunchConfiguration('mock_hardware').perform(context)
    use_lidar = _is_true(LaunchConfiguration('use_lidar').perform(context))
    use_imu = _is_true(LaunchConfiguration('use_imu').perform(context))
    use_camera = _is_true(LaunchConfiguration('use_camera').perform(context))
    use_ekf = _is_true(LaunchConfiguration('use_ekf').perform(context))
    use_rf2o = LaunchConfiguration('use_rf2o').perform(context)
    use_slam = _is_true(LaunchConfiguration('use_slam').perform(context))
    use_nav = _is_true(LaunchConfiguration('use_nav').perform(context))
    map_file = LaunchConfiguration('map').perform(context).strip()

    actions = []

    if use_description:
        actions.append(
            _include_launch(
                'rover_description',
                'description.launch.py',
                {'use_sim_time': use_sim_time},
            )
        )

    if use_motors:
        # Prevent duplicate odom -> base_footprint TF when EKF is running.
        publish_odom_tf = 'false' if use_ekf else 'true'
        actions.append(
            _include_launch(
                'motor_control',
                'motor_control.launch.py',
                {
                    'mock_hardware': mock_hardware,
                    'publish_odom_tf': publish_odom_tf,
                },
            )
        )

    if use_lidar:
        actions.append(_include_launch('lidar_control', 'lidar_control.launch.py'))

    if use_imu:
        actions.append(_include_launch('imu_control', 'imu_control.launch.py'))

    if use_camera:
        actions.append(_include_launch('camera_control', 'camera_control.launch.py'))

    if use_ekf:
        actions.append(
            _include_launch(
                'rover_localization',
                'localization.launch.py',
                {
                    'use_sim_time': use_sim_time,
                    'use_rf2o': use_rf2o,
                },
            )
        )

    if use_slam:
        if map_file:
            actions.append(
                LogInfo(
                    msg=f'Saved map "{map_file}" provided; skipping live SLAM so AMCL owns map -> odom.'
                )
            )
        else:
            actions.append(
                _include_launch(
                    'rover_navigation',
                    'slam.launch.py',
                    {'use_sim_time': use_sim_time},
                )
            )

    if use_nav:
        nav_include = _include_launch(
            'rover_navigation',
            'navigation.launch.py',
            {
                'use_sim_time': use_sim_time,
                'map': map_file,
            },
        )
        if use_ekf:
            actions.append(nav_include)
        else:
            actions.append(
                LogInfo(msg='use_ekf=false: remapping Nav2 /odometry/filtered -> /odom.')
            )
            actions.append(
                GroupAction([
                    SetRemap(src='/odometry/filtered', dst='/odom'),
                    nav_include,
                ])
            )

    return actions


def generate_launch_description():
    modes = _load_modes_config()
    declarations = [
        DeclareLaunchArgument(
            name,
            default_value=_to_launch_str(entry.get('default', '')),
            description=str(entry.get('description', '')),
        )
        for name, entry in modes.items()
    ]
    declarations.append(OpaqueFunction(function=_launch_setup))
    return LaunchDescription(declarations)
