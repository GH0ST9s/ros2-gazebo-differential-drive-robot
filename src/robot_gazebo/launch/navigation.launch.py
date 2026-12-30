from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    package_path = Path(get_package_share_directory('robot_gazebo'))
    default_map_file = str(package_path / 'maps' / 'obstacle_course.yaml')
    default_params_file = str(package_path / 'config' / 'nav2_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock (/clock)'
    )

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map_file,
        description='Full path to the saved map YAML file to load'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the Nav2 parameters YAML file'
    )

    autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically transition Nav2 lifecycle nodes to active'
    )

    use_composition_arg = DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Run Nav2 servers in a single composed container (False keeps nodes separate for easier debugging)'
    )

    nav2_bringup_launch_path = str(
        Path(get_package_share_directory('nav2_bringup'))
        / 'launch'
        / 'bringup_launch.py'
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_bringup_launch_path),
        launch_arguments={
            'slam': 'False',
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file'),
            'autostart': LaunchConfiguration('autostart'),
            'use_composition': LaunchConfiguration('use_composition'),
        }.items()
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_arg,
        params_file_arg,
        autostart_arg,
        use_composition_arg,
        nav2_bringup,
    ])
