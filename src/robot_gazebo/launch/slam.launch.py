from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    package_path = Path(get_package_share_directory('robot_gazebo'))
    default_params_file = str(package_path / 'config' / 'slam_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock (/clock)'
    )

    slam_params_file_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_params_file,
        description='Full path to the slam_toolbox YAML parameter file'
    )

    slam_toolbox_launch_path = str(
        Path(get_package_share_directory('slam_toolbox'))
        / 'launch'
        / 'online_async_launch.py'
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_toolbox_launch_path),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': LaunchConfiguration('slam_params_file'),
        }.items()
    )

    return LaunchDescription([
        use_sim_time_arg,
        slam_params_file_arg,
        slam_toolbox,
    ])
