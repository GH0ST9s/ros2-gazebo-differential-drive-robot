
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    IncludeLaunchDescription
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():

    # --------------------------------------------------
    # 1. Locate package files
    # --------------------------------------------------

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty_with_sensors.sdf',
        description='World SDF filename inside robot_gazebo/worlds/'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Set to false to disable RViz2 and save CPU in VMs'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value='robot.rviz',
        description='RViz2 config filename inside robot_gazebo/rviz/ (e.g. robot.rviz or nav2.rviz)'
    )

    package_path = Path(__file__).parent.parent

    urdf_path = package_path / 'urdf' / 'robot.urdf'
    config_path = package_path / 'config' / 'diff_drive_controller.yaml'
    bridge_config_path = package_path / 'config' / 'bridge.yaml'
    ekf_config_path = package_path / 'config' / 'ekf.yaml'
    world_path = PathJoinSubstitution([
        str(package_path / 'worlds'),
        LaunchConfiguration('world')
    ])
    rviz_config_path = PathJoinSubstitution([
        str(package_path / 'rviz'),
        LaunchConfiguration('rviz_config')
    ])

    gazebo_launch_path = (
        Path(get_package_share_directory('ros_gz_sim'))
        / 'launch'
        / 'gz_sim.launch.py'
        
    )
    
    # --------------------------------------------------
    # Start Gazebo with our custom world
    # --------------------------------------------------

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_launch_path)
        ),
        launch_arguments={
            'gz_args': ['-r ', world_path]
        }.items()
    )

    # --------------------------------------------------
    # 2. Read robot URDF
    # --------------------------------------------------

    robot_description = urdf_path.read_text()

    # Replace the ROS package substitution with the
    # absolute path to the controller configuration file.

    robot_description = robot_description.replace(
        '$(find robot_gazebo)/config/diff_drive_controller.yaml',
        str(config_path)
    )

    # --------------------------------------------------
    # 3. Start robot_state_publisher
    # --------------------------------------------------

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True}
        ]
    )
    
    # --------------------------------------------------
    # 4. Start Gazebo-ROS bridges
    # --------------------------------------------------

    gazebo_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[
            {'config_file': str(bridge_config_path)}
        ]
    )
    
    # --------------------------------------------------
    # 4b. Start robot_localization EKF (fuses wheel vx + IMU yaw -> odom TF)
    # --------------------------------------------------

    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            str(ekf_config_path),
            {'use_sim_time': True}
        ]
    )

    # --------------------------------------------------
    # Start Rviz2
    # --------------------------------------------------
    
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[
            {'use_sim_time': True}
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='screen'
    )
    
    # --------------------------------------------------
    # Start directional obstacle detector
    # --------------------------------------------------

    obstacle_detector = Node(
        package='robot_gazebo',
        executable='directional_obstacle_detector.py',
        name='directional_obstacle_detector',
        parameters=[
            {'use_sim_time': True}
        ],
        output='screen'
    )
    
    # --------------------------------------------------
    # Wait until Gazebo simulation time is advancing
    # --------------------------------------------------

    wait_for_clock = Node(
        package='robot_gazebo',
        executable='wait_for_clock.py',
        name='wait_for_clock',
        output='screen'
    )

    # --------------------------------------------------
    # 5. Spawn robot into Gazebo
    # --------------------------------------------------

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        output='screen',
        arguments=[
            '-world', 'empty',
            '-topic', '/robot_description',
            '-name', 'distance_robot',
            '-x', '0',
            '-y', '0',
            '-z', '0.64'
        ]
    )

    # --------------------------------------------------
    # 6. Joint state broadcaster spawner
    # --------------------------------------------------

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',

            '--controller-manager',
            '/controller_manager',

            '--controller-manager-timeout',
            '60',

            '--switch-timeout',
            '30',

            '--service-call-timeout',
            '60'
        ],
        output='screen'
    )

    # --------------------------------------------------
    # 7. Differential drive controller spawner
    # --------------------------------------------------

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_base_controller',

            '--controller-manager',
            '/controller_manager',

            '--controller-manager-timeout',
            '60',

            '--switch-timeout',
            '30',

            '--service-call-timeout',
            '60'
        ],
        output='screen'
    )

    # --------------------------------------------------
    # 8. Start joint state broadcaster after spawning
    # --------------------------------------------------

    def start_joint_state_broadcaster(event, context):

        if event.returncode == 0:
            print(
                '\nRobot spawned successfully. '
                'Starting joint_state_broadcaster...\n'
            )

            return [joint_state_spawner]

        print(
            '\nRobot spawning failed. '
            'Controllers will not be started.\n'
        )

        return []

    # --------------------------------------------------
    # Spawn robot after Gazebo clock starts
    # --------------------------------------------------

    def start_spawn_after_clock(event, context):

        if event.returncode == 0:
            print(
                '\nGazebo clock is running. '
                'Spawning robot...\n'
            )

            return [spawn_robot]

        print('\nGazebo clock failed to start.\n')

        return []

    start_spawn_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_clock,
            on_exit=start_spawn_after_clock
        )
    )

    start_joint_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=start_joint_state_broadcaster
        )
    )

    # --------------------------------------------------
    # 9. Start differential drive after joint states
    # --------------------------------------------------

    def start_diff_drive_controller(event, context):

        if event.returncode == 0:
            print(
                '\nJoint state broadcaster activated. '
                'Starting differential drive controller...\n'
            )

            return [diff_drive_spawner]

        print(
            '\nJoint state broadcaster failed. '
            'Differential drive controller will not be started.\n'
        )

        return []

    start_diff_drive_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=start_diff_drive_controller
        )
    )

    # --------------------------------------------------
    # 10. Launch description
    # --------------------------------------------------

    return LaunchDescription([

        # Launch arguments
        world_arg,
        use_rviz_arg,
        rviz_config_arg,

        # Start Gazebo and supporting ROS nodes
        gazebo,
        robot_state_publisher,
        gazebo_bridge,
        ekf_filter_node,
        obstacle_detector,
        rviz,

        # Register handlers before starting processes they monitor
        start_joint_handler,
        start_diff_drive_handler,
        start_spawn_handler,

        # Start waiting for the Gazebo clock
        wait_for_clock

    ])
