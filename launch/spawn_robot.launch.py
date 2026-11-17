
from pathlib import Path

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():

    # --------------------------------------------------
    # 1. Locate package files
    # --------------------------------------------------

    package_path = Path(__file__).parent.parent

    urdf_path = package_path / 'urdf' / 'robot.urdf'
    config_path = package_path / 'config' / 'diff_drive_controller.yaml'
    bridge_config_path = package_path / 'config' / 'bridge.yaml'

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

        robot_state_publisher,
        
        gazebo_bridge,

        spawn_robot,

        start_joint_handler,

        start_diff_drive_handler

    ])
