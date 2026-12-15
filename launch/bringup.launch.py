import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    GroupAction
)

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node, SetRemap


def generate_launch_description():

    # ==================================================
    # 1. PACKAGE PATHS
    # ==================================================

    pkg_path = get_package_share_directory('diffbot_slam')

    gazebo_pkg = get_package_share_directory('ros_gz_sim')

    slam_pkg = get_package_share_directory('slam_toolbox')

    nav2_pkg = get_package_share_directory('nav2_bringup')

    # Configuration files
    ekf_config = os.path.join(
        pkg_path, 'config', 'ekf.yaml'
    )

    slam_config = os.path.join(
        pkg_path, 'config', 'slam.yaml'
    )

    nav2_config = os.path.join(
        pkg_path, 'config', 'nav2.yaml'
    )

    # Robot description
    urdf_file = os.path.join(
        pkg_path, 'urdf', 'diffbot.urdf'
    )

    # Gazebo world
    world_file = os.path.join(
        pkg_path, 'worlds', 'navigation_test.sdf'
    )


    # ==================================================
    # 2. ROBOT DESCRIPTION
    # ==================================================

    robot_description = xacro.process_file(
        urdf_file
    ).toxml()


    # ==================================================
    # 3. GAZEBO SIMULATION
    # ==================================================

    gazebo = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                'launch',
                'gz_sim.launch.py'
            )
        ),

        launch_arguments={
            'gz_args': '-r ' + world_file
        }.items()
    )

    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',

        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image'
            '[ignition.msgs.Image',

            '/camera/camera_info@sensor_msgs/msg/CameraInfo'
            '[ignition.msgs.CameraInfo'
        ],

        output='screen'
    )
    # ==================================================
    # 4. ROBOT STATE PUBLISHER
    # ==================================================

    robot_state_publisher = Node(

        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',

        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],

        output='screen'
    )


    # ==================================================
    # 5. SPAWN ROBOT IN GAZEBO
    # ==================================================

    spawn_robot = Node(

        package='ros_gz_sim',
        executable='create',

        arguments=[
            '-topic', 'robot_description',
            '-name', 'diffbot',
            '-z', '0.11'
        ],

        output='screen'
    )


    # ==================================================
    # 6. JOINT STATE BROADCASTER
    # ==================================================

    joint_state_broadcaster = Node(

        package='controller_manager',
        executable='spawner',

        arguments=[
            'joint_state_broadcaster',
            '--controller-manager-timeout', '120'
        ],

        output='screen'
    )


    # ==================================================
    # 7. DIFFERENTIAL DRIVE CONTROLLER
    # ==================================================

    diff_drive_controller = Node(

        package='controller_manager',
        executable='spawner',

        arguments=[
            'diff_drive_controller',
            '--controller-manager-timeout', '120'
        ],

        output='screen'
    )


    # ==================================================
    # 8. GAZEBO - ROS 2 BRIDGE
    # ==================================================

    gazebo_bridge = Node(

        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gazebo_bridge',

        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',

            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',

            '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU'
        ],

        output='screen'
    )


    # ==================================================
    # 9. EXTENDED KALMAN FILTER (EKF)
    # ==================================================

    ekf_node = Node(

        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',

        parameters=[
            ekf_config,
            {'use_sim_time': True}
        ],

        output='screen'
    )


    # ==================================================
    # 10. SLAM TOOLBOX
    # ==================================================

    slam = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                slam_pkg,
                'launch',
                'online_async_launch.py'
            )
        ),

        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_config
        }.items()
    )


    # ==================================================
    # 11. NAVIGATION2 (PATH PLANNING)
    # ==================================================

    navigation = GroupAction([

        # Connect Nav2 velocity commands to the controller
        SetRemap(
            src='/cmd_vel',
            dst='/diff_drive_controller/cmd_vel_unstamped'
        ),

        IncludeLaunchDescription(

            PythonLaunchDescriptionSource(
                os.path.join(
                    nav2_pkg,
                    'launch',
                    'navigation_launch.py'
                )
            ),

            launch_arguments={
                'use_sim_time': 'true',
                'autostart': 'true',
                'params_file': nav2_config
            }.items()
        )
    ])


    # ==================================================
    # 12. RVIZ2
    # ==================================================

    rviz = Node(

        package='rviz2',
        executable='rviz2',
        name='rviz2',

        arguments=[
            '-d',
            os.path.join(
                nav2_pkg,
                'rviz',
                'nav2_default_view.rviz'
            )
        ],

        parameters=[{
            'use_sim_time': True
        }],

        output='screen'
    )


    # ==================================================
    # 13. STARTUP SEQUENCE
    # ==================================================

    start_joint_state_broadcaster = RegisterEventHandler(

        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster]
        )
    )

    start_diff_drive_controller = RegisterEventHandler(

        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[diff_drive_controller]
        )
    )

    start_navigation = RegisterEventHandler(

        OnProcessExit(
            target_action=diff_drive_controller,
            on_exit=[navigation]
        )
    )


    # ==================================================
    # 14. LAUNCH DESCRIPTION
    # ==================================================

    return LaunchDescription([

        gazebo,

        robot_state_publisher,

        gazebo_bridge,

        ekf_node,

        slam,

        rviz,

        camera_bridge,

        start_joint_state_broadcaster,

        start_diff_drive_controller,

        start_navigation,

        spawn_robot

    ])