import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit


def generate_launch_description():
    description_pkg_share = get_package_share_directory('robot_description')
    white_controller_yaml = os.path.join(description_pkg_share, 'config', 'controllers_white.yaml')
    black_controller_yaml = os.path.join(description_pkg_share, 'config', 'controllers_black.yaml')

    declare_use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    # White robot controllers
    white_jsb_spawner = ExecuteProcess(
        cmd=[
            '/opt/ros/jazzy/lib/controller_manager/spawner',
            'joint_state_broadcaster',
            '--controller-manager', '/white/controller_manager',
            '--controller-manager-timeout', '20',
            '--param-file', white_controller_yaml,
            '--ros-args',
            '-r', '__node:=joint_state_broadcaster_spawner',
            '-r', '__ns:=/white',
        ],
        output='screen',
    )

    white_arm_controller_spawner = ExecuteProcess(
        cmd=[
            '/opt/ros/jazzy/lib/controller_manager/spawner',
            'arm_controller',
            '--controller-manager', '/white/controller_manager',
            '--controller-manager-timeout', '20',
            '--param-file', white_controller_yaml,
            '--ros-args',
            '-r', '__node:=arm_controller_spawner',
            '-r', '__ns:=/white',
        ],
        output='screen',
    )

    # Black robot controllers
    black_jsb_spawner = ExecuteProcess(
        cmd=[
            '/opt/ros/jazzy/lib/controller_manager/spawner',
            'joint_state_broadcaster',
            '--controller-manager', '/black/controller_manager',
            '--controller-manager-timeout', '20',
            '--param-file', black_controller_yaml,
            '--ros-args',
            '-r', '__node:=joint_state_broadcaster_spawner',
            '-r', '__ns:=/black',
        ],
        output='screen',
    )

    black_arm_controller_spawner = ExecuteProcess(
        cmd=[
            '/opt/ros/jazzy/lib/controller_manager/spawner',
            'arm_controller',
            '--controller-manager', '/black/controller_manager',
            '--controller-manager-timeout', '20',
            '--param-file', black_controller_yaml,
            '--ros-args',
            '-r', '__node:=arm_controller_spawner',
            '-r', '__ns:=/black',
        ],
        output='screen',
    )

    # Register event handlers to start arm controllers after joint_state_broadcaster
    delayed_white_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=white_jsb_spawner,
            on_exit=[white_arm_controller_spawner]
        )
    )

    delayed_black_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=black_jsb_spawner,
            on_exit=[black_arm_controller_spawner]
        )
    )

    delayed_controller_start = TimerAction(
        period=10.0,
        actions=[
            white_jsb_spawner,
            delayed_white_controllers,
            black_jsb_spawner,
            delayed_black_controllers,
        ]
    )

    ld = LaunchDescription()

    # Add arguments
    ld.add_action(declare_use_sim_time_arg)

    # Start controllers after Gazebo has initialized the controller managers.
    ld.add_action(delayed_controller_start)

    return ld
