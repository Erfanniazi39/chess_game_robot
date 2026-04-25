from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def _create_controller_spawner_group(namespace, controller_names):
    """Create a group of controller spawner nodes for a given namespace."""
    spawners = []
    
    for i, controller_name in enumerate(controller_names):
        spawners.append(
            Node(
                package='controller_manager',
                executable='spawner',
                namespace=namespace,
                name=f'{controller_name}_spawner',
                arguments=[controller_name, '--controller-manager-timeout', '20'],
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            )
        )
    
    return spawners


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    # White robot controllers
    white_jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace='white',
        name='joint_state_broadcaster_spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '20'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    white_arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace='white',
        name='arm_controller_spawner',
        arguments=['arm_controller', '--controller-manager-timeout', '20'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    white_gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace='white',
        name='gripper_controller_spawner',
        arguments=['gripper_controller', '--controller-manager-timeout', '20'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # Black robot controllers
    black_jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace='black',
        name='joint_state_broadcaster_spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '20'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    black_arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace='black',
        name='arm_controller_spawner',
        arguments=['arm_controller', '--controller-manager-timeout', '20'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    black_gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace='black',
        name='gripper_controller_spawner',
        arguments=['gripper_controller', '--controller-manager-timeout', '20'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # Register event handlers to start arm and gripper controllers after joint_state_broadcaster
    delayed_white_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=white_jsb_spawner,
            on_exit=[white_arm_controller_spawner, white_gripper_controller_spawner]
        )
    )

    delayed_black_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=black_jsb_spawner,
            on_exit=[black_arm_controller_spawner, black_gripper_controller_spawner]
        )
    )

    ld = LaunchDescription()

    # Add arguments
    ld.add_action(declare_use_sim_time_arg)

    # Start white robot controllers
    ld.add_action(white_jsb_spawner)
    ld.add_action(delayed_white_controllers)

    # Start black robot controllers
    ld.add_action(black_jsb_spawner)
    ld.add_action(delayed_black_controllers)

    return ld
