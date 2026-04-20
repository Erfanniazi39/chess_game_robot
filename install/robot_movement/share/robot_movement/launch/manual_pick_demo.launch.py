from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node



def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    down_distance = LaunchConfiguration('down_distance')
    down_min_z = LaunchConfiguration('down_min_z')
    move_down_after_xy = LaunchConfiguration('move_down_after_xy')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock',
    )

    declare_down_distance = DeclareLaunchArgument(
        'down_distance',
        default_value='0.012',
        description='How far to descend in meters after reaching target XY',
    )

    declare_down_min_z = DeclareLaunchArgument(
        'down_min_z',
        default_value='0.04',
        description='Absolute minimum allowed world Z during descend',
    )

    declare_move_down_after_xy = DeclareLaunchArgument(
        'move_down_after_xy',
        default_value='true',
        description='Enable/disable descend motion after XY move',
    )

    manual_pick_node = Node(
        package='robot_movement',
        executable='manual_pick_demo',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'down_distance': down_distance},
            {'down_min_z': down_min_z},
            {'move_down_after_xy': move_down_after_xy},
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_down_distance,
        declare_down_min_z,
        declare_move_down_after_xy,
        manual_pick_node,
    ])
