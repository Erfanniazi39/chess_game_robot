import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _spawn_robot_in_gazebo(robot_name, robot_namespace, delay=0.0):
    """Spawn a robot in Gazebo using the robot_description from the given namespace."""
    return TimerAction(
        period=delay,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-world', 'default',
                    '-name', robot_name,
                    '-string', '''sed 's|<robot|<robot xmlns:xacro="http://www.ros.org/wiki/xacro"|' \
                                 <(ros2 param get /%s/robot_state_publisher robot_description \
                                 | grep -oP '(?<="value": ").*(?="$)' | sed 's/\\\\"/"/g')''' % robot_namespace,
                    '-x', '0',
                    '-y', '0',
                    '-z', '1.1',
                ],
            )
        ],
    )


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_description')
    
    # Include the description.launch.py which starts robot_state_publishers for both robots
    description_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Spawn white robot in Gazebo (1.5 second delay to allow description to load)
    spawn_white_cmd = _spawn_robot_in_gazebo(
        robot_name='ur3_white',
        robot_namespace='white',
        delay=1.5
    )

    # Spawn black robot in Gazebo (3.0 second delay)
    spawn_black_cmd = _spawn_robot_in_gazebo(
        robot_name='ur3_black',
        robot_namespace='black',
        delay=3.0
    )

    ld = LaunchDescription()
    ld.add_action(description_cmd)
    ld.add_action(spawn_white_cmd)
    ld.add_action(spawn_black_cmd)

    return ld
