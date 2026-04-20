import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _rsp_node(namespace, prefix, xyz, rpy, controller_yaml):
    pkg_share = get_package_share_directory('robot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'ur3.urdf.xacro')

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' prefix:=', prefix,
            ' controller_ns:=', namespace,
            ' parent:=world',
            ' xyz:="', xyz, '"',
            ' rpy:="', rpy, '"',
            ' controllers_file:=', controller_yaml,
        ]),
        value_type=str,
    )

    return Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_description')

    white_controller_yaml = os.path.join(pkg_share, 'config', 'controllers_white.yaml')
    black_controller_yaml = os.path.join(pkg_share, 'config', 'controllers_black.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        _rsp_node(
            namespace='white',
            prefix='white_',
            xyz='0 0 0',
            rpy='0 0 0',
            controller_yaml=white_controller_yaml,
        ),

        _rsp_node(
            namespace='black',
            prefix='black_',
            xyz='0 0 0',
            rpy='0 0 0',
            controller_yaml=black_controller_yaml,
        ),
    ])
