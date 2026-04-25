from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    launch_moveit = LaunchConfiguration("launch_moveit")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock",
    )

    declare_launch_moveit = DeclareLaunchArgument(
        "launch_moveit",
        default_value="true",
        description="Launch move_group and RViz together with the demo",
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("chess_moveit"), "launch", "moveit.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "use_rviz": "true",
        }.items(),
        condition=IfCondition(launch_moveit),
    )

    cartesian_demo = Node(
        package="chess_moveit",
        executable="cartesian_pick_demo.py",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"piece_x": 0.132},
            {"piece_y": 0.094},
            {"piece_z": 1.036},
            {"approach_height": 0.08},
            {"lift_height": 0.10},
        ],
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_launch_moveit,
            moveit_launch,
            cartesian_demo,
        ]
    )
