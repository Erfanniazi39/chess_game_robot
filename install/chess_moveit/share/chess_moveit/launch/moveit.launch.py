import os
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(package_name, relative_path):
    package_path = get_package_share_directory(package_name)
    absolute_path = os.path.join(package_path, relative_path)
    with open(absolute_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    base_x = LaunchConfiguration("base_x")
    base_y = LaunchConfiguration("base_y")
    base_z = LaunchConfiguration("base_z")
    base_yaw = LaunchConfiguration("base_yaw")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock",
    )

    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz with MoveIt config",
    )

    declare_base_x = DeclareLaunchArgument(
        "base_x",
        default_value="0.0",
        description="world->base_link x",
    )

    declare_base_y = DeclareLaunchArgument(
        "base_y",
        default_value="0.4",
        description="world->base_link y",
    )

    declare_base_z = DeclareLaunchArgument(
        "base_z",
        default_value="1.02612",
        description="world->base_link z",
    )

    declare_base_yaw = DeclareLaunchArgument(
        "base_yaw",
        default_value="0.0",
        description="world->base_link yaw",
    )

    robot_description_pkg = "robot_description"
    chess_moveit_pkg = "chess_moveit"

    xacro_file = os.path.join(
        get_package_share_directory(robot_description_pkg),
        "urdf",
        "ur_white.urdf.xacro",
    )

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ", xacro_file,
                " use_ros2_control:=true",
                " base_x:=", base_x,
                " base_y:=", base_y,
                " base_z:=", base_z,
                " base_yaw:=", base_yaw,
            ]),
            value_type=str,
        )
    }

    srdf_path = os.path.join(
        get_package_share_directory(chess_moveit_pkg),
        "config",
        "ur_white.srdf",
    )
    with open(srdf_path, "r", encoding="utf-8") as f:
        robot_description_semantic = {"robot_description_semantic": f.read()}

    robot_description_kinematics = {
        "robot_description_kinematics": load_yaml(chess_moveit_pkg, "config/kinematics.yaml")
    }

    robot_description_planning = load_yaml(chess_moveit_pkg, "config/joint_limits.yaml")

    planning_pipeline = load_yaml(chess_moveit_pkg, "config/ompl_planning.yaml")
    planning_pipeline_config = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": planning_pipeline,
    }

    trajectory_execution = load_yaml(chess_moveit_pkg, "config/moveit_controllers.yaml")

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipeline_config,
            trajectory_execution,
            planning_scene_monitor_parameters,
        ],
    )

    rviz_config_file = os.path.join(
        get_package_share_directory(chess_moveit_pkg),
        "config",
        "moveit.rviz",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            {"use_sim_time": True},
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipeline_config,
        ],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_use_rviz,
            declare_base_x,
            declare_base_y,
            declare_base_z,
            declare_base_yaw,
            move_group_node,
            rviz_node,
        ]
    )
