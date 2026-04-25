import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch.substitutions import Command

def generate_launch_description():

    # -------------------------------
    # Launch configuration variables
    # -------------------------------
    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pos = LaunchConfiguration('x_pos')
    y_pos = LaunchConfiguration('y_pos')
    y_pos_black = LaunchConfiguration('y_pos_black')
    z_pos = LaunchConfiguration('z_pos')
    Y_orient = LaunchConfiguration('Y_orient')
    use_controllers = LaunchConfiguration('use_controllers')

    # -------------------------------
    # Declare launch arguments
    # -------------------------------
    declare_use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_x_pos_arg = DeclareLaunchArgument(
        name='x_pos',
        default_value='0.0',
        description='Robot position (x)'
    )

    declare_y_pos_arg = DeclareLaunchArgument(
        name='y_pos',
        default_value='-0.4',
        description='Robot position (y)'
    )

    declare_y_pos_arg_black = DeclareLaunchArgument(
        name='y_pos_black',
        default_value='0.4',
        description='Robot position (y)'
    )

    declare_z_pos_arg = DeclareLaunchArgument(
        name='z_pos',
        default_value='1.02612',
        description='Robot position (z) to place it on top of the table'
    )

    declare_Y_orient_arg = DeclareLaunchArgument(
        name='Y_orient',
        default_value='0.0',
        description='Robot orientation (yaw)'
    )

    declare_use_controllers_arg = DeclareLaunchArgument(
        name='use_controllers',
        default_value='true',
        description='Start ros2_control controller spawners'
    )

    # -------------------------------
    # Include robot description launch
    # -------------------------------
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('robot_description'), 'launch', 'description_white.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ros2_control': use_controllers,
            'base_x': x_pos,
            'base_y': '0.0',
            'base_z': z_pos,
            'base_yaw': Y_orient,
        }.items()
    )

    robot_description_launch_black = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('robot_description'), 'launch', 'description_black.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ros2_control': use_controllers,
            'base_x': x_pos,
            'base_y': '0.0',
            'base_z': z_pos,
            'base_yaw': Y_orient,
        }.items()
    )


    robot_controllers_cmd = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(get_package_share_directory('robot_control'), 'launch', 'white_controllers.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_controllers)
	)

    robot_controllers_black_cmd = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			os.path.join(get_package_share_directory('robot_control'), 'launch', 'black_controllers.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(use_controllers)
	)

    # -------------------------------
    # Spawn robot in Gazebo
    # -------------------------------
    # Drive left/right placement from create arguments for deterministic model pose
    # in Gazebo. Keep URDF base_y at 0.0 to avoid double offsets.
    spawn_entity_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        name='urdf_spawner',
        output='screen',
        arguments=[
            '-topic', '/white/robot_description',
            '-x', '0.0',
            '-y', y_pos,
            '-z', '0.0',
            '-Y', '0.0'
        ]
    )

    spawn_black_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        name='urdf_black_spawner',
        output='screen',
        arguments=[
            '-topic', '/black/robot_description',
            '-x', '0.0',
            '-y', y_pos_black,
            '-z', '0.0',
            '-Y', '3.14'
        ]
    )

    # -------------------------------
    # Gazebo ROS bridge for robot
    # -------------------------------
    gazebo_ros_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='robot_ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(get_package_share_directory('chess_gazebo'), 'config', 'bridge.yaml')
        }]
    )

    # twist_stamper_node = Node(
    #     package='twist_stamper',
    #     executable='twist_stamper',
    #     name='twist_stamper',
    #     parameters=[{'use_sim_time': use_sim_time}],
    #     remappings=[
    #         ('cmd_vel_in', '/cmd_vel'),
    #         ('cmd_vel_out', '/ur_white_controller/cmd_vel')
    #     ]
    # )

    # Camera node for puzzle detection
    # camera_node = Node(
    #     package='pick_and_place',
    #     executable='camera_node',
    #     name='camera_node',
    #     output='screen',
    #     parameters=[{'use_sim_time': use_sim_time}]
    # )

    # -------------------------------
    # Create launch description
    # -------------------------------
    ld = LaunchDescription()

    # Add launch arguments
    ld.add_action(declare_use_sim_time_arg)
    ld.add_action(declare_x_pos_arg)
    ld.add_action(declare_y_pos_arg)
    ld.add_action(declare_y_pos_arg_black)
    ld.add_action(declare_z_pos_arg)
    ld.add_action(declare_Y_orient_arg)
    ld.add_action(declare_use_controllers_arg)

    # Add included launches and nodes
    ld.add_action(robot_description_launch)
    ld.add_action(robot_description_launch_black)
    ld.add_action(robot_controllers_cmd)
    ld.add_action(robot_controllers_black_cmd)
    ld.add_action(spawn_entity_cmd)
    ld.add_action(spawn_black_cmd)
    ld.add_action(gazebo_ros_bridge_cmd)
    #ld.add_action(twist_stamper_node)
    #ld.add_action(camera_node)

    return ld