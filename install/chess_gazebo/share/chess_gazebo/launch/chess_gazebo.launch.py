import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import TimerAction


def generate_launch_description():
    # -------------------------------
    # Launch configuration variables
    # -------------------------------
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_gz_gui = LaunchConfiguration('use_gz_gui')
    piece_profile = LaunchConfiguration('piece_profile')
    x_pos = LaunchConfiguration('x_pos')
    y_pos = LaunchConfiguration('y_pos')
    y_pos_black = LaunchConfiguration('y_pos_black')
    z_pos = LaunchConfiguration('z_pos')
    Y_orient = LaunchConfiguration('Y_orient')
    use_controllers = LaunchConfiguration('use_controllers')

    # -------------------------------
    # Declare the launch arguments
    # -------------------------------
    declare_world_arg = DeclareLaunchArgument(
        name='world',
        default_value=os.path.join(get_package_share_directory('chess_gazebo'), 'worlds', 'empty_world.world'),
        description='Specify world file'
    )

    declare_use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_use_gz_gui_arg = DeclareLaunchArgument(
        name='use_gz_gui',
        default_value='true',
        description='Launch Gazebo GUI client (gz -g).'
    )

    declare_piece_profile_arg = DeclareLaunchArgument(
        name='piece_profile',
        default_value='white_pawns_only',
        description='Piece spawn profile: full | pawns_only | white_pawns_only | test_cylinders | none'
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

    declare_y_pos_black_arg = DeclareLaunchArgument(
        name='y_pos_black',
        default_value='0.4',
        description='Black robot position (y)'
    )

    declare_z_pos_arg = DeclareLaunchArgument(
        name='z_pos',
        default_value='1.02612',
        description='Robot position (z)'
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
    # Include other launch files
    # -------------------------------
    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('chess_gazebo'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world,
            'use_gz_gui': use_gz_gui,
            'piece_profile': piece_profile,
        }.items()
    )

    spawn_robot_cmd = TimerAction(
        period=5.0,  # seconds to wait for Gazebo
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('chess_gazebo'), 'launch', 'spawn.launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'x_pos': x_pos,
                'y_pos': y_pos,
                'y_pos_black': y_pos_black,
                'z_pos': z_pos,
                'Y_orient': Y_orient,
                'use_controllers': use_controllers
            }.items()
        )]
    )

    # -------------------------------
    # Create the launch description
    # -------------------------------
    ld = LaunchDescription()

    # Add launch arguments
    ld.add_action(declare_world_arg)
    ld.add_action(declare_use_sim_time_arg)
    ld.add_action(declare_use_gz_gui_arg)
    ld.add_action(declare_piece_profile_arg)
    ld.add_action(declare_x_pos_arg)
    ld.add_action(declare_y_pos_arg)
    ld.add_action(declare_y_pos_black_arg)
    ld.add_action(declare_z_pos_arg)
    ld.add_action(declare_Y_orient_arg)
    ld.add_action(declare_use_controllers_arg)

    # Add the included launch files
    ld.add_action(gazebo_cmd)
    ld.add_action(spawn_robot_cmd)

    return ld
