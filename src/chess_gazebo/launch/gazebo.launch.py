import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def spawn_entity(model_name, model_file, x_pos, y_pos, z_pos, roll=0.0, pitch=0.0, yaw=0.0, delay=0.0):
    return TimerAction(
        period=delay,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-world', 'default',
                    '-name', model_name,
                    '-file', model_file,
                    '-x', str(x_pos),
                    '-y', str(y_pos),
                    '-z', str(z_pos),
                    '-R', str(roll),
                    '-P', str(pitch),
                    '-Y', str(yaw),
                ],
            )
        ],
    )


def generate_launch_description():
    world = LaunchConfiguration('world')
    use_gz_gui = LaunchConfiguration('use_gz_gui')
    piece_profile = LaunchConfiguration('piece_profile')
    model_root = os.path.join(get_package_share_directory('chess_gazebo'), 'models', 'models')
    gazebo_resource_path = os.pathsep.join([
        os.path.join(get_package_share_directory('chess_gazebo'), 'models'),
        os.path.dirname(get_package_share_directory('robotiq_2f_gripper_description')),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ])

    declare_world_arg = DeclareLaunchArgument(
        name='world',
        default_value=os.path.join(get_package_share_directory('chess_gazebo'), 'worlds', 'empty_world.world'),
        description='Specify world file'
    )

    declare_use_gz_gui_arg = DeclareLaunchArgument(
        name='use_gz_gui',
        default_value='true',
        description='Launch Gazebo GUI client (gz -g). Disable on systems with GUI GLIBC conflicts.'
    )

    declare_piece_profile_arg = DeclareLaunchArgument(
        name='piece_profile',
        default_value='white_pawns_only',
        description='Piece spawn profile: full | pawns_only | white_pawns_only | test_cylinders (spawns cubes) | none'
    )

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r -s -v4 ', world],
            'on_exit_shutdown': 'true'
        }.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': '-g -v4 '
        }.items(),
        condition=IfCondition(use_gz_gui)
    )

    gazebo_ros_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(get_package_share_directory('chess_gazebo'), 'config', 'gz_bridge.yaml')
        }]
    )

    board_height = 1.02612
    # Board collision top is at +0.01 m in the chessboard model (collision pose z=0.005, size z=0.01).
    # Pawn collision bottom is at model origin, so spawn at board top (plus tiny margin) to avoid sinking.
    piece_height = board_height + 0.0105
    # Add a tiny extra lift for calibration cylinders to avoid visual clipping into the board.
    cylinder_height = piece_height + 0.009

    piece_positions = [
        ('white_rook_a', 'rook_white', 0.132, 0.132, piece_height),
        ('white_knight_b', 'knight_white', 0.094, 0.132, piece_height),
        ('white_bishop_c', 'bishop_white', 0.056, 0.132, piece_height),
        ('white_queen', 'queen_white', 0.018, 0.132, piece_height),
        ('white_king', 'king_white', -0.018, 0.132, piece_height),
        ('white_bishop_f', 'bishop_white', -0.056, 0.132, piece_height),
        ('white_knight_g', 'knight_white', -0.094, 0.132, piece_height),
        ('white_rook_h', 'rook_white', -0.132, 0.132, piece_height),
        ('white_pawn_a', 'pawn_white', 0.132, 0.094, piece_height),
        ('white_pawn_b', 'pawn_white', 0.094, 0.094, piece_height),
        ('white_pawn_c', 'pawn_white', 0.056, 0.094, piece_height),
        ('white_pawn_d', 'pawn_white', 0.018, 0.094, piece_height),
        ('white_pawn_e', 'pawn_white', -0.018, 0.094, piece_height),
        ('white_pawn_f', 'pawn_white', -0.056, 0.094, piece_height),
        ('white_pawn_g', 'pawn_white', -0.094, 0.094, piece_height),
        ('white_pawn_h', 'pawn_white', -0.132, 0.094, piece_height),
        ('black_rook_a', 'rook_black', 0.132, -0.132, piece_height),
        ('black_knight_b', 'knight_black', 0.094, -0.132, piece_height),
        ('black_bishop_c', 'bishop_black', 0.056, -0.132, piece_height),
        ('black_queen', 'queen_black', 0.018, -0.132, piece_height),
        ('black_king', 'king_black', -0.018, -0.132, piece_height),
        ('black_bishop_f', 'bishop_black', -0.056, -0.132, piece_height),
        ('black_knight_g', 'knight_black', -0.094, -0.132, piece_height),
        ('black_rook_h', 'rook_black', -0.132, -0.132, piece_height),
        ('black_pawn_a', 'pawn_black', 0.132, -0.094, piece_height),
        ('black_pawn_b', 'pawn_black', 0.094, -0.094, piece_height),
        ('black_pawn_c', 'pawn_black', 0.056, -0.094, piece_height),
        ('black_pawn_d', 'pawn_black', 0.018, -0.094, piece_height),
        ('black_pawn_e', 'pawn_black', -0.018, -0.094, piece_height),
        ('black_pawn_f', 'pawn_black', -0.056, -0.094, piece_height),
        ('black_pawn_g', 'pawn_black', -0.094, -0.094, piece_height),
        ('black_pawn_h', 'pawn_black', -0.132, -0.094, piece_height),
    ]

    test_cylinder_positions = [
        ('test_cube_a', 'test_cube', 0.132, 0.056, cylinder_height),
        ('test_cube_b', 'test_cube', 0.094, 0.056, cylinder_height),
        ('test_cube_c', 'test_cube', 0.056, 0.056, cylinder_height),
        ('test_cube_d', 'test_cube', 0.018, 0.056, cylinder_height),
        ('test_cube_e', 'test_cube', -0.018, 0.056, cylinder_height),
        ('test_cube_f', 'test_cube', -0.056, 0.056, cylinder_height),
        ('test_cube_g', 'test_cube', -0.094, 0.056, cylinder_height),
        ('test_cube_h', 'test_cube', -0.132, 0.056, cylinder_height),
    ]
    test_pawn_positions = [
        ('white_pawn_a', 'pawn_white', 0.132, 0.094, piece_height),
    ]

    def add_piece_spawns(context):
        profile = piece_profile.perform(context).strip().lower()
        if profile == 'none':
            selected = []
        elif profile == 'test_cylinders':
            selected = test_cylinder_positions + test_pawn_positions
        elif profile == 'pawns_only':
            selected = [piece for piece in piece_positions if '_pawn_' in piece[0]]
        elif profile == 'white_pawns_only':
            selected = [piece for piece in piece_positions if piece[0].startswith('white_pawn_')]
        else:
            selected = piece_positions

        actions = []
        for index, (model_name, model_dir, x_pos, y_pos, z_pos) in enumerate(selected):
            actions.append(
                spawn_entity(
                    model_name,
                    os.path.join(model_root, model_dir, 'model.sdf'),
                    x_pos,
                    y_pos,
                    z_pos,
                    delay=4.0 + (0.15 * index),
                )
            )
        return actions

    ld = LaunchDescription()

    ld.add_action(declare_world_arg)
    ld.add_action(declare_use_gz_gui_arg)
    ld.add_action(declare_piece_profile_arg)
    ld.add_action(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gazebo_resource_path))
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(gazebo_ros_bridge_cmd)

    ld.add_action(OpaqueFunction(function=add_piece_spawns))

    return ld