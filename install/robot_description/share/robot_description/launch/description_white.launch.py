import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

def generate_launch_description():

	xacro_file = os.path.join(get_package_share_directory('robot_description'), 'urdf', 'ur_white.urdf.xacro')

	# Create the launch configuration variables
	use_sim_time = LaunchConfiguration('use_sim_time')
	use_ros2_control = LaunchConfiguration('use_ros2_control')
	base_x = LaunchConfiguration('base_x')
	base_y = LaunchConfiguration('base_y')
	base_z = LaunchConfiguration('base_z')
	base_yaw = LaunchConfiguration('base_yaw')

	# Declare the launch arguments
	declare_use_sim_time_arg = DeclareLaunchArgument(
		name='use_sim_time',
		default_value='false',
		description='Use simulation (Gazebo) clock if true'
	)

	declare_use_ros2_control_arg = DeclareLaunchArgument(
		name='use_ros2_control',
		default_value='true',
		description='Enable ros2_control tags in robot description'
	)

	declare_base_x_arg = DeclareLaunchArgument(
		name='base_x',
		default_value='0.0',
		description='world->base_link x'
	)

	declare_base_y_arg = DeclareLaunchArgument(
		name='base_y',
		default_value='0.0',
		description='world->base_link y'
	)

	declare_base_z_arg = DeclareLaunchArgument(
		name='base_z',
		default_value='0.0',
		description='world->base_link z'
	)

	declare_base_yaw_arg = DeclareLaunchArgument(
		name='base_yaw',
		default_value='0.0',
		description='world->base_link yaw'
	)

	# Declare the launch nodes
	robot_state_publisher_cmd = Node(
		package='robot_state_publisher',
		executable='robot_state_publisher',
		name='ur_white_robot_state_publisher',
		namespace='white',
		output='screen',
		parameters=[
			# This only publishes TF from robot_description.
			# If no node publishes /joint_states, the UR3 will stay static.
			{'robot_description': ParameterValue(
				Command([
					'xacro ', xacro_file,
					' use_ros2_control:=', use_ros2_control,
					' base_x:=', base_x,
					' base_y:=', base_y,
					' base_z:=', base_z,
					' base_yaw:=', base_yaw,
				]),
				value_type=str
			)},
			{'use_sim_time': use_sim_time},
			# Accept joint updates even if simulation time jumps backward after reset/relaunch.
			{'ignore_timestamp': True},
			{'publish_frequency': 50.0},
			# Potential movement issue:
			# 'transient_local' on the subscriber may not match a 'volatile' /joint_states publisher.
			# If QoS is incompatible, robot_state_publisher receives no joint updates and the arm won't move.
			{'qos_overrides': {
				'/joint_states': {
					'subscription': {
						'reliability': 'reliable',
						'durability': 'transient_local',
						'history': 'keep_last',
						'depth': 20,
					}
				}
			}},
		]
	)

	# Create the launch description and populate
	ld = LaunchDescription()

	# Declare the launch options
	ld.add_action(declare_use_sim_time_arg)
	ld.add_action(declare_use_ros2_control_arg)
	ld.add_action(declare_base_x_arg)
	ld.add_action(declare_base_y_arg)
	ld.add_action(declare_base_z_arg)
	ld.add_action(declare_base_yaw_arg)

	# Add the actions to launch all of the nodes
	ld.add_action(robot_state_publisher_cmd)

	return ld