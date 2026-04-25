from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():

	# Create the launch configuration variables
	use_sim_time = LaunchConfiguration('use_sim_time')

	# Declare the launch arguments
	declare_use_sim_time_arg = DeclareLaunchArgument(
		name='use_sim_time',
		default_value='false',
		description='Use simulation (Gazebo) clock if true'
	)

	# Declare the launch nodes (in 'black' namespace)
	joint_state_broadcaster_spawner_cmd = Node(
		package="controller_manager",
		executable="spawner",
		name='joint_state_broadcaster',
		namespace='black',
		arguments=['joint_state_broadcaster',
				   '--controller-manager', '/black/controller_manager',
				   '--controller-manager-timeout', '20'],
		parameters=[{'use_sim_time': use_sim_time}]
	)

	ur3_controller_spawner_cmd = Node(
		package="controller_manager",
		executable="spawner",
		name='ur_black_controller',
		namespace='black',
		arguments=['ur_black_controller',
				   '--controller-manager', '/black/controller_manager'],
		parameters=[{'use_sim_time': use_sim_time}]
	)

	gripper_controller_spawner_cmd = Node(
		package="controller_manager",
		executable="spawner",
		name='gripper_controller',
		namespace='black',
		arguments=['gripper_controller',
				   '--controller-manager', '/black/controller_manager'],
		parameters=[{'use_sim_time': use_sim_time}]
	)

	# Create the launch description and populate
	ld = LaunchDescription()

	# Declare the launch options
	ld.add_action(declare_use_sim_time_arg)

	# Add the actions to launch all of the files and nodes
	ld.add_action(joint_state_broadcaster_spawner_cmd)
	ld.add_action(ur3_controller_spawner_cmd)
	ld.add_action(gripper_controller_spawner_cmd)
	
	return ld
