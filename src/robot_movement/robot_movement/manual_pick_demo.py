#!/usr/bin/env python3
import copy
import time
from typing import Dict, List, Optional, Sequence

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


ARM_JOINTS = [
    'ur_white_shoulder_pan_joint',
    'ur_white_shoulder_lift_joint',
    'ur_white_elbow_joint',
    'ur_white_wrist_1_joint',
    'ur_white_wrist_2_joint',
    'ur_white_wrist_3_joint',
]


# ros2 launch chess_gazebo chess_gazebo.launch.py use_sim_time:=true x_pos:=0.0 y_pos:=0.4 Y_orient:=0.0
# ros2 launch chess_moveit moveit.launch.py use_sim_time:=true use_rviz:=false base_x:=0.0 base_y:=0.4 base_z:=1.02612 base_yaw:=0.0
# ros2 run robot_movement manual_pick_demo --ros-args -p use_sim_time:=true -p target_x:=0.132 -p target_y:=0.094 -p spawn_x:=0.0 -p spawn_y:=0.0 -p spawn_yaw:=0.0



class ManualPickDemo(Node):
    def __init__(self):
        super().__init__('robot_movement_manual_pick_demo')

        self.declare_parameter('robot_namespace', 'white')
        self.declare_parameter('arm_controller', 'ur_white_controller')
        self.declare_parameter('gripper_controller', 'gripper_controller')
        self.declare_parameter('joint_states_topic', '')
        self.declare_parameter('group_name', 'ur_white_arm')
        self.declare_parameter('ik_link_name', 'ur_white_tool0')
        self.declare_parameter('ik_frame_id', 'world')
        self.declare_parameter('use_moveit_services', False)
        self.declare_parameter('direct_joint_positions', [0.35, -1.35, 1.75, -1.95, -1.57, 0.35])
        self.declare_parameter('direct_motion_sec', 3.0)

        # Initial arm configuration.
        self.declare_parameter('initial_joint_positions', [0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
        self.declare_parameter('use_pre_rotate', False)
        self.declare_parameter('pre_rotate_joint_positions', [-1.57, -1.45, 1.95, -2.08, -1.57, 0.0])

        # Target position in IK frame (world by default, so values are world coordinates).
        self.declare_parameter('target_x', 0.132)
        self.declare_parameter('target_y', 0.094)

        # If false, use target_top_z directly in IK frame.
        self.declare_parameter('xy_only_keep_current_z', True)
        self.declare_parameter('fallback_to_current_z_on_ik_fail', False)
        self.declare_parameter('move_down_after_xy', True)
        # Descend amount in meters after reaching target XY.
        # Reduce this value (e.g. 0.08 -> 0.02) if the robot goes down too much.
        self.declare_parameter('down_distance', 0.068)
        # Absolute floor in world Z; robot will never descend below this value.
        self.declare_parameter('down_min_z', 0.98)
        self.declare_parameter('move_to_top_after_xy', False)
        self.declare_parameter('target_top_z', 0.32)

        self.declare_parameter('initial_motion_sec', 4.5)
        self.declare_parameter('pre_rotate_motion_sec', 3.0)
        self.declare_parameter('xy_motion_sec', 3.0)
        self.declare_parameter('down_motion_sec', 2.0)
        self.declare_parameter('xy_segments', 30)
        self.declare_parameter('motion_duration_scale', 1.0)
        self.declare_parameter('trajectory_min_step_sec', 0.02)
        self.declare_parameter('xy_z_lock_tolerance', 0.005)
        self.declare_parameter('top_motion_sec', 2.5)
        self.declare_parameter('cartesian_velocity_scaling', 0.25)
        self.declare_parameter('cartesian_acceleration_scaling', 0.12)
        self.declare_parameter('action_server_wait_sec', 30.0)
        self.declare_parameter('controller_settle_sec', 3.0)
        self.declare_parameter('joint_state_timeout_sec', 20.0)
        self.declare_parameter('tf_timeout_sec', 20.0)
        self.declare_parameter('ik_timeout_sec', 2.0)
        self.declare_parameter('result_timeout_margin_sec', 10.0)
        self.declare_parameter('arm_result_wait_sec', 120.0)
        self.declare_parameter('cartesian_result_wait_sec', 180.0)
        self.declare_parameter('gripper_result_wait_sec', 60.0)
        self.declare_parameter('arm_reach_wait_sec', 300.0)
        self.declare_parameter('cartesian_reach_wait_sec', 600.0)
        self.declare_parameter('gripper_reach_wait_sec', 120.0)
        self.declare_parameter('trajectory_start_delay_sec', 0.2)
        self.declare_parameter('arm_success_position_tolerance_rad', 0.03)
        self.declare_parameter('goal_retry_count', 8)
        self.declare_parameter('goal_retry_interval_sec', 0.5)
        self.declare_parameter('gripper_open_position', 0.55)
        self.declare_parameter('gripper_close_position', 0.66)
        self.declare_parameter('gripper_close_stage1_position', 0.60)
        self.declare_parameter('gripper_open_motion_sec', 1.5)
        self.declare_parameter('gripper_close_motion_sec', 3.0)
        self.declare_parameter('gripper_close_stage1_motion_sec', 1.5)
        self.declare_parameter('gripper_close_stage_delay_sec', 0.3)
        self.declare_parameter('post_grasp_lift_distance', 0.10)
        self.declare_parameter('post_grasp_lift_motion_sec', 2.0)
        self.declare_parameter('place_after_pick', True)
        self.declare_parameter('place_target_y', 0.056)
        self.declare_parameter('place_motion_sec', 2.0)
        self.declare_parameter('place_down_distance', 0.068)
        self.declare_parameter('place_down_min_z', 0.98)
        self.declare_parameter('place_down_motion_sec', 2.0)
        self.declare_parameter('release_after_place', True)
        self.declare_parameter('pre_grasp_delay_sec', 0.6)
        self.declare_parameter('scene_settle_sec', 8.0)
        self.declare_parameter('post_motion_settle_sec', 0.5)

        robot_namespace = str(self.get_parameter('robot_namespace').value).strip('/')
        arm_controller = str(self.get_parameter('arm_controller').value)
        gripper_controller = str(self.get_parameter('gripper_controller').value)
        joint_states_topic = str(self.get_parameter('joint_states_topic').value).strip()

        if arm_controller == 'ur_white_controller' and robot_namespace == 'black':
            arm_controller = 'ur_black_controller'
        elif arm_controller == 'ur_black_controller' and robot_namespace == 'white':
            arm_controller = 'ur_white_controller'

        if not joint_states_topic:
            if robot_namespace:
                joint_states_topic = f'/{robot_namespace}/joint_states'
            else:
                joint_states_topic = '/joint_states'

        # Support both absolute and relative controller names.
        if not arm_controller.startswith('/'):
            if robot_namespace:
                arm_controller = f'/{robot_namespace}/{arm_controller}'
            else:
                arm_controller = f'/{arm_controller}'
        if not gripper_controller.startswith('/'):
            if robot_namespace:
                gripper_controller = f'/{robot_namespace}/{gripper_controller}'
            else:
                gripper_controller = f'/{gripper_controller}'

        if robot_namespace == 'black':
            self._arm_joints = [name.replace('ur_white_', 'ur_black_') for name in ARM_JOINTS]
        else:
            self._arm_joints = list(ARM_JOINTS)

        self._joint_state: Optional[JointState] = None
        self._joint_state_sub = self.create_subscription(
            JointState,
            joint_states_topic,
            self._joint_state_cb,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f'Subscribing to joint states on {joint_states_topic}')

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self._cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self._arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            f'{arm_controller}/follow_joint_trajectory',
        )
        # Gripper action client for close/open commands.
        self._gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            f'{gripper_controller}/follow_joint_trajectory',
        )

    @staticmethod
    def _duration_to_msg(seconds: float) -> Duration:
        msg = Duration()
        msg.sec = int(seconds)
        msg.nanosec = int((seconds - int(seconds)) * 1e9)
        return msg

    def _trajectory_start_stamp(self) -> Time:
        delay_sec = float(self.get_parameter('trajectory_start_delay_sec').value)
        return self.get_clock().now() + rclpy.duration.Duration(seconds=max(delay_sec, 0.0))

    @staticmethod
    def _duration_to_seconds(duration: Duration) -> float:
        return float(duration.sec) + (float(duration.nanosec) * 1e-9)

    def _scaled_motion_sec(self, duration_sec: float) -> float:
        scale = max(float(self.get_parameter('motion_duration_scale').value), 0.1)
        return max(duration_sec * scale, 0.2)

    def _normalize_trajectory_points(
        self,
        points: Sequence[JointTrajectoryPoint],
        joint_count: int,
        default_step_sec: Optional[float] = None,
    ) -> List[JointTrajectoryPoint]:
        if default_step_sec is None:
            default_step_sec = max(float(self.get_parameter('trajectory_min_step_sec').value), 0.005)

        normalized: List[JointTrajectoryPoint] = []
        last_time_sec = 0.0

        for index, point in enumerate(points):
            pt = copy.deepcopy(point)
            point_time_sec = self._duration_to_seconds(pt.time_from_start)

            # Enforce strictly increasing timing; zero/duplicate times can stall JTC execution.
            min_next_time = max(last_time_sec + default_step_sec, default_step_sec)
            if point_time_sec < min_next_time:
                point_time_sec = min_next_time
            pt.time_from_start = self._duration_to_msg(point_time_sec)
            last_time_sec = point_time_sec

            if len(pt.velocities) not in (0, joint_count):
                pt.velocities = []
            if len(pt.accelerations) not in (0, joint_count):
                pt.accelerations = []

            normalized.append(pt)

        if not normalized:
            raise ValueError('Trajectory has no points to normalize')

        return normalized

    def _joint_state_cb(self, msg: JointState):
        self._joint_state = msg

    def _spin_for(self, duration_sec: float):
        end = time.monotonic() + max(duration_sec, 0.0)
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def _send_goal_with_retries(self, client: ActionClient, goal: FollowJointTrajectory.Goal, label: str):
        retry_count = max(int(self.get_parameter('goal_retry_count').value), 1)
        retry_interval_sec = max(float(self.get_parameter('goal_retry_interval_sec').value), 0.1)

        for attempt in range(1, retry_count + 1):
            send_future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
            if not send_future.done():
                self.get_logger().warn(
                    f'{label} goal attempt {attempt}/{retry_count}: timed out waiting for acceptance'
                )
                self._spin_for(retry_interval_sec)
                continue

            goal_handle = send_future.result()
            if goal_handle is None:
                self.get_logger().warn(
                    f'{label} goal attempt {attempt}/{retry_count}: no goal handle returned'
                )
                self._spin_for(retry_interval_sec)
                continue

            if not goal_handle.accepted:
                self.get_logger().warn(
                    f'{label} goal attempt {attempt}/{retry_count}: goal rejected (controller may still be activating)'
                )
                self._spin_for(retry_interval_sec)
                continue

            if attempt > 1:
                self.get_logger().info(f'{label} goal accepted on retry {attempt}/{retry_count}')
            return goal_handle

        self.get_logger().error(f'{label} trajectory goal was not accepted after {retry_count} attempts')
        return None

    def _wait_for_interfaces(self) -> bool:
        wait_sec = float(self.get_parameter('action_server_wait_sec').value)
        use_moveit_services = bool(self.get_parameter('use_moveit_services').value)
        if use_moveit_services:
            if not self._ik_client.wait_for_service(timeout_sec=wait_sec):
                self.get_logger().error('/compute_ik service not available')
                return False
            if not self._cartesian_client.wait_for_service(timeout_sec=wait_sec):
                self.get_logger().error('/compute_cartesian_path service not available')
                return False
        else:
            self.get_logger().info('MoveIt services disabled; running direct-joint mode')
        if not self._arm_client.wait_for_server(timeout_sec=wait_sec):
            self.get_logger().error('Arm action server not available')
            return False
        if not self._gripper_client.wait_for_server(timeout_sec=wait_sec):
            self.get_logger().error('Gripper action server not available')
            return False

        timeout_sec = float(self.get_parameter('joint_state_timeout_sec').value)
        start = time.monotonic()
        while self._joint_state is None and (time.monotonic() - start) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self._joint_state is None:
            self.get_logger().error('No /joint_states received')
            return False

        tf_timeout_sec = float(self.get_parameter('tf_timeout_sec').value)
        tf_start = time.monotonic()
        while (time.monotonic() - tf_start) < tf_timeout_sec:
            try:
                self._tf_buffer.lookup_transform('world', 'base_link', Time())
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        else:
            self.get_logger().error('Timed out waiting for TF transform world->base_link')
            return False

        settle_sec = float(self.get_parameter('controller_settle_sec').value)
        if settle_sec > 0.0:
            self.get_logger().info(f'Waiting {settle_sec:.1f}s for controllers to settle')
            self._spin_for(settle_sec)

        return True

    def _joint_map(self) -> Dict[str, float]:
        if self._joint_state is None:
            return {}
        return {name: pos for name, pos in zip(self._joint_state.name, self._joint_state.position)}

    def _current_arm_positions(self) -> Optional[List[float]]:
        joint_map = self._joint_map()
        if not joint_map:
            return None

        positions = []
        for joint_name in self._arm_joints:
            if joint_name not in joint_map:
                return None
            positions.append(float(joint_map[joint_name]))
        return positions

    def _max_joint_position_error(self, joint_names: Sequence[str], target_positions: Sequence[float]) -> Optional[float]:
        joint_map = self._joint_map()
        if not joint_map:
            return None

        errors: List[float] = []
        for name, target in zip(joint_names, target_positions):
            if name not in joint_map:
                return None
            errors.append(abs(float(target) - float(joint_map[name])))

        if not errors:
            return None
        return max(errors)

    def _wait_until_joint_target(
        self,
        result_future,
        joint_names: Sequence[str],
        target_positions: Sequence[float],
        tolerance: float,
        timeout_sec: float,
        label: str,
    ) -> bool:
        start = time.monotonic()
        while (time.monotonic() - start) < max(timeout_sec, 1.0):
            rclpy.spin_once(self, timeout_sec=0.1)

            if result_future.done():
                result = result_future.result()
                if result is not None and result.status == 4:
                    return True

                max_error = self._max_joint_position_error(joint_names, target_positions)
                if max_error is not None and max_error <= tolerance:
                    self.get_logger().warn(
                        f'{label} action finished with non-success status but target is reached (error={max_error:.4f})'
                    )
                    return True

                status = 'none' if result is None else result.status
                self.get_logger().error(f'{label} trajectory failed, status={status}')
                return False

            max_error = self._max_joint_position_error(joint_names, target_positions)
            if max_error is not None and max_error <= tolerance:
                self.get_logger().info(f'{label} reached target by position check (error={max_error:.4f})')
                return True

        max_error = self._max_joint_position_error(joint_names, target_positions)
        if max_error is None:
            self.get_logger().error(f'{label} timeout while waiting for target (joint state unavailable)')
            return False

        self.get_logger().error(
            f'{label} timeout while waiting for target; max joint error={max_error:.4f} rad '
            f'(tolerance={tolerance:.4f})'
        )
        return False

    def _send_arm_joint_target(self, target_positions: Sequence[float], duration_sec: float, description: str) -> bool:
        current_positions = self._current_arm_positions()
        if current_positions is None:
            self.get_logger().error('Current arm joint states are incomplete')
            return False

        self.get_logger().info(f'Moving arm: {description}')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = list(self._arm_joints)

        target_point = JointTrajectoryPoint()
        target_point.positions = list(target_positions)
        target_point.time_from_start = self._duration_to_msg(duration_sec)

        goal.trajectory.points = self._normalize_trajectory_points(
            [target_point],
            len(goal.trajectory.joint_names),
        )

        goal_handle = self._send_goal_with_retries(self._arm_client, goal, 'Arm')
        if goal_handle is None:
            return False

        result_future = goal_handle.get_result_async()
        success_tol = float(self.get_parameter('arm_success_position_tolerance_rad').value)
        reach_wait_sec = float(self.get_parameter('arm_reach_wait_sec').value)
        return self._wait_until_joint_target(
            result_future,
            self._arm_joints,
            target_positions,
            success_tol,
            reach_wait_sec,
            'Arm',
        )

    def _current_robot_state(self) -> RobotState:
        state = RobotState()
        if self._joint_state is not None:
            state.joint_state = self._joint_state
        return state

    def _send_gripper_command(self, position: float, duration_sec: float, description: str) -> bool:
        """Send gripper command. Position: 0.0=open, 0.4-0.7=close."""
        self.get_logger().info(f'Gripper: {description} (position={position:.2f})')
        
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = ['finger_joint']
        
        target_point = JointTrajectoryPoint()
        target_point.positions = [position]
        target_point.time_from_start = self._duration_to_msg(duration_sec)
        
        goal.trajectory.points = self._normalize_trajectory_points(
            [target_point],
            len(goal.trajectory.joint_names),
        )

        goal_handle = self._send_goal_with_retries(self._gripper_client, goal, 'Gripper')
        if goal_handle is None:
            return False
        
        result_future = goal_handle.get_result_async()
        gripper_wait_sec = float(self.get_parameter('gripper_reach_wait_sec').value)
        return self._wait_until_joint_target(
            result_future,
            ['finger_joint'],
            [position],
            0.02,
            gripper_wait_sec,
            'Gripper',
        )

    def _current_ee_pose(self, frame_id: str, link_name: str) -> Optional[Pose]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(frame_id, link_name, Time())
        except Exception as exc:
            self.get_logger().error(f'TF lookup failed for {frame_id}->{link_name}: {exc}')
            return None

        pose = Pose()
        pose.position.x = tf_msg.transform.translation.x
        pose.position.y = tf_msg.transform.translation.y
        pose.position.z = tf_msg.transform.translation.z
        pose.orientation = tf_msg.transform.rotation
        return pose

    def _log_world_base_transform(self):
        try:
            tf_msg = self._tf_buffer.lookup_transform('world', 'base_link', Time())
            t = tf_msg.transform.translation
            self.get_logger().info(
                f'World->base_link translation: x={t.x:.3f}, y={t.y:.3f}, z={t.z:.3f}'
            )
        except Exception as exc:
            self.get_logger().warn(f'Could not read world->base_link transform: {exc}')

    def _compute_ik(self, group_name: str, link_name: str, frame_id: str, target_pose: Pose) -> Optional[List[float]]:
        req = GetPositionIK.Request()
        req.ik_request.group_name = group_name
        req.ik_request.ik_link_name = link_name
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header = Header(frame_id=frame_id)
        req.ik_request.pose_stamped.pose = target_pose
        req.ik_request.robot_state = self._current_robot_state()
        req.ik_request.avoid_collisions = False

        timeout = Duration()
        timeout_sec = float(self.get_parameter('ik_timeout_sec').value)
        timeout.sec = int(timeout_sec)
        timeout.nanosec = int((timeout_sec - int(timeout_sec)) * 1e9)
        req.ik_request.timeout = timeout

        future = self._ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=max(timeout_sec + 1.0, 3.0))
        if not future.done():
            self.get_logger().error('/compute_ik call timed out')
            return None

        result = future.result()
        if result is None or result.error_code.val != MoveItErrorCodes.SUCCESS:
            code = 'none' if result is None else result.error_code.val
            self.get_logger().error(f'IK failed with code {code}')
            return None

        pos_map = {n: p for n, p in zip(result.solution.joint_state.name, result.solution.joint_state.position)}
        try:
            return [float(pos_map[name]) for name in self._arm_joints]
        except KeyError as exc:
            self.get_logger().error(f'IK solution missing arm joint: {exc}')
            return None

    def _send_arm_trajectory(self, joint_names: Sequence[str], points: Sequence[JointTrajectoryPoint], description: str) -> bool:
        self.get_logger().info(f'Moving arm: {description}')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = list(joint_names)
        goal.trajectory.points = self._normalize_trajectory_points(
            list(points),
            len(goal.trajectory.joint_names),
        )

        goal_handle = self._send_goal_with_retries(self._arm_client, goal, 'Arm Cartesian')
        if goal_handle is None:
            return False

        result_future = goal_handle.get_result_async()
        if not goal.trajectory.points:
            self.get_logger().error('Cartesian trajectory has no points to execute')
            return False

        last_point = goal.trajectory.points[-1]
        success_tol = float(self.get_parameter('arm_success_position_tolerance_rad').value)
        cart_wait_sec = float(self.get_parameter('cartesian_reach_wait_sec').value)
        return self._wait_until_joint_target(
            result_future,
            goal.trajectory.joint_names,
            last_point.positions,
            success_tol,
            cart_wait_sec,
            'Arm Cartesian',
        )

    def _move_xy_cartesian(
        self,
        group_name: str,
        link_name: str,
        frame_id: str,
        start_pose: Pose,
        target_x: float,
        target_y: float,
        z_value: float,
    ) -> bool:
        req = GetCartesianPath.Request()
        req.header.frame_id = frame_id
        req.start_state = self._current_robot_state()
        req.group_name = group_name
        req.link_name = link_name
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.prismatic_jump_threshold = 0.0
        req.revolute_jump_threshold = 0.0
        req.avoid_collisions = False
        req.max_velocity_scaling_factor = max(
            min(float(self.get_parameter('cartesian_velocity_scaling').value), 1.0),
            0.05,
        )
        req.max_acceleration_scaling_factor = max(
            min(float(self.get_parameter('cartesian_acceleration_scaling').value), 1.0),
            0.05,
        )

        waypoint = Pose()
        waypoint.position.x = target_x
        waypoint.position.y = target_y
        waypoint.position.z = z_value
        waypoint.orientation = copy.deepcopy(start_pose.orientation)
        req.waypoints = [waypoint]

        future = self._cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done():
            self.get_logger().error('/compute_cartesian_path call timed out')
            return False

        result = future.result()
        if result is None:
            self.get_logger().error('No response from /compute_cartesian_path')
            return False
        if result.fraction < 0.99:
            self.get_logger().error(f'Cartesian path fraction too low: {result.fraction:.3f}')
            return False
        if len(result.solution.joint_trajectory.points) == 0:
            self.get_logger().error('Cartesian path returned no trajectory points')
            return False

        return self._send_arm_trajectory(
            result.solution.joint_trajectory.joint_names,
            result.solution.joint_trajectory.points,
            'move XY constant-Z Cartesian',
        )

    def run(self) -> bool:
        if not self._wait_for_interfaces():
            return False

        initial_joint_positions = list(self.get_parameter('initial_joint_positions').value)
        use_pre_rotate = bool(self.get_parameter('use_pre_rotate').value)
        pre_rotate_joint_positions = list(self.get_parameter('pre_rotate_joint_positions').value)
        target_x = float(self.get_parameter('target_x').value)
        target_y = float(self.get_parameter('target_y').value)
        use_moveit_services = bool(self.get_parameter('use_moveit_services').value)
        direct_joint_positions = list(self.get_parameter('direct_joint_positions').value)
        direct_motion_sec = self._scaled_motion_sec(float(self.get_parameter('direct_motion_sec').value))
        keep_current_z = bool(self.get_parameter('xy_only_keep_current_z').value)
        fallback_to_current_z = bool(self.get_parameter('fallback_to_current_z_on_ik_fail').value)
        move_to_top_after_xy = bool(self.get_parameter('move_to_top_after_xy').value)
        move_down_after_xy = bool(self.get_parameter('move_down_after_xy').value)
        down_distance = float(self.get_parameter('down_distance').value)
        down_min_z = float(self.get_parameter('down_min_z').value)
        target_top_z = float(self.get_parameter('target_top_z').value)

        initial_motion_sec = self._scaled_motion_sec(float(self.get_parameter('initial_motion_sec').value))
        pre_rotate_motion_sec = self._scaled_motion_sec(float(self.get_parameter('pre_rotate_motion_sec').value))
        xy_motion_sec = self._scaled_motion_sec(float(self.get_parameter('xy_motion_sec').value))
        down_motion_sec = self._scaled_motion_sec(float(self.get_parameter('down_motion_sec').value))
        top_motion_sec = self._scaled_motion_sec(float(self.get_parameter('top_motion_sec').value))
        gripper_open_position = float(self.get_parameter('gripper_open_position').value)
        gripper_close_position = float(self.get_parameter('gripper_close_position').value)
        gripper_close_stage1_position = float(self.get_parameter('gripper_close_stage1_position').value)
        gripper_open_motion_sec = self._scaled_motion_sec(float(self.get_parameter('gripper_open_motion_sec').value))
        gripper_close_motion_sec = self._scaled_motion_sec(float(self.get_parameter('gripper_close_motion_sec').value))
        gripper_close_stage1_motion_sec = self._scaled_motion_sec(
            float(self.get_parameter('gripper_close_stage1_motion_sec').value)
        )
        gripper_close_stage_delay_sec = max(float(self.get_parameter('gripper_close_stage_delay_sec').value), 0.0)
        post_grasp_lift_distance = max(float(self.get_parameter('post_grasp_lift_distance').value), 0.0)
        post_grasp_lift_motion_sec = self._scaled_motion_sec(
            float(self.get_parameter('post_grasp_lift_motion_sec').value)
        )
        place_after_pick = bool(self.get_parameter('place_after_pick').value)
        place_target_y = float(self.get_parameter('place_target_y').value)
        place_motion_sec = self._scaled_motion_sec(float(self.get_parameter('place_motion_sec').value))
        place_down_distance = max(float(self.get_parameter('place_down_distance').value), 0.0)
        place_down_min_z = float(self.get_parameter('place_down_min_z').value)
        place_down_motion_sec = self._scaled_motion_sec(float(self.get_parameter('place_down_motion_sec').value))
        release_after_place = bool(self.get_parameter('release_after_place').value)
        pre_grasp_delay_sec = max(float(self.get_parameter('pre_grasp_delay_sec').value), 0.0)
        scene_settle_sec = max(float(self.get_parameter('scene_settle_sec').value), 0.0)
        post_motion_settle_sec = max(float(self.get_parameter('post_motion_settle_sec').value), 0.0)

        group_name = str(self.get_parameter('group_name').value)
        link_name = str(self.get_parameter('ik_link_name').value)
        configured_frame = str(self.get_parameter('ik_frame_id').value)
        if configured_frame != 'world':
            self.get_logger().warn(
                f'Overriding ik_frame_id={configured_frame} to world to enforce absolute coordinates'
            )
        frame_id = 'world'

        self._log_world_base_transform()
        self.get_logger().info(
            f'Using absolute world target: x={target_x:.3f}, y={target_y:.3f} (frame=world) -> '
            f'planning target: x={target_x:.3f}, y={target_y:.3f}'
        )

        if scene_settle_sec > 0.0:
            self.get_logger().info(
                f'Waiting {scene_settle_sec:.1f}s for Gazebo scene to finish settling before first move'
            )
            self._spin_for(scene_settle_sec)

        if not self._send_arm_joint_target(initial_joint_positions, initial_motion_sec, 'initial position'):
            return False

        if post_motion_settle_sec > 0.0:
            self.get_logger().info(
                f'Waiting {post_motion_settle_sec:.2f}s after initial arm motion for TF to settle'
            )
            self._spin_for(post_motion_settle_sec)

        if use_pre_rotate:
            if not self._send_arm_joint_target(pre_rotate_joint_positions, pre_rotate_motion_sec, 'pre-rotate toward board'):
                return False

        if not use_moveit_services:
            if not self._send_arm_joint_target(direct_joint_positions, direct_motion_sec, 'direct-joint demo target'):
                return False
            self.get_logger().info('Completed direct-joint motion without MoveIt services')
            return True

        ee_pose = self._current_ee_pose(frame_id, link_name)
        if ee_pose is None:
            return False

        z_candidates: List[float] = [ee_pose.position.z]
        if keep_current_z:
            z_candidates = [ee_pose.position.z]

        target_pose: Optional[Pose] = None
        target_joints: Optional[List[float]] = None
        for idx, z_value in enumerate(z_candidates):
            attempt_pose = Pose()
            attempt_pose.position.x = target_x
            attempt_pose.position.y = target_y
            attempt_pose.position.z = z_value
            attempt_pose.orientation = copy.deepcopy(ee_pose.orientation)

            target_joints = self._compute_ik(group_name, link_name, frame_id, attempt_pose)
            if target_joints is not None:
                target_pose = attempt_pose
                if idx > 0:
                    self.get_logger().warn(
                        f'IK fallback succeeded at current Z={z_value:.3f}; configured top-Z target was unreachable'
                    )
                break

        if target_joints is None or target_pose is None:
            self.get_logger().error('IK failed for all target Z attempts')
            return False

        if not self._move_xy_cartesian(
            group_name,
            link_name,
            frame_id,
            ee_pose,
            target_x,
            target_y,
            target_pose.position.z,
        ):
            return False

        if post_motion_settle_sec > 0.0:
            self._spin_for(post_motion_settle_sec)

        # At target XY, open to pre-grasp width before descending.
        if not self._send_gripper_command(gripper_open_position, gripper_open_motion_sec, 'open to pre-grasp width at target XY'):
            self.get_logger().warn('Pre-grasp open command failed, continuing anyway')

        if move_down_after_xy:
            ee_after_xy = self._current_ee_pose(frame_id, link_name)
            if ee_after_xy is None:
                return False

            # Target descend Z is current Z minus down_distance, clamped by down_min_z safety floor.
            down_target_z = max(ee_after_xy.position.z - down_distance, down_min_z)
            if down_target_z >= ee_after_xy.position.z:
                self.get_logger().warn(
                    f'Skipping descend; computed down_target_z={down_target_z:.3f} is not below current z={ee_after_xy.position.z:.3f}'
                )
            else:
                if not self._move_xy_cartesian(
                    group_name,
                    link_name,
                    frame_id,
                    ee_after_xy,
                    ee_after_xy.position.x,
                    ee_after_xy.position.y,
                    down_target_z,
                ):
                    return False

                if post_motion_settle_sec > 0.0:
                    self._spin_for(post_motion_settle_sec)

                target_pose.position.z = down_target_z
                self.get_logger().info(
                    f'Completed descend-only move at fixed XY to z={down_target_z:.3f} (frame={frame_id})'
                )

                if pre_grasp_delay_sec > 0.0:
                    self.get_logger().info(
                        f'Waiting {pre_grasp_delay_sec:.2f}s before closing gripper for grasp settle'
                    )
                    self._spin_for(pre_grasp_delay_sec)
                
                # Close gripper to grasp piece.
                self.get_logger().info('Closing gripper to grasp piece...')
                if gripper_close_stage1_position > gripper_open_position:
                    if not self._send_gripper_command(
                        gripper_close_stage1_position,
                        gripper_close_stage1_motion_sec,
                        'close stage 1 (contact capture)'
                    ):
                        self.get_logger().warn('Gripper stage-1 close failed, continuing to final close anyway')
                    if gripper_close_stage_delay_sec > 0.0:
                        self._spin_for(gripper_close_stage_delay_sec)
                if not self._send_gripper_command(gripper_close_position, gripper_close_motion_sec, 'close to pick piece'):
                    self.get_logger().warn('Gripper close failed, continuing anyway')

                wrist_2_hold = self._joint_map().get('ur_white_wrist_2_joint')

                # After grasp, do only a straight vertical lift at fixed XY, then stop.
                ee_after_grasp = self._current_ee_pose(frame_id, link_name)
                if ee_after_grasp is None:
                    return False

                lift_target_z = ee_after_grasp.position.z + post_grasp_lift_distance
                self.get_logger().info(
                    f'Post-grasp vertical lift only to z={lift_target_z:.3f} (distance={post_grasp_lift_distance:.3f})'
                )
                if not self._move_xy_cartesian(
                    group_name,
                    link_name,
                    frame_id,
                    ee_after_grasp,
                    ee_after_grasp.position.x,
                    ee_after_grasp.position.y,
                    lift_target_z,
                ):
                    return False

                if post_motion_settle_sec > 0.0:
                    self._spin_for(post_motion_settle_sec)

                if place_after_pick:
                    ee_before_place = self._current_ee_pose(frame_id, link_name)
                    if ee_before_place is None:
                        return False

                    self.get_logger().info(
                        f'Moving to place row at y={place_target_y:.3f} while holding piece'
                    )
                    if not self._move_xy_cartesian(
                        group_name,
                        link_name,
                        frame_id,
                        ee_before_place,
                        ee_before_place.position.x,
                        place_target_y,
                        ee_before_place.position.z,
                    ):
                        return False

                    if post_motion_settle_sec > 0.0:
                        self._spin_for(post_motion_settle_sec)

                    ee_at_place_row = self._current_ee_pose(frame_id, link_name)
                    if ee_at_place_row is None:
                        return False

                    place_target_z = max(ee_at_place_row.position.z - place_down_distance, place_down_min_z)
                    if place_target_z < ee_at_place_row.position.z:
                        self.get_logger().info(
                            f'Descending to place piece at z={place_target_z:.3f} (distance={place_down_distance:.3f})'
                        )
                        if not self._move_xy_cartesian(
                            group_name,
                            link_name,
                            frame_id,
                            ee_at_place_row,
                            ee_at_place_row.position.x,
                            ee_at_place_row.position.y,
                            place_target_z,
                        ):
                            return False

                        if post_motion_settle_sec > 0.0:
                            self._spin_for(post_motion_settle_sec)
                    else:
                        self.get_logger().warn(
                            f'Skipping place descend; computed place_target_z={place_target_z:.3f} is not below current z={ee_at_place_row.position.z:.3f}'
                        )

                    if release_after_place:
                        if not self._send_gripper_command(
                            gripper_open_position,
                            gripper_open_motion_sec,
                            'open gripper to place piece',
                        ):
                            self.get_logger().warn('Gripper open at place pose failed')

                    self.get_logger().info(
                        f'Completed pick + place at y={place_target_y:.3f}; stopping'
                    )
                    return True

                self.get_logger().info('Completed grasp + vertical-only lift; stopping with no additional motion')
                return True

        if move_to_top_after_xy and not keep_current_z:
            if target_top_z <= target_pose.position.z:
                self.get_logger().warn(
                    f'Skipping top move because target_top_z={target_top_z:.3f} is not above current z={target_pose.position.z:.3f}'
                )
                self.get_logger().info(
                    f'Completed XY-only move to x={target_x:.3f}, y={target_y:.3f}, z={target_pose.position.z:.3f} '
                    f'(frame={frame_id})'
                )
                return True

            top_pose = Pose()
            top_pose.position.x = target_x
            top_pose.position.y = target_y
            top_pose.position.z = target_top_z
            top_pose.orientation = copy.deepcopy(target_pose.orientation)

            top_joints = self._compute_ik(group_name, link_name, frame_id, top_pose)
            if top_joints is None:
                self.get_logger().error(
                    f'Failed to move to top pose at same XY (x={target_x:.3f}, y={target_y:.3f}, z={target_top_z:.3f})'
                )
                return False

            if not self._send_arm_joint_target(top_joints, top_motion_sec, 'move to top of target XY'):
                return False

            target_pose = top_pose

        self.get_logger().info(
            f'Completed XY-only move to x={target_x:.3f}, y={target_y:.3f}, z={target_pose.position.z:.3f} '
            f'(frame={frame_id})'
        )
        return True


def main():
    rclpy.init()
    node = ManualPickDemo()
    ok = False
    try:
        ok = node.run()
    except Exception as exc:
        node.get_logger().error(f'Unhandled exception: {exc}')
        ok = False
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not ok:
        raise SystemExit(1)
