#!/usr/bin/env python3
import copy
import time
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Vector3
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MoveItErrorCodes, RobotState, Constraints, JointConstraint, PositionConstraint,
    OrientationConstraint, BoundingVolume, WorkspaceParameters
)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint


class CartesianPickDemo(Node):
    def __init__(self):
        super().__init__("cartesian_pick_demo")

        self.declare_parameter("group_name", "ur_white_arm")
        self.declare_parameter("link_name", "ur_white_tool0")
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("piece_x", 0.132)
        self.declare_parameter("piece_y", 0.094)
        self.declare_parameter("piece_z", 1.036)
        self.declare_parameter("approach_height", 0.07)
        self.declare_parameter("lift_height", 0.10)
        self.declare_parameter("transit_height", 0.18)
        self.declare_parameter("max_step", 0.01)
        self.declare_parameter("max_velocity_scaling", 0.2)
        self.declare_parameter("max_acceleration_scaling", 0.2)
        self.declare_parameter("close_gripper_position", 0.62)
        self.declare_parameter("open_gripper_position", 0.4)

        self._joint_state: Optional[JointState] = None
        self._joint_state_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_cb,
            qos_profile_sensor_data,
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._cartesian_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self._move_group_client = ActionClient(self, MoveGroup, "/move_action")

        self._arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/ur_white_controller/follow_joint_trajectory",
        )
        self._gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
        )

    def _joint_state_cb(self, msg: JointState):
        self._joint_state = msg

    def _make_pose(self, x: float, y: float, z: float, template_orientation: Optional[Pose] = None) -> Pose:
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z

        if template_orientation is not None:
            pose.orientation = copy.deepcopy(template_orientation.orientation)
        else:
            # Default fallback orientation.
            pose.orientation.x = 1.0
            pose.orientation.y = 0.0
            pose.orientation.z = 0.0
            pose.orientation.w = 0.0
        return pose

    def _current_ee_pose(self, frame_id: str, link_name: str) -> Optional[Pose]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(frame_id, link_name, Time())
        except Exception as exc:
            self.get_logger().error(f"TF lookup failed for {frame_id}->{link_name}: {exc}")
            return None

        pose = Pose()
        pose.position.x = tf_msg.transform.translation.x
        pose.position.y = tf_msg.transform.translation.y
        pose.position.z = tf_msg.transform.translation.z
        pose.orientation = tf_msg.transform.rotation
        return pose

    def _plan_cartesian_segment(
        self,
        group_name: str,
        link_name: str,
        frame_id: str,
        start_state: RobotState,
        waypoints,
        avoid_collisions: bool = True,
    ):
        req = GetCartesianPath.Request()
        req.header.frame_id = frame_id
        req.start_state = start_state
        req.group_name = group_name
        req.link_name = link_name
        req.waypoints = waypoints
        req.max_step = float(self.get_parameter("max_step").value)
        req.jump_threshold = 0.0
        req.prismatic_jump_threshold = 0.0
        req.revolute_jump_threshold = 0.0
        req.avoid_collisions = avoid_collisions
        req.max_velocity_scaling_factor = float(self.get_parameter("max_velocity_scaling").value)
        req.max_acceleration_scaling_factor = float(self.get_parameter("max_acceleration_scaling").value)

        future = self._cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _compute_ik(self, group_name: str, link_name: str, frame_id: str, target_pose: Pose):
        req = GetPositionIK.Request()
        req.ik_request.group_name = group_name
        req.ik_request.ik_link_name = link_name
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header = Header(frame_id=frame_id)
        req.ik_request.pose_stamped.pose = target_pose
        req.ik_request.robot_state = self._current_robot_state()
        req.ik_request.avoid_collisions = False
        timeout = Duration()
        timeout.sec = 2
        timeout.nanosec = 0
        req.ik_request.timeout = timeout

        future = self._ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _arm_joint_names(self):
        return [
            "ur_white_shoulder_pan_joint",
            "ur_white_shoulder_lift_joint",
            "ur_white_elbow_joint",
            "ur_white_wrist_1_joint",
            "ur_white_wrist_2_joint",
            "ur_white_wrist_3_joint",
        ]

    def _joint_positions_from_state(self, joint_state: JointState):
        position_map = {name: position for name, position in zip(joint_state.name, joint_state.position)}
        return [position_map[name] for name in self._arm_joint_names()]

    def _send_joint_target(self, target_joint_state: JointState, duration_sec: float = 3.0) -> bool:
        if self._joint_state is None:
            self.get_logger().error("No current joint state available for trajectory start")
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self._arm_joint_names()

        start_point = JointTrajectoryPoint()
        start_point.positions = self._joint_positions_from_state(self._joint_state)
        start_point.velocities = [0.0] * len(start_point.positions)
        start_point.time_from_start.sec = 0
        start_point.time_from_start.nanosec = 0

        target_point = JointTrajectoryPoint()
        target_point.positions = self._joint_positions_from_state(target_joint_state)
        target_point.velocities = [0.0] * len(target_point.positions)
        target_point.time_from_start.sec = int(duration_sec)
        target_point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)

        goal.trajectory.points = [start_point, target_point]

        send_future = self._arm_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Arm trajectory goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def _interpolate_linear_waypoints(self, start_pose: Pose, end_pose: Pose, steps: int):
        waypoints = []
        for i in range(1, steps + 1):
            t = i / float(steps)
            p = Pose()
            p.position.x = start_pose.position.x + t * (end_pose.position.x - start_pose.position.x)
            p.position.y = start_pose.position.y + t * (end_pose.position.y - start_pose.position.y)
            p.position.z = start_pose.position.z + t * (end_pose.position.z - start_pose.position.z)
            p.orientation = copy.deepcopy(start_pose.orientation)
            waypoints.append(p)
        return waypoints

    def _execute_cartesian_to_pose(
        self,
        group_name: str,
        link_name: str,
        frame_id: str,
        target_pose: Pose,
        min_fraction: float,
    ) -> bool:
        ik_result = self._compute_ik(group_name, link_name, frame_id, target_pose)
        if ik_result is None:
            self.get_logger().error("Failed to call /compute_ik")
            return False

        if ik_result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"IK failed with error code {ik_result.error_code.val}")
            return False

        target_state = ik_result.solution.joint_state
        return self._send_joint_target(target_state)

    def _current_robot_state(self) -> RobotState:
        state = RobotState()
        if self._joint_state is not None:
            state.joint_state = self._joint_state
        return state

    def _wait_for_interfaces(self) -> bool:
        if not self._ik_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error("/compute_ik service not available")
            return False

        if not self._move_group_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Move group action server not available")
            return False

        if not self._arm_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Arm trajectory action server not available")
            return False

        if not self._gripper_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Gripper trajectory action server not available")
            return False

        start_wall = time.monotonic()
        while self._joint_state is None:
            if (time.monotonic() - start_wall) > 20.0:
                self.get_logger().error("No /joint_states received")
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        return True

    def _send_gripper(self, position: float, duration_sec: float = 1.0) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["finger_joint"]

        point = JointTrajectoryPoint()
        point.positions = [position]
        point.velocities = [0.0]  # Start with zero velocity
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)
        goal.trajectory.points = [point]

        send_future = self._gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def _send_arm_trajectory(self, joint_trajectory) -> bool:
        # If trajectory has only one point with time_from_start=0 (degenerate case from IK failure),
        # add proper timing and zero velocities to allow controller to execute the motion
        if len(joint_trajectory.points) == 1 and joint_trajectory.points[0].time_from_start.sec == 0 and joint_trajectory.points[0].time_from_start.nanosec == 0:
            self.get_logger().warn("Trajectory has single point with zero time; inflating timing to 2.0 seconds")
            joint_trajectory.points[0].time_from_start.sec = 2
            joint_trajectory.points[0].time_from_start.nanosec = 0
            # Ensure velocities are present and zero (stops motion)
            if len(joint_trajectory.points[0].velocities) == 0:
                joint_trajectory.points[0].velocities = [0.0] * len(joint_trajectory.joint_names)
        
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_trajectory

        send_future = self._arm_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Arm trajectory goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def _move_to_home(self, group_name: str) -> bool:
        """Move arm to a safe home configuration using MoveIt."""
        self.get_logger().info("Moving arm to home configuration")
        
        # Create constraints for home pose (all joints near 0)
        constraints = Constraints()
        home_joints = {
            "ur_white_shoulder_pan_joint": 0.0,
            "ur_white_shoulder_lift_joint": -1.57,
            "ur_white_elbow_joint": 1.57,
            "ur_white_wrist_1_joint": -1.57,
            "ur_white_wrist_2_joint": -1.57,
            "ur_white_wrist_3_joint": 0.0,
        }

        for joint, position in home_joints.items():
            jc = JointConstraint()
            jc.joint_name = joint
            jc.position = position
            jc.tolerance_above = 0.1
            jc.tolerance_below = 0.1
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        
        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.goal_constraints.append(constraints)
        goal.request.allowed_planning_time = 5.0
        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False
        goal.planning_options.replan = True
        goal.planning_options.replan_delay = 2.0
        
        send_future = self._move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn("Home motion goal not accepted, continuing anyway")
            return True
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        
        if result is None:
            self.get_logger().warn("Home motion returned None, continuing anyway")
            return True
        
        # Check if result has the expected structure
        if hasattr(result, 'response') and hasattr(result.response, 'error_code'):
            if result.response.error_code.val != MoveItErrorCodes.SUCCESS:
                self.get_logger().warn(f"Home motion error code: {result.response.error_code.val}, continuing anyway")
        
        self.get_logger().info("Home configuration reached")
        return True

    def run(self) -> bool:
        if not self._wait_for_interfaces():
            return False

        group_name = self.get_parameter("group_name").value
        link_name = self.get_parameter("link_name").value
        frame_id = self.get_parameter("frame_id").value
        x = float(self.get_parameter("piece_x").value)
        y = float(self.get_parameter("piece_y").value)
        z = float(self.get_parameter("piece_z").value)
        approach_h = float(self.get_parameter("approach_height").value)
        lift_h = float(self.get_parameter("lift_height").value)

        open_pos = float(self.get_parameter("open_gripper_position").value)
        close_pos = float(self.get_parameter("close_gripper_position").value)

        # First move arm to home to get into a known safe configuration
        if not self._move_to_home(group_name):
            self.get_logger().warn("Home move failed, attempting Cartesian anyway")

        current_pose = self._current_ee_pose(frame_id, link_name)
        if current_pose is None:
            self.get_logger().error("Unable to get current end-effector pose")
            return False

        # Keep current orientation from home pose
        transit_h = float(self.get_parameter("transit_height").value)
        neutral_orientation = Pose()
        neutral_orientation.orientation.w = 1.0

        # Move in three phases to avoid immediate collision with nearby pieces:
        # 1) rise from current pose, 2) translate above target, 3) descend to approach.
        rise_pose = self._make_pose(
            current_pose.position.x,
            current_pose.position.y,
            max(current_pose.position.z, z + transit_h),
            template_orientation=neutral_orientation,
        )
        above_target_pose = self._make_pose(
            x,
            y,
            z + transit_h,
            template_orientation=neutral_orientation,
        )
        approach_pose = self._make_pose(x, y, z + approach_h, template_orientation=neutral_orientation)
        grasp_pose = self._make_pose(x, y, z, template_orientation=neutral_orientation)
        lift_pose = self._make_pose(x, y, z + lift_h, template_orientation=neutral_orientation)

        self.get_logger().info("Moving to transit rise pose")
        if not self._execute_cartesian_to_pose(
            group_name, link_name, frame_id, rise_pose, min_fraction=0.01
        ):
            return False

        self.get_logger().info("Moving above target")
        if not self._execute_cartesian_to_pose(
            group_name, link_name, frame_id, above_target_pose, min_fraction=0.01
        ):
            return False

        self.get_logger().info("Opening gripper")
        if not self._send_gripper(open_pos, duration_sec=0.8):
            return False

        self.get_logger().info("Moving to approach pose")
        if not self._execute_cartesian_to_pose(
            group_name, link_name, frame_id, approach_pose, min_fraction=0.01
        ):
            return False

        self.get_logger().info("Moving down to grasp pose")
        if not self._execute_cartesian_to_pose(
            group_name, link_name, frame_id, grasp_pose, min_fraction=0.01
        ):
            return False

        self.get_logger().info("Closing gripper")
        if not self._send_gripper(close_pos, duration_sec=0.8):
            return False

        self.get_logger().info("Lifting piece")
        if not self._execute_cartesian_to_pose(
            group_name, link_name, frame_id, lift_pose, min_fraction=0.01
        ):
            return False

        self.get_logger().info("Cartesian pick demo completed")
        return True


def main():
    rclpy.init()
    node = CartesianPickDemo()
    ok = False
    try:
        ok = node.run()
    except Exception as exc:
        node.get_logger().error(f"Unhandled exception: {exc}")
        ok = False
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
