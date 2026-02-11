#!/usr/bin/env python3

import argparse
import rclpy
from rclpy.node import Node
import time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MotionPlanRequest, Constraints, MotionPlanResponse
from moveit_msgs.srv import GetMotionPlan
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import PositionConstraint, OrientationConstraint
from moveit_msgs.msg import MoveItErrorCodes

from builtin_interfaces.msg import Duration
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance

def _duration(sec: float) -> Duration:
    d = Duration()
    d.sec = int(sec)
    d.nanosec = int((sec - int(sec)) * 1e9)
    return d

class PlanWithMotionRequest(Node):
    def __init__(self):
        super().__init__("plan_with_motion_request")

        # Planning service
        self.client = self.create_client(
            GetMotionPlan,
            "/plan_kinematic_path"
        )

        self.get_logger().info("Waiting for /plan_kinematic_path...")
        self.client.wait_for_service()

        # Create an action client for the FollowJointTrajectory action
        self.action_client = ...

        self.get_logger().info("Waiting for trajectory controller...")
        self.action_client.wait_for_server()

    def decode_error(self, code):
        from moveit_msgs.msg import MoveItErrorCodes

        mapping = {
            MoveItErrorCodes.SUCCESS: "SUCCESS",
            MoveItErrorCodes.FAILURE: "FAILURE",
            MoveItErrorCodes.PLANNING_FAILED: "PLANNING_FAILED",
            MoveItErrorCodes.INVALID_MOTION_PLAN: "INVALID_MOTION_PLAN",
            MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE:
                "INVALIDATED_BY_ENVIRONMENT_CHANGE",
            MoveItErrorCodes.CONTROL_FAILED: "CONTROL_FAILED",
            MoveItErrorCodes.TIMED_OUT: "TIMED_OUT",
            MoveItErrorCodes.START_STATE_IN_COLLISION: "START_STATE_IN_COLLISION",
            MoveItErrorCodes.START_STATE_VIOLATES_PATH_CONSTRAINTS:
                "START_STATE_VIOLATES_PATH_CONSTRAINTS",
            MoveItErrorCodes.GOAL_IN_COLLISION: "GOAL_IN_COLLISION",
            MoveItErrorCodes.GOAL_VIOLATES_PATH_CONSTRAINTS:
                "GOAL_VIOLATES_PATH_CONSTRAINTS",
            MoveItErrorCodes.INVALID_GROUP_NAME: "INVALID_GROUP_NAME",
            MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS: "INVALID_GOAL_CONSTRAINTS",
            MoveItErrorCodes.INVALID_ROBOT_STATE: "INVALID_ROBOT_STATE",
        }

        return mapping.get(code, "UNKNOWN_ERROR")

    def plan(self, x, y, z):
        pose = PoseStamped()
        pose.header.frame_id = "base_link"
        pose.pose.position.x = ...
        pose.pose.position.y = ...
        pose.pose.position.z = ...

        # Tool pointing down
        pose.pose.orientation.x = ...
        pose.pose.orientation.y = ...
        pose.pose.orientation.z = ...
        pose.pose.orientation.w = ...

        req = MotionPlanRequest()
        req.group_name = ...

        # Play around with these parameters to see how they affect planning time and success rate
        req.allowed_planning_time = 5.0
        req.num_planning_attempts = 5
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

        req.goal_constraints.append(
            self.pose_to_constraints(pose)
        )

        # Build the full motion plan request and call the service
        srv = ...
        srv.motion_plan_request = ...

        future = self.client.call_async(srv)

        rclpy.spin_until_future_complete(self, future)

        res = future.result()

        if not res or not res.motion_plan_response.trajectory.joint_trajectory.points:
            self.get_logger().error(f"Planning failed: {self.decode_error(res.motion_plan_response.error_code.val)}")
            return

        self.get_logger().info("Planning succeeded (collision-aware)")

        return res.motion_plan_response.trajectory

    def pose_to_constraints(self, pose):
        c = Constraints()

        # Create a position constraint to keep the end effector at the desired pose
        pc = PositionConstraint()
        pc.header = pose.header
        pc.link_name = ...  # set the correct IK link name for your robot (e.g. "tool0" for UR5e)

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = ... # set the dimensions of the constraint region (e.g. 1cm cube around the target pose)

        pc.constraint_region.primitives.append(box)
        pc.constraint_region.primitive_poses.append(pose.pose)
        pc.weight = 1.0

        # Create an orientation constraint to keep the end effector oriented downwards
        oc = OrientationConstraint()
        oc.header = pose.header
        oc.link_name = ... # set the correct IK link name for your robot (e.g. "tool0" for UR5e)
        oc.orientation = pose.pose.orientation

        # Set tolerances for the orientation constraint (e.g. allow some deviation around the target orientation)
        oc.absolute_x_axis_tolerance = ...
        oc.absolute_y_axis_tolerance = ...
        oc.absolute_z_axis_tolerance = ...
        oc.weight = 1.0

        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        return c

    def execute_joint_positions(self, traj):

        # Build action goal
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj.joint_trajectory

        # Re-use the execute_joint_positions from pure_ik.py to set tolerances and send the goal
        # Your code here ...

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, default=0.4, help="Target X in base frame (default: 0.5)")
    parser.add_argument("--y", type=float, default=0.0, help="Target Y in base frame (default: 0.0)")
    parser.add_argument("--z", type=float, default=0.3, help="Target Z in base frame (default: 0.4)")

    rclpy.init()
    node = PlanWithMotionRequest()

    args = parser.parse_args()

    # Plan a trajectory to the target pose (from the args)
    trajectory = ...

    # If planning succeeded, execute the trajectory on the robot
    if trajectory:
        ...
    rclpy.shutdown()


if __name__ == "__main__":
    main()
