#!/usr/bin/python3
# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Fake robot behind the cell's robot interface: move_to action, gripper and reset services, estop and part_present.

Moves take simulated time and stop at once on an emergency stop; robot_state and TF show what the robot does.
"""

import signal
import sys
import time

from geometry_msgs.msg import Pose
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from pickplace_msgs.action import MoveTo
from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.msg import RobotState
from pickplace_msgs.srv import Gripper
from pickplace_robot.errors import RobotError
from pickplace_robot.fake_robot import FakeRobot
from pickplace_robot.fake_robot import JOINT
from pickplace_robot.fake_robot import LINEAR
from pickplace_robot.fake_robot import ToolPose

MOTION_NAMES = {JOINT: "JOINT", LINEAR: "LINEAR"}


class RobotNode(Node):

    def __init__(self, **kwargs):
        super().__init__("robot_node", **kwargs)

        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.tool_frame = self.declare_parameter("tool_frame", "tool0").value
        start = self.declare_parameter("start_pose", [0.2, 0.2, 0.25, 0.0]).value  # x, y, z (m), yaw (deg)
        reach = self.declare_parameter("reach_m", [0.12, 0.45]).value
        table_z = self.declare_parameter("table_z_m", 0.0).value
        joint_speed = self.declare_parameter("joint_speed", 0.25).value
        linear_speed = self.declare_parameter("linear_speed", 0.05).value
        state_rate = self.declare_parameter("state_rate", 20.0).value
        part_present = self.declare_parameter("part_present", True).value
        grip_results = self.declare_parameter("grip_results", Parameter.Type.BOOL_ARRAY).value
        if len(start) != 4:
            raise ValueError("start_pose needs x, y, z in m and yaw in deg")

        self.robot = FakeRobot(
            ToolPose.tool_down(*start), tuple(reach), table_z, joint_speed, linear_speed, grip_results or []
        )
        self.step_s = 1.0 / state_rate  # also the time step of simulated moves

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(RobotState, "robot_state", 10)
        self.part_present_pub = self.create_publisher(Bool, "part_present", latched)
        self.tf_broadcaster = TransformBroadcaster(self)
        # not latched on purpose: then any reliable publisher can send the E-stop, also ros2 topic pub
        self.create_subscription(Bool, "estop", self.estop_cb, 10)
        self.create_service(Gripper, "gripper", self.gripper_cb)
        self.create_service(Trigger, "reset", self.reset_cb)
        # a move runs for seconds, so the E-stop, a cancel and robot_state are handled meanwhile in other threads
        self.move_server = ActionServer(
            self,
            MoveTo,
            "move_to",
            execute_callback=self.execute_move_cb,
            goal_callback=self.goal_cb,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )
        self.create_timer(self.step_s, self.publish_state_cb)
        self.add_on_set_parameters_callback(self.parameters_cb)

        self.part_present_pub.publish(Bool(data=part_present))
        self.get_logger().info(f"Fake robot ready at {describe(self.robot.pose)}, part_present = {part_present}")

    def goal_cb(self, goal):
        if goal.motion not in MOTION_NAMES:
            self.get_logger().error(f"move_to rejected: unknown motion {goal.motion} (use JOINT=0 or LINEAR=1)")
            return GoalResponse.REJECT
        if self.robot.moving:
            self.get_logger().error("move_to rejected: the robot is still moving")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute_move_cb(self, goal_handle):
        goal = goal_handle.request
        target = tool_pose(goal.target)
        motion = MOTION_NAMES[goal.motion]
        result = MoveTo.Result()
        try:
            path = self.robot.plan(target, goal.motion, self.step_s)
        except RobotError as error:
            return self.abort(goal_handle, result, error)

        self.get_logger().info(f"move_to {motion} {describe(target)}")
        self.robot.moving = True
        try:
            for i, pose in enumerate(path, 1):
                time.sleep(self.step_s)
                if not self.context.ok():  # shutting down: nobody waits for this move any more
                    return result
                if self.robot.estop_active:
                    error = RobotError(
                        ErrorCodes.EMERGENCY_STOP,
                        f"Emergency stop during the {motion} move, stopped at {describe(self.robot.pose)}",
                    )
                    return self.abort(goal_handle, result, error)
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.message = f"Move cancelled at {describe(self.robot.pose)}"
                    self.get_logger().warning(result.message)
                    return result
                self.robot.pose = pose
                goal_handle.publish_feedback(MoveTo.Feedback(current=pose_msg(pose), progress=i / len(path)))
        finally:
            self.robot.moving = False

        goal_handle.succeed()
        result.error_code = ErrorCodes.NONE
        result.message = f"Arrived at {describe(target)}"
        return result

    def abort(self, goal_handle, result, error):
        self.get_logger().error(f"move_to: {error}")
        goal_handle.abort()
        result.error_code = error.code
        result.message = error.message
        return result

    def gripper_cb(self, request, response):
        try:
            if request.close:
                response.holds_part = self.robot.close_gripper()
                response.message = f"Gripper closed, {'part held' if response.holds_part else 'no part held'}"
            else:
                self.robot.open_gripper()
                response.message = "Gripper open"
        except RobotError as error:
            self.get_logger().error(f"gripper: {error}")
            response.error_code = error.code
            response.message = error.message
            return response
        response.error_code = ErrorCodes.NONE
        self.get_logger().info(f"gripper: {response.message}")
        return response

    def estop_cb(self, msg):
        if msg.data and not self.robot.estop_active:
            self.robot.press_estop()
            pressed = RobotError(ErrorCodes.EMERGENCY_STOP, "Emergency stop pressed, motion stopped")
            self.get_logger().error(str(pressed))
        elif not msg.data and self.robot.estop_active:
            self.robot.release_estop()
            self.get_logger().warning("Emergency stop released, call reset to enable motion")

    def reset_cb(self, request, response):
        try:
            self.robot.reset()
        except RobotError as error:
            self.get_logger().error(f"reset: {error}")
            response.success = False
            response.message = str(error)
            return response
        response.success = True
        response.message = "Motion enabled"
        self.get_logger().info(f"reset: {response.message}")
        return response

    def parameters_cb(self, params):
        for param in params:
            if param.name == "part_present":
                self.part_present_pub.publish(Bool(data=param.value))
                self.get_logger().info(f"Input part_present = {param.value}")
            elif param.name == "grip_results":
                # a new script for the next grips, e.g. from the RViz panel to test a failed grip
                self.robot.script_grips(param.value or [])
                self.get_logger().info(f"Next grips scripted: {list(param.value or [])}")
        return SetParametersResult(successful=True)

    def publish_state_cb(self):
        state = RobotState(
            tool_pose=pose_msg(self.robot.pose),
            moving=self.robot.moving,
            gripper_closed=self.robot.gripper_closed,
            holds_part=self.robot.holds_part,
            estop_active=self.robot.estop_active,
            reset_required=self.robot.reset_required,
        )
        state.header.stamp = self.get_clock().now().to_msg()
        state.header.frame_id = self.base_frame
        self.state_pub.publish(state)

        tool = TransformStamped()
        tool.header = state.header
        tool.child_frame_id = self.tool_frame
        position = state.tool_pose.position
        tool.transform.translation.x, tool.transform.translation.y, tool.transform.translation.z = (
            position.x, position.y, position.z
        )
        tool.transform.rotation = state.tool_pose.orientation
        self.tf_broadcaster.sendTransform(tool)


def tool_pose(msg):
    return ToolPose(
        (msg.position.x, msg.position.y, msg.position.z),
        (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w),
    )


def pose_msg(pose):
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = pose.position
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = pose.orientation
    return msg


def describe(pose):
    x, y, z = pose.position
    return f"({x * 1000:.0f}, {y * 1000:.0f}, {z * 1000:.0f}) mm"


def main():
    rclpy.init()
    robot_node = RobotNode()
    executor = MultiThreadedExecutor()
    executor.add_node(robot_node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch forwards Ctrl+C a second time
    robot_node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
