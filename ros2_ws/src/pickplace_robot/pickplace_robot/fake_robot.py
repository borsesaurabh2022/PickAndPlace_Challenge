# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""A robot without hardware: workspace check, simulated motion, scripted gripper and a latched emergency stop.

Positions are in metres in the robot base frame, orientations are quaternions (x, y, z, w) as in ROS.
"""

from dataclasses import dataclass
import math

import numpy as np

from pickplace_msgs.msg import ErrorCodes
from pickplace_robot.errors import RobotError

# motion types, the same values as in pickplace_msgs/action/MoveTo
JOINT = 0  # fast move through free space
LINEAR = 1  # straight line, near the table


@dataclass(frozen=True)
class ToolPose:
    position: tuple  # (x, y, z) in m
    orientation: tuple  # quaternion (x, y, z, w)

    @classmethod
    def tool_down(cls, x, y, z, yaw_deg):
        """Return the pose of a tool pointing straight down (roll 180 deg, pitch 0), turned by yaw."""
        half = math.radians(yaw_deg) / 2.0
        return cls((x, y, z), (math.cos(half), math.sin(half), 0.0, 0.0))


class FakeRobot:
    """Robot stand-in that checks and simulates what a real one would do.

    - moves: refused below the table or out of reach, otherwise a straight path at the speed of the motion type
    - gripper: grip_results scripts the feedback of successive grips, e.g. [False, True]; afterwards grips succeed
    - emergency stop: latched, motion stays disabled after the release until reset()
    """

    def __init__(self, start_pose, reach_m=(0.12, 0.45), table_z_m=0.0, joint_speed=0.25, linear_speed=0.05,
                 grip_results=()):
        self.pose = start_pose
        self.moving = False
        self.gripper_closed = False
        self.holds_part = False
        self.estop_active = False
        self.reset_required = False
        self.reach_m = reach_m
        self.table_z_m = table_z_m
        self.speeds = {JOINT: joint_speed, LINEAR: linear_speed}  # m/s
        self._grip_results = list(grip_results)

    def plan(self, target, motion, step_s):
        """Return the tool poses along the move, one every step_s seconds; raise RobotError if it is not allowed."""
        self.check_ready()
        self.check_reachable(target)
        start = np.array(self.pose.position)
        end = np.array(target.position)
        steps = max(1, math.ceil(float(np.linalg.norm(end - start)) / self.speeds[motion] / step_s))
        return [
            ToolPose(
                tuple(float(c) for c in start + (end - start) * i / steps),
                slerp(self.pose.orientation, target.orientation, i / steps),
            )
            for i in range(1, steps + 1)
        ]

    def check_ready(self):
        if self.estop_active:
            raise RobotError(ErrorCodes.EMERGENCY_STOP, "Emergency stop active")
        if self.reset_required:
            raise RobotError(ErrorCodes.RESET_REQUIRED, "Motion disabled after the emergency stop, call reset")

    def check_reachable(self, target):
        x, y, z = target.position
        near, far = self.reach_m
        if z < self.table_z_m:
            raise RobotError(ErrorCodes.POSE_UNREACHABLE, f"Pose z = {z * 1000:.0f} mm is below the table")
        if not near <= math.hypot(x, y) <= far:
            raise RobotError(
                ErrorCodes.POSE_UNREACHABLE,
                f"Pose ({x * 1000:.0f}, {y * 1000:.0f}) mm out of reach "
                f"({near * 1000:.0f}-{far * 1000:.0f} mm from the base)",
            )

    def close_gripper(self):
        """Close the gripper and return its feedback: True if a part is held."""
        self.check_ready()
        self.gripper_closed = True
        self.holds_part = self._grip_results.pop(0) if self._grip_results else True
        return self.holds_part

    def open_gripper(self):
        self.check_ready()
        self.gripper_closed = False
        self.holds_part = False

    def script_grips(self, grip_results):
        """Replace the scripted feedback of the next grips, e.g. [False, False] for two failed ones."""
        self._grip_results = list(grip_results)

    def press_estop(self):
        self.estop_active = True
        self.reset_required = True  # stays set after the release

    def release_estop(self):
        self.estop_active = False

    def reset(self):
        if self.estop_active:
            raise RobotError(ErrorCodes.EMERGENCY_STOP, "Emergency stop still pressed, release it before the reset")
        self.reset_required = False


def slerp(q0, q1, t):
    """Turn smoothly from orientation q0 to q1, t from 0 to 1."""
    q0, q1 = np.array(q0, dtype=float), np.array(q1, dtype=float)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:  # q and -q are the same orientation: take the shorter way round
        q1, dot = -q1, -dot
    if dot > 0.9995:  # nearly the same orientation: a straight blend is exact enough
        q = q0 + (q1 - q0) * t
    else:
        theta = math.acos(dot)
        q = (math.sin((1.0 - t) * theta) * q0 + math.sin(t * theta) * q1) / math.sin(theta)
    return tuple(float(c) for c in q / np.linalg.norm(q))
