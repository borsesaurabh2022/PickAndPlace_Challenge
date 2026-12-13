"""A robot without hardware, for tests and demos.

It records every command, keeps track of the tool and the gripper, and plays back a script:
which grip attempts succeed, when a part arrives, and at which command the E-stop is pressed.
"""

import logging
import math

from pickplace.errors import ErrorCode
from pickplace.pose import Pose
from pickplace.robot.interface import PART_PRESENT, EmergencyStopError, RobotError, RobotInterface

log = logging.getLogger(__name__)


class FakeRobot(RobotInterface):
    """Robot stand-in that follows a script.

    - grip_results: gripper feedback of successive grip attempts, e.g. [False, True];
      once the list is used up, every grip succeeds
    - part_arrives_after: number of part_present reads that are still False (None = never)
    - estop_at_command: the E-stop is pressed when this command starts (1 = first command)
    - reach_mm: the tool can reach between these distances from the base (in x/y)
    """

    def __init__(self, grip_results=(), part_arrives_after: int | None = 0,
                 estop_at_command: int | None = None, reach_mm=(120.0, 450.0),
                 table_z_mm: float = 0.0):
        self.commands = []  # e.g. ("move_joint", pose), ("close_gripper",), ("stop",)
        self.alarms = []  # (code, message)
        self.pose = None  # tool pose, unknown until the first move
        self.holding_part = False
        self._grip_results = list(grip_results)
        self._part_reads_left = part_arrives_after
        self._estop_at_command = estop_at_command
        self._estop = False
        self._reach_mm = reach_mm
        self._table_z_mm = table_z_mm

    # moves

    def move_joint(self, pose: Pose) -> None:
        self._move("move_joint", pose)

    def move_linear(self, pose: Pose) -> None:
        self._move("move_linear", pose)

    def _move(self, kind, pose):
        self._start(kind, pose)
        self._check_reachable(pose)
        log.debug("FakeRobot %s to (%.1f, %.1f, %.1f) yaw %.1f", kind, pose.x, pose.y, pose.z, pose.yaw)
        self.pose = pose

    def _check_reachable(self, pose):
        near, far = self._reach_mm
        if pose.z < self._table_z_mm:
            raise RobotError(ErrorCode.POSE_UNREACHABLE, f"Pose z = {pose.z:.0f} mm is below the table")
        if not near <= math.hypot(pose.x, pose.y) <= far:
            raise RobotError(ErrorCode.POSE_UNREACHABLE,
                             f"Pose ({pose.x:.0f}, {pose.y:.0f}) mm out of reach "
                             f"({near:.0f}-{far:.0f} mm from the base)")

    # gripper

    def open_gripper(self) -> None:
        self._start("open_gripper")
        self.holding_part = False

    def close_gripper(self) -> None:
        self._start("close_gripper")
        self.holding_part = self._grip_results.pop(0) if self._grip_results else True

    def gripper_holds_part(self) -> bool:
        return self.holding_part

    # inputs

    def read_input(self, name: str) -> bool:
        if name != PART_PRESENT:
            raise RobotError(ErrorCode.INVALID_CONFIG, f"Unknown input {name!r}")
        if self._part_reads_left is None:
            return False  # the part never arrives
        if self._part_reads_left > 0:
            self._part_reads_left -= 1
            return False
        return True

    # emergency stop

    def estop_active(self) -> bool:
        return self._estop

    def press_estop(self) -> None:
        self._estop = True

    def release_estop(self) -> None:
        self._estop = False

    def stop(self) -> None:
        self.commands.append(("stop",))

    def reset(self) -> None:
        if self._estop:
            raise EmergencyStopError("Emergency stop still pressed, release it before the reset")
        self.commands.append(("reset",))

    # operator feedback

    def raise_alarm(self, code: ErrorCode, message: str) -> None:
        log.error("ALARM [%s] : %s", ErrorCode(code).value, message)
        self.alarms.append((ErrorCode(code), message))

    # helpers for tests

    def command_names(self) -> list[str]:
        return [command[0] for command in self.commands]

    def _start(self, *command):
        """Record a command; a scripted E-stop strikes right here, as the command starts."""
        self.commands.append(command)
        if self._estop_at_command == len(self.commands):
            self._estop = True
        if self._estop:
            raise EmergencyStopError(f"Emergency stop during {command[0]}")
