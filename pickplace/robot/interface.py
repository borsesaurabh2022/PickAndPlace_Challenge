"""The robot contract: everything the cycle may ask of a robot, fake, simulated or real.

Poses are in the robot base frame (pickplace.pose.Pose). Moves block until the robot has arrived.
"""

from abc import ABC, abstractmethod

from pickplace.errors import ErrorCode, PickPlaceError
from pickplace.pose import Pose

# names of the digital inputs
PART_PRESENT = "part_present"  # a part is ready to be picked


class RobotError(PickPlaceError):
    """The robot refused a command or could not finish it, e.g. an unreachable pose."""


class EmergencyStopError(RobotError):
    """The emergency stop is active: motion was refused or interrupted."""

    def __init__(self, message: str = "Emergency stop active"):
        super().__init__(ErrorCode.EMERGENCY_STOP, message)


class RobotInterface(ABC):
    # moves: raise EmergencyStopError if the E-stop is active before or during the move,
    # and RobotError(POSE_UNREACHABLE) if the pose is outside the workspace

    @abstractmethod
    def move_joint(self, pose: Pose) -> None:
        """Fast move through free space; the path to the pose is not a straight line."""

    @abstractmethod
    def move_linear(self, pose: Pose) -> None:
        """Straight-line move, used near the table to go down to and up from a part."""

    # gripper

    @abstractmethod
    def open_gripper(self) -> None: ...

    @abstractmethod
    def close_gripper(self) -> None: ...

    @abstractmethod
    def gripper_holds_part(self) -> bool:
        """Gripper feedback: True if a part is held between the fingers."""

    # inputs

    @abstractmethod
    def read_input(self, name: str) -> bool:
        """State of a digital input, e.g. PART_PRESENT."""

    # emergency stop

    @abstractmethod
    def estop_active(self) -> bool: ...

    @abstractmethod
    def stop(self) -> None:
        """Stop any motion at once."""

    @abstractmethod
    def reset(self) -> None:
        """Re-enable motion after the E-stop was released; raises EmergencyStopError if it is not."""

    # operator feedback

    @abstractmethod
    def raise_alarm(self, code: ErrorCode, message: str) -> None:
        """Report an alarm to the operator, e.g. on an HMI or a stack light."""
