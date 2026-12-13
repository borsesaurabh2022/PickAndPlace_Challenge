"""Robot pose, shared by the calibration, the robot and the cycle."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    """Gripper pose in the robot base frame: the tool points straight down, yaw turns it about z."""

    x: float  # mm
    y: float  # mm
    z: float  # mm
    yaw: float  # deg, counter-clockwise about +z seen from above, in (-90, 90]
