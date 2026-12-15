# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Pixels of the calibrated camera to robot base coordinates, fitted from the calibration points.

The camera looks straight down at the table, so a pixel maps onto the table with an affine transform,
robot (x, y) = A @ (u, v) + t. Four point pairs give eight equations for six unknowns, so the fit also
shows whether the points agree with each other.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np

from pickplace_calibration.errors import CalibrationError
from pickplace_msgs.msg import ErrorCodes

# points that disagree by more than this point to a typo or a swapped pair
MAX_RESIDUAL_MM = 1.0


def normalize_angle(angle_deg):
    """Bring an angle into (-90, 90]. A rectangle looks the same after a half turn."""
    angle_deg %= 180.0
    if angle_deg > 90.0:
        angle_deg -= 180.0
    return angle_deg


class Calibration:
    """Fitted once from the calibration points, then applied to every detected part."""

    def __init__(self, pixel_points, robot_points_mm, resolution=(640, 480), max_residual_mm=MAX_RESIDUAL_MM):
        # flat lists [u, v, u, v, ...] as ROS parameters hold them, or lists of pairs
        pixels = np.asarray(pixel_points, dtype=float).ravel()
        robot = np.asarray(robot_points_mm, dtype=float).ravel()
        if pixels.size % 2 or pixels.size != robot.size or pixels.size < 6:
            raise CalibrationError(
                ErrorCodes.CALIBRATION_INVALID,
                f"Calibration needs at least 3 matching (u, v) and (x, y) pairs "
                f"(got {pixels.size} pixel and {robot.size} robot values)",
            )
        pixels, robot = pixels.reshape(-1, 2), robot.reshape(-1, 2)

        # solve [u v 1] @ m = [x y] for the 3 x 2 matrix m in the least-squares sense
        design = np.column_stack([pixels, np.ones(len(pixels))])
        m, _, rank, _ = np.linalg.lstsq(design, robot, rcond=None)
        if rank < 3:
            raise CalibrationError(ErrorCodes.CALIBRATION_INVALID, "Calibration points lie on one line")

        residuals = np.linalg.norm(design @ m - robot, axis=1)
        if residuals.max() > max_residual_mm:
            raise CalibrationError(
                ErrorCodes.CALIBRATION_INVALID,
                f"Calibration points inconsistent by {residuals.max():.1f} mm (check for a typo or swapped point)",
            )

        self.matrix = m[:2].T  # robot_mm = matrix @ (u, v) + offset
        self.offset = m[2]
        self.resolution = (int(resolution[0]), int(resolution[1]))
        self.residual_mm = float(residuals.max())
        self._area = cv2.convexHull(pixels.astype(np.float32))

    def scale_to_camera(self, u, v, image_size):
        """Pixel of an image of any size -> pixel of the calibrated camera image (same aspect ratio)."""
        width, height = image_size
        cam_width, cam_height = self.resolution
        if abs(width / height - cam_width / cam_height) > 0.01:
            raise CalibrationError(
                ErrorCodes.INVALID_IMAGE,
                f"Image {width}x{height} does not match the {cam_width}x{cam_height} calibration "
                "(different aspect ratio)",
            )
        return u * cam_width / width, v * cam_height / height

    def to_robot_mm(self, u, v):
        x, y = self.matrix @ (u, v) + self.offset
        return float(x), float(y)

    def to_robot_yaw(self, angle_deg):
        """Image angle -> robot yaw, both in degrees within (-90, 90].

        The direction is sent through the same transform as the points, so an axis swap or a
        mirrored camera is handled by the calibration itself.
        """
        a = math.radians(angle_deg)
        dx, dy = self.matrix @ (math.cos(a), math.sin(a))
        return normalize_angle(round(math.degrees(math.atan2(dy, dx)), 6))  # 90.0000001 must not become -90

    def is_inside(self, u, v):
        """Check whether the pixel lies within the area spanned by the calibration points."""
        return cv2.pointPolygonTest(self._area, (float(u), float(v)), False) >= 0


@dataclass(frozen=True)
class RobotTarget:
    x: float  # m, robot base frame
    y: float  # m
    pick_z: float  # m
    approach_z: float  # m, straight above the pick pose
    yaw_deg: float
    orientation: tuple  # quaternion (x, y, z, w): tool pointing down, turned by yaw
    in_calibrated_area: bool


def pick_target(calibration, part, image_size, pick_height_mm=20.0, approach_offset_mm=50.0):
    """Robot target of one part, in metres as ROS expects.

    part: anything with u, v and angle_deg in pixels of an image of image_size, e.g. a pickplace_msgs/DetectedPart.
    """
    u, v = calibration.scale_to_camera(part.u, part.v, image_size)
    x_mm, y_mm = calibration.to_robot_mm(u, v)
    yaw = calibration.to_robot_yaw(part.angle_deg)
    return RobotTarget(
        x=x_mm / 1000.0,
        y=y_mm / 1000.0,
        pick_z=pick_height_mm / 1000.0,
        approach_z=(pick_height_mm + approach_offset_mm) / 1000.0,
        yaw_deg=yaw,
        orientation=tool_down_quaternion(yaw),
        in_calibrated_area=calibration.is_inside(u, v),
    )


def tool_down_quaternion(yaw_deg):
    """Orientation of a tool pointing straight down and turned by yaw, in ROS order (x, y, z, w).

    roll = 180 deg (tool down), pitch = 0, yaw about the robot z-axis: q = q_z(yaw) * q_x(180 deg).
    """
    half = math.radians(yaw_deg) / 2.0
    return (math.cos(half), math.sin(half), 0.0, 0.0)
