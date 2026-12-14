# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Pixel to robot coordinates, the 6D pick target, and rejection of a broken calibration."""

import math

import pytest

from pickplace_calibration.calibration import Calibration
from pickplace_calibration.calibration import pick_target
from pickplace_calibration.errors import CalibrationError
from pickplace_msgs.msg import DetectedPart
from pickplace_msgs.msg import ErrorCodes

# calibration points from the assignment, flat as the ROS parameters hold them
PIXEL_POINTS = [100, 100, 540, 100, 540, 380, 100, 380]
ROBOT_POINTS_MM = [150, -150, 150, 70, 290, 70, 290, -150]

# the four calibration points, plus the image centre, which is not one of them
PIXEL_TO_ROBOT = {
    "point1": ((100, 100), (150, -150)),
    "point2": ((540, 100), (150, 70)),
    "point3": ((540, 380), (290, 70)),
    "point4": ((100, 380), (290, -150)),
    "centre": ((320, 240), (220, -40)),
}


@pytest.fixture(scope="module")
def calibration():
    return Calibration(PIXEL_POINTS, ROBOT_POINTS_MM)


@pytest.mark.parametrize("pixel, robot", PIXEL_TO_ROBOT.values(), ids=PIXEL_TO_ROBOT.keys())
def test_pixel_to_robot(calibration, pixel, robot):
    assert calibration.to_robot_mm(*pixel) == pytest.approx(robot, abs=1e-6)


def test_pick_target_is_tool_down_6d_pose_in_metres(calibration):
    # A part in the middle of a 2016 x 1512 photo, turned 30 deg. Scaled to the calibrated
    # 640 x 480 it sits at (320, 240) -> robot (220, -40) mm, yaw 90 - 30 = 60 deg.
    part = DetectedPart(part_id=1, u=1008.0, v=756.0, angle_deg=30.0)

    target = pick_target(calibration, part, (2016, 1512))

    assert (target.x, target.y) == pytest.approx((0.220, -0.040), abs=1e-9)
    assert (target.pick_z, target.approach_z) == pytest.approx((0.020, 0.070))
    assert target.yaw_deg == pytest.approx(60)
    # roll 180 (tool down), pitch 0, yaw 60 -> (x, y, z, w) = (cos 30, sin 30, 0, 0)
    half = math.radians(60) / 2
    assert target.orientation == pytest.approx((math.cos(half), math.sin(half), 0, 0))
    assert target.in_calibrated_area


def test_inconsistent_calibration_is_rejected():
    typo = [150, -150, 150, 70, 209, 70, 290, -150]  # 290 typed as 209 in point 3

    with pytest.raises(CalibrationError) as error:
        Calibration(PIXEL_POINTS, typo)

    assert error.value.code == ErrorCodes.CALIBRATION_INVALID
