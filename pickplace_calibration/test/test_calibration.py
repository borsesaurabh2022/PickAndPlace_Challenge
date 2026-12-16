# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Tests for Part 2: pixel to robot coordinates and the pick and approach poses."""

import math
from pathlib import Path

import pytest
import yaml

from pickplace_calibration.calibration import Calibration
from pickplace_calibration.calibration import pick_target
from pickplace_msgs.msg import DetectedPart

CONFIG = Path(__file__).parents[1] / "config" / "calibration.yaml"


@pytest.fixture(scope="module")
def config():
    with open(CONFIG) as file:
        return yaml.safe_load(file)["/**/calibration_node"]["ros__parameters"]  # the shipped config of the cell


@pytest.fixture(scope="module")
def calibration(config):
    return Calibration(config["pixel_points"], config["robot_points_mm"], config["resolution"])


# The four calibration points from the assignment, plus the image centre, which is not one of them.
PIXEL_TO_ROBOT = {
    "point1": ((100, 100), (150, -150)),
    "point2": ((540, 100), (150, 70)),
    "point3": ((540, 380), (290, 70)),
    "point4": ((100, 380), (290, -150)),
    "centre": ((320, 240), (220, -40)),
}


@pytest.mark.parametrize("pixel, robot", PIXEL_TO_ROBOT.values(), ids=PIXEL_TO_ROBOT.keys())
def test_pixel_to_robot(calibration, pixel, robot):
    assert calibration.to_robot_mm(*pixel) == pytest.approx(robot, abs=1e-6)


def test_pick_and_approach_poses(calibration, config):
    # A part in the middle of a 2016 x 1512 photo, turned 30 deg. Scaled to the calibrated
    # 640 x 480 it sits at the image centre (320, 240) -> robot (220, -40) mm, yaw 90 - 30 = 60 deg.
    part = DetectedPart(part_id=7, u=1008.0, v=756.0, angle_deg=30.0)

    target = pick_target(calibration, part, (2016, 1512), config["pick_height_mm"], config["approach_offset_mm"])

    assert (target.x, target.y) == pytest.approx((0.220, -0.040), abs=1e-9)  # metres, as ROS expects
    assert (target.pick_z, target.approach_z) == pytest.approx((0.020, 0.070))  # approach 50 mm straight above
    assert target.yaw_deg == pytest.approx(60)
    # tool pointing down: roll 180, pitch 0, yaw 60 -> quaternion (x, y, z, w) = (cos 30, sin 30, 0, 0)
    assert target.orientation == pytest.approx((math.cos(math.radians(30)), math.sin(math.radians(30)), 0, 0))
    assert target.in_calibrated_area
