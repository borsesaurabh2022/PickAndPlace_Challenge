"""Tests for Part 2: pixel to robot coordinates and the pick and approach poses."""

from dataclasses import astuple

import pytest

from pickplace.calibration.poses import pick_targets
from pickplace.calibration.transform import Calibration
from pickplace.perception.detection import Detection


@pytest.fixture(scope="module")
def calibration():
    return Calibration.from_file()  # the shipped config/calibration.yaml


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
    assert calibration.to_robot(*pixel) == pytest.approx(robot, abs=1e-6)


def test_pick_and_approach_poses(calibration):
    # A part in the middle of a 2016 x 1512 photo, turned 30 deg. Scaled to the calibrated
    # 640 x 480 it sits at the image centre (320, 240) -> robot (220, -40) mm, yaw 90 - 30 = 60 deg.
    part = Detection(id=7, center=(1008, 756), angle_deg=30, length=300, width=150,
                     corners=(), image_size=(2016, 1512))

    [target] = pick_targets([part], calibration)

    assert target.part_id == 7
    assert astuple(target.pick) == pytest.approx((220, -40, 20, 60), abs=1e-6)  # x, y, z, yaw
    assert astuple(target.approach) == pytest.approx((220, -40, 70, 60), abs=1e-6)  # 50 mm straight above
    assert target.in_calibrated_area
