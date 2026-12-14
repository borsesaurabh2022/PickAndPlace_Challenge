# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""calibration_node through its services, with a fake perception that answers detect_parts."""

import math
import os

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter

from pickplace_calibration.calibration_node import CalibrationNode
from pickplace_calibration.errors import CalibrationError
from pickplace_msgs.msg import DetectedPart
from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.srv import DetectParts
from pickplace_msgs.srv import GetPickTargets
from pickplace_msgs.srv import PixelToRobot

NAMESPACE = f"/test_calibration_{os.getpid()}"  # away from nodes that may run on the same machine
PIXEL_POINTS = [100.0, 100.0, 540.0, 100.0, 540.0, 380.0, 100.0, 380.0]
ROBOT_POINTS_MM = [150.0, -150.0, 150.0, 70.0, 290.0, 70.0, 290.0, -150.0]
BRIEF_CALIBRATION = [
    Parameter("pixel_points", value=PIXEL_POINTS),
    Parameter("robot_points_mm", value=ROBOT_POINTS_MM),
]


@pytest.fixture
def nodes():
    rclpy.init()
    calibration = CalibrationNode(namespace=NAMESPACE, parameter_overrides=BRIEF_CALIBRATION)
    tester = rclpy.create_node("tester", namespace=NAMESPACE)
    # several threads, as in calibration_node's main: it waits for perception inside a callback
    executor = MultiThreadedExecutor()
    executor.add_node(calibration)
    executor.add_node(tester)
    yield tester, executor
    executor.shutdown()
    tester.destroy_node()
    calibration.destroy_node()
    rclpy.shutdown()


def call(nodes, srv_type, name, request):
    tester, executor = nodes
    client = tester.create_client(srv_type, name)
    assert client.wait_for_service(timeout_sec=5.0), f"no {name} service"
    future = client.call_async(request)
    executor.spin_until_future_complete(future, timeout_sec=10.0)
    assert future.done(), f"{name} did not answer"
    return future.result()


def fake_perception(tester, response):
    """Answer detect_parts like perception_node, and record the requested methods."""
    requests = []

    def detect_parts_cb(request, _):
        requests.append(request.method)
        return response

    tester.create_service(DetectParts, "detect_parts", detect_parts_cb)
    return requests


@pytest.mark.parametrize(
    "pixel, robot_mm",
    [((100, 100), (150, -150)), ((540, 100), (150, 70)), ((540, 380), (290, 70)), ((100, 380), (290, -150))],
    ids=["point1", "point2", "point3", "point4"],
)
def test_pixel_to_robot_gives_the_calibration_points_of_the_brief(nodes, pixel, robot_mm):
    request = PixelToRobot.Request(u=float(pixel[0]), v=float(pixel[1]), angle_deg=0.0)

    response = call(nodes, PixelToRobot, "pixel_to_robot", request)

    assert response.error_code == ErrorCodes.NONE
    pick = response.pick.position
    assert (pick.x * 1000, pick.y * 1000, pick.z * 1000) == pytest.approx((*robot_mm, 20.0))
    assert response.approach.position.z == pytest.approx(0.070)
    assert response.in_calibrated_area


def test_get_pick_targets_converts_what_perception_detects(nodes):
    tester, _ = nodes
    # a part in the middle of a 2016 x 1512 photo, turned 30 deg: (320, 240) in the calibrated 640 x 480
    detected = DetectParts.Response(image_width=2016, image_height=1512, error_code=ErrorCodes.NONE)
    detected.header.stamp.sec = 42
    detected.parts = [DetectedPart(part_id=1, u=1008.0, v=756.0, angle_deg=30.0)]
    requests = fake_perception(tester, detected)

    response = call(nodes, GetPickTargets, "get_pick_targets", GetPickTargets.Request(method="edges"))

    assert response.error_code == ErrorCodes.NONE, response.message
    assert requests == ["edges"]  # the method is passed on to perception
    assert response.header.frame_id == "base_link"
    assert response.header.stamp.sec == 42  # the time the image was taken
    [target] = response.targets
    assert target.detection == detected.parts[0]
    pick = target.pick.position
    assert (pick.x, pick.y, pick.z) == pytest.approx((0.220, -0.040, 0.020))
    assert target.approach.position.z == pytest.approx(0.070)
    # tool pointing down, yaw 90 - 30 = 60 deg: (x, y, z, w) = (cos 30, sin 30, 0, 0)
    q = target.pick.orientation
    assert (q.x, q.y, q.z, q.w) == pytest.approx((math.cos(math.radians(30)), math.sin(math.radians(30)), 0, 0))
    assert target.in_calibrated_area


@pytest.mark.parametrize("perception_running", [False, True], ids=["no_perception", "no_parts"])
def test_perception_problems_are_reported(nodes, perception_running):
    tester, _ = nodes
    if perception_running:
        fake_perception(
            tester, DetectParts.Response(error_code=ErrorCodes.NO_PARTS_FOUND, message="No parts detected")
        )

    response = call(nodes, GetPickTargets, "get_pick_targets", GetPickTargets.Request(method="threshold"))

    expected = ErrorCodes.NO_PARTS_FOUND if perception_running else ErrorCodes.PERCEPTION_UNAVAILABLE
    assert response.error_code == expected
    assert len(response.targets) == 0


def test_broken_calibration_stops_node():
    swapped = [150.0, -150.0, 150.0, 70.0, 290.0, -150.0, 290.0, 70.0]  # last two robot points swapped
    rclpy.init()
    try:
        with pytest.raises(CalibrationError) as error:
            CalibrationNode(
                namespace=NAMESPACE,
                parameter_overrides=[BRIEF_CALIBRATION[0], Parameter("robot_points_mm", value=swapped)],
            )
        assert error.value.code == ErrorCodes.CALIBRATION_INVALID
    finally:
        rclpy.shutdown()
