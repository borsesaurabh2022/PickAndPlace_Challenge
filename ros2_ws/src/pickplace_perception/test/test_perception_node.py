# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""perception_node through its ROS interfaces: an image in, the detect_parts service, the annotated image out."""

import os
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.srv import DetectParts
from pickplace_perception.errors import PerceptionError
from pickplace_perception.perception_node import PerceptionNode

DATA = Path(__file__).parent / "data"
NAMESPACE = f"/test_perception_{os.getpid()}"  # away from nodes that may run on the same machine
BRIEF_CALIBRATION = [
    Parameter("calibration.pixel_points", value=[100.0, 100.0, 540.0, 100.0, 540.0, 380.0, 100.0, 380.0]),
    Parameter("calibration.robot_points_mm", value=[150.0, -150.0, 150.0, 70.0, 290.0, 70.0, 290.0, -150.0]),
]


@pytest.fixture
def nodes():
    rclpy.init()
    perception = PerceptionNode(namespace=NAMESPACE, parameter_overrides=BRIEF_CALIBRATION)
    tester = rclpy.create_node("tester", namespace=NAMESPACE)
    executor = SingleThreadedExecutor()
    executor.add_node(perception)
    executor.add_node(tester)
    yield perception, tester, executor
    executor.shutdown()
    tester.destroy_node()
    perception.destroy_node()
    rclpy.shutdown()


def send_image(nodes, name):
    """Publish the image until perception_node has it (discovery takes a moment) and return what it got."""
    perception, tester, executor = nodes
    publisher = tester.create_publisher(Image, "image_raw", qos_profile_sensor_data)
    msg = CvBridge().cv2_to_imgmsg(cv2.imread(str(DATA / name)), encoding="bgr8")
    msg.header.frame_id = "camera_optical_frame"
    for _ in range(50):
        msg.header.stamp = tester.get_clock().now().to_msg()
        publisher.publish(msg)
        executor.spin_once(timeout_sec=0.1)
        if perception.latest_image is not None:
            return perception.latest_image
    pytest.fail("perception_node received no image")


def detect(nodes, method=""):
    _, tester, executor = nodes
    client = tester.create_client(DetectParts, "detect_parts")
    assert client.wait_for_service(timeout_sec=5.0)
    future = client.call_async(DetectParts.Request(method=method))
    executor.spin_until_future_complete(future, timeout_sec=10.0)
    assert future.done(), "detect_parts did not answer"
    return future.result()


def test_no_image_yet(nodes):
    response = detect(nodes)

    assert response.error_code == ErrorCodes.NO_IMAGE
    assert len(response.parts) == 0


def test_parts_become_tool_down_pick_poses(nodes):
    _, tester, executor = nodes
    annotated = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tester.create_subscription(Image, "annotated_image", annotated.append, latched)
    image = send_image(nodes, "four_objects.jpg")  # 640 x 480, the calibrated resolution

    response = detect(nodes, "threshold")

    assert response.error_code == ErrorCodes.NONE, response.message
    assert len(response.parts) == 4
    assert response.header.frame_id == "base_link"
    assert response.header.stamp == image.header.stamp
    for part in response.parts:
        # the brief's calibration points give x = 0.5 v + 100 mm and y = 0.5 u - 200 mm
        assert part.pick.position.x == pytest.approx((0.5 * part.v + 100.0) / 1000.0, abs=1e-6)
        assert part.pick.position.y == pytest.approx((0.5 * part.u - 200.0) / 1000.0, abs=1e-6)
        assert part.pick.position.z == pytest.approx(0.020)
        assert (part.approach.position.x, part.approach.position.y) == (part.pick.position.x, part.pick.position.y)
        assert part.approach.position.z == pytest.approx(0.070)
        # tool pointing down: a half turn about a horizontal axis, so the z and w terms are zero
        q = part.pick.orientation
        assert (q.z, q.w) == pytest.approx((0.0, 0.0), abs=1e-9)
        assert q.x**2 + q.y**2 == pytest.approx(1.0)

    for _ in range(50):
        if annotated:
            break
        executor.spin_once(timeout_sec=0.1)
    assert annotated, "no annotated image published"
    assert annotated[0].width == image.width
    assert annotated[0].height > image.height  # the info bar is added below the image


def test_unknown_method_is_rejected(nodes):
    send_image(nodes, "four_objects.jpg")

    response = detect(nodes, "sobel")

    assert response.error_code == ErrorCodes.INVALID_METHOD
    assert len(response.parts) == 0


def test_broken_calibration_stops_node():
    swapped = [150.0, -150.0, 150.0, 70.0, 290.0, -150.0, 290.0, 70.0]  # last two robot points swapped
    rclpy.init()
    try:
        with pytest.raises(PerceptionError) as error:
            PerceptionNode(
                namespace=NAMESPACE,
                parameter_overrides=[BRIEF_CALIBRATION[0], Parameter("calibration.robot_points_mm", value=swapped)],
            )
        assert error.value.code == ErrorCodes.CALIBRATION_INVALID
    finally:
        rclpy.shutdown()
