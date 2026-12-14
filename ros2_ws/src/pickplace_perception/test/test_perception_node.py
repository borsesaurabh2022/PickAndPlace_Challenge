# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""perception_node through its ROS interfaces: frames in, annotated images out, the detect_parts service."""

import os
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.srv import DetectParts
from pickplace_perception.perception_node import PerceptionNode

DATA = Path(__file__).parent / "data"
NAMESPACE = f"/test_perception_{os.getpid()}"  # away from nodes that may run on the same machine
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.fixture
def nodes():
    rclpy.init()
    perception = PerceptionNode(namespace=NAMESPACE)
    tester = rclpy.create_node("tester", namespace=NAMESPACE)
    executor = SingleThreadedExecutor()
    executor.add_node(perception)
    executor.add_node(tester)
    yield perception, tester, executor
    executor.shutdown()
    tester.destroy_node()
    perception.destroy_node()
    rclpy.shutdown()


def spin_until(executor, done, timeout_s=5.0):
    for _ in range(int(timeout_s / 0.1)):
        if done():
            return True
        executor.spin_once(timeout_sec=0.1)
    return done()


def publish_frame(nodes, publisher, image):
    """Publish one frame like camera_node does and wait until perception_node has processed it."""
    perception, tester, executor = nodes
    msg = CvBridge().cv2_to_imgmsg(image, encoding="bgr8")
    msg.header.frame_id = "camera_optical_frame"
    msg.header.stamp = tester.get_clock().now().to_msg()
    publisher.publish(msg)
    assert spin_until(executor, lambda: perception.header == msg.header), "perception_node got no frame"
    return msg


def detect(nodes, method):
    _, tester, executor = nodes
    client = tester.create_client(DetectParts, "detect_parts")
    assert client.wait_for_service(timeout_sec=5.0)
    future = client.call_async(DetectParts.Request(method=method))
    executor.spin_until_future_complete(future, timeout_sec=10.0)
    assert future.done(), "detect_parts did not answer"
    return future.result()


def test_no_image_yet(nodes):
    response = detect(nodes, "threshold")

    assert response.error_code == ErrorCodes.NO_IMAGE
    assert len(response.parts) == 0


def test_parts_of_the_latest_frame_in_pixels(nodes):
    _, tester, _ = nodes
    publisher = tester.create_publisher(Image, "image_raw", LATCHED)
    frame = publish_frame(nodes, publisher, cv2.imread(str(DATA / "six_objects.jpg")))

    # the two white parts on white paper are only found by their edges, see test_detection.py
    for method, expected in (("threshold", 4), ("edges", 6)):
        response = detect(nodes, method)

        assert response.error_code == ErrorCodes.NONE, response.message
        assert len(response.parts) == expected
        assert response.header == frame.header
        assert (response.image_width, response.image_height) == (2016, 1512)
        for part in response.parts:
            assert 0 < part.u < 2016 and 0 < part.v < 1512
            assert -90 < part.angle_deg <= 90


def test_one_annotated_image_per_frame(nodes):
    perception, tester, executor = nodes
    annotated = []
    tester.create_subscription(Image, "annotated_image", annotated.append, LATCHED)
    publisher = tester.create_publisher(Image, "image_raw", LATCHED)
    image = cv2.imread(str(DATA / "four_objects.jpg"))
    # connected before the first frame, so the resend for new viewers has nothing to send yet
    assert spin_until(executor, lambda: perception.annotated_pub.get_subscription_count() == 1)
    spin_until(executor, lambda: False, timeout_s=0.3)

    # a saved image is one frame, a webcam a stream of them
    stamps = []
    for _ in range(3):
        stamps.append(publish_frame(nodes, publisher, image).header.stamp)
        spin_until(executor, lambda: len(annotated) == len(stamps))

    assert [msg.header.stamp for msg in annotated] == stamps
    assert annotated[0].width == image.shape[1]
    assert annotated[0].height > image.shape[0]  # the info bar is added below the image


def test_viewer_started_later_gets_the_annotated_image(nodes):
    _, tester, executor = nodes
    publisher = tester.create_publisher(Image, "image_raw", LATCHED)
    frame = publish_frame(nodes, publisher, cv2.imread(str(DATA / "six_objects.jpg")))  # 2016 x 1512

    # subscribed like rqt_image_view (best effort, volatile) after the single image was annotated
    annotated = []
    tester.create_subscription(Image, "annotated_image", annotated.append, qos_profile_sensor_data)

    assert spin_until(executor, lambda: annotated), "the viewer got no annotated image"
    assert annotated[-1].header == frame.header
    assert annotated[-1].width == 1024  # scaled down, best-effort viewers in other processes lose larger images


@pytest.mark.parametrize("method", ["sobel", ""])
def test_unknown_method_is_rejected(nodes, method):
    response = detect(nodes, method)

    assert response.error_code == ErrorCodes.INVALID_METHOD
    assert len(response.parts) == 0
