# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Tests for frame acquisition. No webcam needed: FakeCapture stands in for cv2.VideoCapture."""

import os

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from pickplace_msgs.msg import ErrorCodes
from pickplace_perception.camera_node import CameraNode
from pickplace_perception.camera_node import WebcamReader
from pickplace_perception.errors import PerceptionError

NAMESPACE = f"/test_camera_{os.getpid()}"  # away from nodes that may run on the same machine


class FakeCapture:
    """Opens or not, then hands out the given frames one by one (None = a failed read)."""

    def __init__(self, opened=True, frames=()):
        self.opened = opened
        self.frames = list(frames)
        self.released = False

    def isOpened(self):
        return self.opened

    def set(self, prop, value):  # noqa: A003, the name of cv2.VideoCapture.set
        return True

    def read(self):
        if not self.frames:
            return False, None
        frame = self.frames.pop(0)
        return frame is not None, frame

    def release(self):
        self.released = True


def gray_image(value, width=640, height=480):
    return np.full((height, width, 3), value, np.uint8)


def use_captures(monkeypatch, captures):
    """Let cv2.VideoCapture hand out these fake captures, one per connection attempt."""
    not_yet_used = list(captures)
    monkeypatch.setattr(cv2, "VideoCapture", lambda device, api: not_yet_used.pop(0))


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_webcam_returns_live_frame(monkeypatch):
    dark, bright = gray_image(10), gray_image(200)
    capture = FakeCapture(frames=[dark, dark, bright])
    use_captures(monkeypatch, [capture])
    webcam = WebcamReader("/dev/video0", warmup_frames=2)

    frame = webcam.read()
    webcam.close()

    assert webcam.name == "webcam /dev/video0"
    assert frame.mean() == 200  # the two dark warm-up frames were skipped
    assert capture.released  # the webcam is freed for other programs


def test_missing_webcam_is_retried(monkeypatch, ros):
    attempts = [FakeCapture(opened=False) for _ in range(3)]  # one per connection attempt
    use_captures(monkeypatch, attempts)
    camera = CameraNode(
        namespace=NAMESPACE,
        parameter_overrides=[
            Parameter("attempts", value=3),
            Parameter("retry_delay", value=0.05),
            Parameter("exit_on_failure", value=True),  # give up after the last attempt instead of retrying slowly
        ],
    )

    with pytest.raises(PerceptionError) as error:
        for _ in range(100):
            rclpy.spin_once(camera, timeout_sec=0.05)
    camera.destroy_node()

    assert error.value.code == ErrorCodes.CAMERA_UNAVAILABLE
    assert str(error.value).startswith("[CAMERA_UNAVAILABLE] : No frame from webcam /dev/video0 after 3 attempts")
    assert error.value.__cause__.code == ErrorCodes.WEBCAM_MISSING  # the reason travels with the error
    assert all(capture.released for capture in attempts)


def test_failed_read_reconnects(monkeypatch):
    broken = FakeCapture(frames=[None])  # opens, but the first read fails
    working = FakeCapture(frames=[gray_image(200)])
    use_captures(monkeypatch, [broken, working])
    webcam = WebcamReader("/dev/video0", warmup_frames=0)

    with pytest.raises(PerceptionError) as error:
        webcam.read()
    frame = webcam.read()  # camera_node's next attempt

    assert error.value.code == ErrorCodes.WEBCAM_READ_FAILED
    assert str(error.value) == "[WEBCAM_READ_FAILED] : Webcam /dev/video0 returned no frame"
    assert broken.released  # the failed connection was dropped, not reused
    assert frame.mean() == 200  # the frame comes from the new connection


def test_local_image_is_published_once(tmp_path, ros):
    photo = tmp_path / "photo.png"
    cv2.imwrite(str(photo), gray_image(123))
    camera = CameraNode(
        namespace=NAMESPACE,
        parameter_overrides=[Parameter("source", value="image"), Parameter("image_path", value=str(photo))],
    )
    tester = rclpy.create_node("tester", namespace=NAMESPACE)
    frames = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tester.create_subscription(Image, "image_raw", frames.append, latched)
    executor = SingleThreadedExecutor()
    executor.add_node(camera)
    executor.add_node(tester)

    for _ in range(30):  # 3 s, long enough for 15 frames at the default 5 Hz
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()
    tester.destroy_node()
    camera.destroy_node()

    assert len(frames) == 1  # a saved image is one frame, not a stream
    assert (frames[0].width, frames[0].height, frames[0].encoding) == (640, 480, "bgr8")
    assert np.frombuffer(bytes(frames[0].data), np.uint8).mean() == 123
