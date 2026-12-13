"""Tests for frame acquisition. No webcam needed: FakeCapture stands in for cv2.VideoCapture."""

import logging

import cv2
import numpy as np
import pytest

from pickplace.errors import ErrorCode
from pickplace.perception.camera import CameraSource, FrameAcquisitionError, ImageFileSource, WebcamSource


class FakeCapture:
    """Opens or not, then hands out the given frames one by one (None = a failed read)."""

    def __init__(self, opened=True, frames=()):
        self.opened = opened
        self.frames = list(frames)
        self.released = False

    def isOpened(self):
        return self.opened

    def set(self, prop, value):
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


def test_webcam_returns_live_frame():
    dark, bright = gray_image(10), gray_image(200)
    capture = FakeCapture(frames=[dark, dark, bright])
    webcam = WebcamSource(0, warmup_frames=2, capture_factory=lambda index: capture)
    waits = []

    with CameraSource(camera=webcam, sleep=waits.append) as source:
        frame = source.read()

    assert frame.is_live
    assert frame.source == "camera 0"
    assert frame.image.mean() == 200  # the two dark warm-up frames were skipped
    assert waits == []  # worked on the first attempt, so no retry
    assert capture.released  # the webcam is freed for other programs


def test_missing_webcam_is_retried(caplog):
    caplog.set_level(logging.INFO)
    attempts = [FakeCapture(opened=False) for _ in range(3)]  # one per connection attempt
    not_yet_used = list(attempts)
    webcam = WebcamSource(0, capture_factory=lambda index: not_yet_used.pop(0))
    waits = []
    source = CameraSource(camera=webcam, attempts=3, retry_delay_s=1.0, sleep=waits.append)

    with pytest.raises(FrameAcquisitionError) as error:
        source.read()

    assert error.value.code == ErrorCode.CAMERA_UNAVAILABLE
    assert str(error.value).startswith("[CameraUnavailable] : ")
    assert error.value.__cause__.code == ErrorCode.WEBCAM_MISSING  # the reason travels with the error
    errors = [r.getMessage() for r in caplog.records if r.levelno == logging.ERROR]
    assert len(errors) == 3
    assert all("[WebcamMissing] : Webcam 0 not available" in message for message in errors)
    assert waits == [1.0, 1.0]  # a wait between attempts, none after the last one
    assert all(capture.released for capture in attempts)


def test_failed_read_reconnects(caplog):
    broken = FakeCapture(frames=[None])  # opens, but the first read fails
    working = FakeCapture(frames=[gray_image(200)])
    connections = [broken, working]
    webcam = WebcamSource(0, warmup_frames=0, capture_factory=lambda index: connections.pop(0))
    waits = []

    frame = CameraSource(camera=webcam, sleep=waits.append).read()

    assert frame.is_live
    assert frame.image.mean() == 200  # the frame comes from the new connection
    assert broken.released  # the failed connection was dropped, not reused
    assert waits == [1.0]  # one retry was enough
    assert "[WebcamReadFailed] : Webcam 0 is open but returned no frame" in caplog.text


def test_falls_back_to_local_image(tmp_path, caplog):
    photo = tmp_path / "photo.png"
    cv2.imwrite(str(photo), gray_image(123))
    webcam = WebcamSource(0, capture_factory=lambda index: FakeCapture(opened=False))
    waits = []
    source = CameraSource(camera=webcam, image=ImageFileSource(photo), attempts=2, sleep=waits.append)

    frame = source.read()

    assert not frame.is_live  # a stored photo, not what the camera sees right now
    assert frame.source == f"image file {photo}"
    assert frame.image.mean() == 123
    assert waits == [1.0]  # the webcam was still tried twice before falling back
    assert "falling back" in caplog.text
