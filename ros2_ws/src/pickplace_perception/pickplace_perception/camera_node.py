#!/usr/bin/env python3
# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Publish frames on image_raw from a webcam, a saved image, or the webcam with the image as fallback.

A failing source is retried, and the node exits only when exit_on_failure is set.
"""

from pathlib import Path
import sys
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String

from pickplace_msgs.msg import ErrorCodes
from pickplace_perception.errors import PerceptionError

SOURCES = ("webcam", "image", "auto")
REQUESTED_RESOLUTION = (640, 480)  # the calibrated camera of the brief, drivers may ignore it


class WebcamReader:
    """Webcam through OpenCV, the first frames are dropped while auto-exposure settles."""

    def __init__(self, index, warmup_frames):
        self.index = index
        self.name = f"webcam {index}"
        self.warmup_frames = warmup_frames
        self.capture = None

    def read(self):
        if self.capture is None:
            self._open()
        return self._grab()

    def close(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None

    def _open(self):
        capture = cv2.VideoCapture(self.index)
        if not capture.isOpened():
            capture.release()
            raise PerceptionError(
                ErrorCodes.WEBCAM_MISSING, f"Webcam {self.index} not available (disconnected, in use or no permission)"
            )
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, REQUESTED_RESOLUTION[0])
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, REQUESTED_RESOLUTION[1])
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # read slower than the camera runs: keep only the newest frame
        self.capture = capture
        for _ in range(self.warmup_frames):
            self._grab()

    def _grab(self):
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.close()  # the next read reconnects
            raise PerceptionError(ErrorCodes.WEBCAM_READ_FAILED, f"Webcam {self.index} returned no frame")
        return frame


class ImageReader:
    """Saved image, read once and then served like a still camera."""

    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.name = f"image {self.path.name}"
        self.image = None

    def read(self):
        if self.image is None:
            if not self.path.is_file():
                raise PerceptionError(ErrorCodes.IMAGE_MISSING, f"Image not found: {self.path}")
            image = cv2.imread(str(self.path), cv2.IMREAD_COLOR)
            if image is None:
                raise PerceptionError(
                    ErrorCodes.IMAGE_UNREADABLE, f"Image cannot be read: {self.path} (corrupt or unsupported format)"
                )
            self.image = image
        return self.image

    def close(self):
        pass


class CameraNode(Node):

    def __init__(self):
        super().__init__("camera_node")

        self.source = self.declare_parameter("source", "webcam").value
        camera_index = self.declare_parameter("camera_index", 0).value
        image_path = self.declare_parameter("image_path", "").value
        self.attempts = self.declare_parameter("attempts", 3).value
        self.retry_delay = self.declare_parameter("retry_delay", 1.0).value
        self.reconnect_delay = self.declare_parameter("reconnect_delay", 5.0).value
        self.exit_on_failure = self.declare_parameter("exit_on_failure", False).value
        warmup_frames = self.declare_parameter("warmup_frames", 5).value
        publish_rate = self.declare_parameter("publish_rate", 5.0).value
        self.frame_id = self.declare_parameter("frame_id", "camera_optical_frame").value

        if self.source not in SOURCES:
            raise ValueError(f"Invalid source '{self.source}', use one of: {', '.join(SOURCES)}")
        if self.source != "webcam" and not image_path:
            raise ValueError(f"Source '{self.source}' needs image_path")
        if publish_rate <= 0 or self.attempts < 1:
            raise ValueError("publish_rate must be positive and attempts at least 1")

        webcam = WebcamReader(camera_index, warmup_frames)
        image = ImageReader(image_path) if image_path else None
        self.reader = image if self.source == "image" else webcam
        self.fallback = image if self.source == "auto" else None
        self.failures = 0
        self.next_attempt = 0.0  # time.monotonic() before which a failed source is left alone
        self.announced = None  # source last published on image_source

        self.bridge = CvBridge()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.image_pub = self.create_publisher(Image, "image_raw", qos_profile_sensor_data)
        self.source_pub = self.create_publisher(String, "image_source", latched)
        self.create_timer(1.0 / publish_rate, self.capture_cb)
        self.get_logger().info(f"Camera node started with {self.reader.name}")

    def capture_cb(self):
        if time.monotonic() < self.next_attempt:
            return
        try:
            frame = self.reader.read()
        except PerceptionError as error:
            self.handle_failure(error)
            return

        if self.failures:
            self.get_logger().info(f"Frames from {self.reader.name} again")
            self.failures = 0
        if self.announced != self.reader.name:
            self.source_pub.publish(String(data=self.reader.name))
            self.announced = self.reader.name
            self.get_logger().info(f"Publishing {self.reader.name} on {self.image_pub.topic_name}")

        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.image_pub.publish(msg)

    def handle_failure(self, error):
        self.failures += 1
        if self.failures <= self.attempts:
            self.get_logger().error(f"Attempt {self.failures}/{self.attempts} failed: {error}")
        if self.failures < self.attempts:
            self.next_attempt = time.monotonic() + self.retry_delay
            return

        if self.fallback is not None:
            self.get_logger().warning(
                f"No frames from {self.reader.name}, falling back to {self.fallback.name} (not a live image)"
            )
            self.reader.close()
            self.reader, self.fallback = self.fallback, None
            self.failures = 0
            return

        unavailable = PerceptionError(
            ErrorCodes.CAMERA_UNAVAILABLE, f"No frame from {self.reader.name} after {self.attempts} attempts"
        )
        if self.exit_on_failure:
            raise unavailable
        if self.failures == self.attempts:
            self.get_logger().error(f"{unavailable}, retrying every {self.reconnect_delay:.1f} s")
        self.next_attempt = time.monotonic() + self.reconnect_delay

    def destroy_node(self):
        self.reader.close()
        super().destroy_node()


def main():
    rclpy.init()
    camera_node = CameraNode()
    exit_code = 0
    try:
        rclpy.spin(camera_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except PerceptionError as error:  # exit_on_failure
        camera_node.get_logger().fatal(f"{error}, shutting down")
        exit_code = 1
    camera_node.destroy_node()
    rclpy.try_shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
