#!/usr/bin/python3
# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Detect and annotate the parts in every frame on image_raw, and return the latest parts on detect_parts."""

from dataclasses import fields
from dataclasses import replace
import os
import signal
import sys

import cv2
from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
import rclpy
from rclpy.event_handler import PublisherEventCallbacks
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image

from pickplace_msgs.msg import DetectedPart
from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.srv import DetectParts
from pickplace_perception.annotation import annotate
from pickplace_perception.annotation import info_text
from pickplace_perception.detection import detect_parts
from pickplace_perception.detection import DetectorConfig
from pickplace_perception.errors import PerceptionError


class PerceptionNode(Node):

    def __init__(self, **kwargs):
        super().__init__("perception_node", **kwargs)

        method = self.declare_parameter("method", "threshold").value
        self.source = self.declare_parameter("source", "webcam").value
        self.source_name = self.declare_parameter("source_name", "").value
        self.max_image_age = self.declare_parameter("max_image_age", 2.0).value
        self.annotated_max_width = self.declare_parameter("annotated_max_width", 1024).value
        self.results_dir = self.declare_parameter("results_dir", "").value

        if self.source not in ("webcam", "image"):
            raise ValueError(f"Invalid source '{self.source}', use webcam or image")
        # every detector setting can be tuned as detection.<name>
        defaults = DetectorConfig()
        tuning = {
            field.name: self.declare_parameter(f"detection.{field.name}", getattr(defaults, field.name)).value
            for field in fields(DetectorConfig)
            if field.name != "method"
        }

        self.config = DetectorConfig(method=method, **tuning)
        self.bridge = CvBridge()
        self.header = None  # of the latest frame
        self.image = None
        self.detections = []
        self.error = None  # set when the latest frame could not be used

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, "image_raw", self.image_cb, latched)

        self.annotated_pub = self.create_publisher(
            Image, "annotated_image", latched, event_callbacks=PublisherEventCallbacks(matched=self.viewer_matched_cb)
        )
        self.create_service(DetectParts, "detect_parts", self.detect_parts_cb)
        self.get_logger().info(f"Detecting parts in frames from the {self.source}, method {method}")

    def image_cb(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.error = PerceptionError(
                ErrorCodes.INVALID_IMAGE, f"Cannot convert {msg.encoding} image to BGR: {error}"
            )
            self.get_logger().error(str(self.error), throttle_duration_sec=5.0)
            return

        detections = detect_parts(image, self.config)
        if self.image is None or len(detections) != len(self.detections):
            self.get_logger().info(f"{len(detections)} parts detected")  # on changes only, not for every frame
        self.error = None
        self.header = msg.header
        self.image = image
        self.detections = detections
        self.publish_annotated(save=True)

    def viewer_matched_cb(self, info):
        if info.current_count_change > 0 and self.image is not None:
            self.publish_annotated()

    def detect_parts_cb(self, request, response):
        try:
            if request.method != self.config.method:
                self.switch_method(request.method)
            if self.error is not None:
                raise self.error
            if self.image is None:
                raise PerceptionError(ErrorCodes.NO_IMAGE, "No image received on image_raw yet")
            # a webcam sends new frames all the time, an old one means the camera has stopped;
            # a saved image is a single frame and never gets newer
            age = (self.get_clock().now() - Time.from_msg(self.header.stamp)).nanoseconds / 1e9
            if self.source == "webcam" and age > self.max_image_age:
                raise PerceptionError(ErrorCodes.NO_IMAGE, f"Latest frame is {age:.1f} s old (camera stopped?)")
        except PerceptionError as error:
            self.get_logger().error(f"detect_parts: {error}")
            response.error_code = error.code
            response.message = error.message
            return response

        response.header = self.header
        response.image_height, response.image_width = self.image.shape[:2]
        response.parts = [part_msg(d) for d in self.detections]
        count = len(self.detections)
        if count:
            response.error_code = ErrorCodes.NONE
            response.message = f"{count} part{'s' if count != 1 else ''} detected"
            self.get_logger().info(f"detect_parts ({self.config.method}): {response.message}")
        else:
            response.error_code = ErrorCodes.NO_PARTS_FOUND
            response.message = f"No parts detected (method {self.config.method})"
            self.get_logger().warning(f"detect_parts: {PerceptionError(response.error_code, response.message)}")
        return response

    def switch_method(self, method):
        self.config = replace(self.config, method=method)  # INVALID_METHOD for anything but threshold or edges
        self.set_parameters([Parameter("method", value=method)])
        self.get_logger().info(f"Method switched to {method}")
        if self.image is not None:
            self.detections = detect_parts(self.image, self.config)  # the latest frame again, with the new method
            self.publish_annotated(save=True)

    def publish_annotated(self, save=False):
        """Publish the annotated latest frame; save=True also keeps it on disk (not when only resending it)."""
        info = info_text(self.source, self.source_name, self.config.method)
        annotated = annotate(self.image, self.detections, info)
        if save:
            self.save_annotated(annotated)
        width = annotated.shape[1]
        if width > self.annotated_max_width:  # large images get lost on the way to best-effort viewers
            scale = self.annotated_max_width / width
            annotated = cv2.resize(annotated, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        msg.header = self.header
        self.annotated_pub.publish(msg)

    def save_annotated(self, annotated):
        """Save the full-size annotation of a saved image, one file per image and method."""
        if self.source != "image" or not self.results_dir:
            return
        folder = os.path.join(self.results_dir, self.config.method)
        path = os.path.join(folder, os.path.splitext(self.source_name)[0] + "_annotated.jpg")
        try:
            os.makedirs(folder, exist_ok=True)
            if not cv2.imwrite(path, annotated, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                raise OSError("the image could not be written")
        except OSError as error:
            self.get_logger().warning(f"Annotated image not saved to {path}: {error}")
            return
        self.get_logger().info(f"Annotated image saved to {path}")


def part_msg(detection):
    part = DetectedPart()
    part.part_id = detection.part_id
    part.u = detection.u
    part.v = detection.v
    part.angle_deg = detection.angle_deg
    return part


def main():
    rclpy.init()
    try:
        perception_node = PerceptionNode()
    except PerceptionError as error:  # wrong method in the parameters
        rclpy.logging.get_logger("perception_node").fatal(f"{error}, shutting down")
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(perception_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch forwards Ctrl+C a second time
    perception_node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
