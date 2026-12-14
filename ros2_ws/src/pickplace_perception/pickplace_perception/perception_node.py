#!/usr/bin/env python3
# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Detect the parts in the latest camera frame on request and return their 6D pick poses in the robot base frame.

Each request also publishes the annotated image, latched, on annotated_image.
"""

from dataclasses import fields
from dataclasses import replace
import sys

from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
from geometry_msgs.msg import Pose
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String

from pickplace_msgs.msg import DetectedPart
from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.srv import DetectParts
from pickplace_perception.annotation import annotate
from pickplace_perception.annotation import info_text
from pickplace_perception.calibration import Calibration
from pickplace_perception.calibration import pick_target
from pickplace_perception.detection import detect_parts
from pickplace_perception.detection import DetectorConfig
from pickplace_perception.errors import PerceptionError


class PerceptionNode(Node):

    def __init__(self, **kwargs):
        super().__init__("perception_node", **kwargs)

        method = self.declare_parameter("method", "threshold").value
        self.max_image_age = self.declare_parameter("max_image_age", 2.0).value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.pick_height_mm = self.declare_parameter("pick_height_mm", 20.0).value
        self.approach_offset_mm = self.declare_parameter("approach_offset_mm", 50.0).value
        resolution = self.declare_parameter("calibration.resolution", [640, 480]).value
        # no defaults: the calibration belongs to the cell and comes from its config
        pixel_points = self.declare_parameter("calibration.pixel_points", Parameter.Type.DOUBLE_ARRAY).value
        robot_points = self.declare_parameter("calibration.robot_points_mm", Parameter.Type.DOUBLE_ARRAY).value
        # every detector setting can be tuned as detection.<name>
        defaults = DetectorConfig()
        tuning = {
            field.name: self.declare_parameter(f"detection.{field.name}", getattr(defaults, field.name)).value
            for field in fields(DetectorConfig)
            if field.name != "method"
        }

        # checked once at start-up, a wrong method or calibration stops the node here
        self.detector_config = DetectorConfig(method=method, **tuning)
        self.calibration = Calibration(pixel_points or [], robot_points or [], resolution)
        self.get_logger().info(f"Calibration fitted, largest residual {self.calibration.residual_mm:.2f} mm")

        self.bridge = CvBridge()
        self.latest_image = None
        self.image_source = ""
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, "image_raw", self.image_cb, qos_profile_sensor_data)
        self.create_subscription(String, "image_source", self.image_source_cb, latched)
        self.annotated_pub = self.create_publisher(Image, "annotated_image", latched)
        self.create_service(DetectParts, "detect_parts", self.detect_parts_cb)

    def image_cb(self, msg):
        self.latest_image = msg  # converted only when a request needs it

    def image_source_cb(self, msg):
        self.image_source = msg.data

    def detect_parts_cb(self, request, response):
        method = request.method or self.detector_config.method
        response.header.frame_id = self.base_frame
        try:
            config = replace(self.detector_config, method=method)
            image_msg, image = self.latest_frame()
            response.header.stamp = image_msg.header.stamp
            detections = detect_parts(image, config)
            self.publish_annotated(image_msg, image, detections, method)
            if not detections:
                raise PerceptionError(ErrorCodes.NO_PARTS_FOUND, f"No parts detected (method {method})")
            height, width = image.shape[:2]
            targets = [
                pick_target(self.calibration, d, (width, height), self.pick_height_mm, self.approach_offset_mm)
                for d in detections
            ]
        except PerceptionError as error:
            self.get_logger().error(str(error))
            response.error_code = error.code
            response.message = error.message
            return response

        response.parts = [part_msg(d, t) for d, t in zip(detections, targets)]
        response.error_code = ErrorCodes.NONE
        response.message = f"{len(detections)} part{'s' if len(detections) != 1 else ''} detected"
        outside = [str(d.part_id) for d, t in zip(detections, targets) if not t.in_calibrated_area]
        if outside:
            # still a valid result: the robot can reach it, only the pose is extrapolated
            warning = PerceptionError(
                ErrorCodes.OUTSIDE_CALIBRATED_AREA, f"Part {', '.join(outside)} outside the calibrated area"
            )
            self.get_logger().warning(str(warning))
            response.message += f", {warning.message.lower()}"
        self.get_logger().info(f"detect_parts ({method}): {response.message}")
        return response

    def latest_frame(self):
        msg = self.latest_image
        if msg is None:
            raise PerceptionError(ErrorCodes.NO_IMAGE, "No image received on image_raw yet")
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if age > self.max_image_age:
            raise PerceptionError(ErrorCodes.NO_IMAGE, f"Latest image is {age:.1f} s old (camera stopped?)")
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as error:
            raise PerceptionError(ErrorCodes.INVALID_IMAGE, f"Cannot convert {msg.encoding} image to BGR: {error}")
        return msg, image

    def publish_annotated(self, image_msg, image, detections, method):
        annotated = annotate(image, detections, info_text(self.image_source, method))
        msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        msg.header = image_msg.header
        self.annotated_pub.publish(msg)


def part_msg(detection, target):
    part = DetectedPart()
    part.part_id = detection.part_id
    part.u = detection.u
    part.v = detection.v
    part.angle_deg = detection.angle_deg
    part.pick = make_pose(target.x, target.y, target.pick_z, target.orientation)
    part.approach = make_pose(target.x, target.y, target.approach_z, target.orientation)
    part.in_calibrated_area = target.in_calibrated_area
    return part


def make_pose(x, y, z, orientation):
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = orientation
    return pose


def main():
    rclpy.init()
    try:
        perception_node = PerceptionNode()
    except PerceptionError as error:  # wrong method or calibration in the parameters
        rclpy.logging.get_logger("perception_node").fatal(f"{error}, shutting down")
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(perception_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    perception_node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
