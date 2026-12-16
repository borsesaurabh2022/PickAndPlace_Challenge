#!/usr/bin/python3
# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Turn pixels into 6D pick poses in the robot base frame, using the calibration points of the cell.

pixel_to_robot converts one pixel of the calibrated camera, get_pick_targets every part perception detects.
"""

import signal
import sys
import threading

from geometry_msgs.msg import Pose
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile

from pickplace_calibration.calibration import Calibration
from pickplace_calibration.calibration import pick_target
from pickplace_calibration.errors import CalibrationError
from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.msg import PickTarget
from pickplace_msgs.msg import PickTargets
from pickplace_msgs.srv import DetectParts
from pickplace_msgs.srv import GetPickTargets
from pickplace_msgs.srv import PixelToRobot


class CalibrationNode(Node):

    def __init__(self, **kwargs):
        super().__init__("calibration_node", **kwargs)

        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.pick_height_mm = self.declare_parameter("pick_height_mm", 20.0).value
        self.approach_offset_mm = self.declare_parameter("approach_offset_mm", 50.0).value
        self.perception_timeout = self.declare_parameter("perception_timeout", 5.0).value
        resolution = self.declare_parameter("resolution", [640, 480]).value
        # no defaults: the calibration belongs to the cell and comes from its config
        pixel_points = self.declare_parameter("pixel_points", Parameter.Type.DOUBLE_ARRAY).value
        robot_points = self.declare_parameter("robot_points_mm", Parameter.Type.DOUBLE_ARRAY).value

        # fitted once here, a wrong calibration stops the node instead of giving wrong poses later
        self.calibration = Calibration(pixel_points or [], robot_points or [], resolution)
        self.get_logger().info(
            f"Calibration fitted from {len(pixel_points) // 2} points, largest residual "
            f"{self.calibration.residual_mm:.2f} mm"
        )

        # get_pick_targets waits for perception inside its callback, so perception's answer needs its own
        # callback group to be handled meanwhile (with the multi-threaded executor in main)
        self.perception = self.create_client(
            DetectParts, "detect_parts", callback_group=MutuallyExclusiveCallbackGroup()
        )
        self.create_service(PixelToRobot, "pixel_to_robot", self.pixel_to_robot_cb)
        self.create_service(GetPickTargets, "get_pick_targets", self.get_pick_targets_cb)
        # the last result for the views, whoever asked: the cycle or the panel
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.targets_pub = self.create_publisher(PickTargets, "pick_targets", latched)

    def pixel_to_robot_cb(self, request, response):
        # the request has u, v and angle_deg already in pixels of the calibrated camera
        target = pick_target(
            self.calibration, request, self.calibration.resolution, self.pick_height_mm, self.approach_offset_mm
        )
        response.pick = make_pose(target.x, target.y, target.pick_z, target.orientation)
        response.approach = make_pose(target.x, target.y, target.approach_z, target.orientation)
        response.in_calibrated_area = target.in_calibrated_area
        response.error_code = ErrorCodes.NONE
        response.message = (
            f"({request.u:.1f}, {request.v:.1f}) px -> ({target.x * 1000:.1f}, {target.y * 1000:.1f}) mm, "
            f"yaw {target.yaw_deg:.1f} deg"
        )
        if not target.in_calibrated_area:
            response.message += ", outside the calibrated area"
        self.get_logger().info(f"pixel_to_robot: {response.message}")
        return response

    def get_pick_targets_cb(self, request, response):
        response.header.frame_id = self.base_frame
        try:
            detected = self.detect_parts(request.method)
            image_size = (detected.image_width, detected.image_height)
            targets = [
                pick_target(self.calibration, part, image_size, self.pick_height_mm, self.approach_offset_mm)
                for part in detected.parts
            ]
        except CalibrationError as error:
            self.get_logger().error(f"get_pick_targets: {error}")
            response.error_code = error.code
            response.message = error.message
            self.targets_pub.publish(PickTargets(header=response.header))  # no targets now
            return response

        response.header.stamp = detected.header.stamp
        for part, target in zip(detected.parts, targets):
            response.targets.append(
                PickTarget(
                    detection=part,
                    pick=make_pose(target.x, target.y, target.pick_z, target.orientation),
                    approach=make_pose(target.x, target.y, target.approach_z, target.orientation),
                    in_calibrated_area=target.in_calibrated_area,
                )
            )
        response.error_code = ErrorCodes.NONE
        response.message = f"{len(targets)} pick target{'s' if len(targets) != 1 else ''}"
        outside = [str(part.part_id) for part, target in zip(detected.parts, targets) if not target.in_calibrated_area]
        if outside:
            # still a valid result: the pose is extrapolated beyond the calibration points
            warning = CalibrationError(
                ErrorCodes.OUTSIDE_CALIBRATED_AREA, f"Part {', '.join(outside)} outside the calibrated area"
            )
            self.get_logger().warning(str(warning))
            response.message += f", {warning.message.lower()}"
        self.get_logger().info(f"get_pick_targets ({request.method}): {response.message}")
        self.targets_pub.publish(PickTargets(header=response.header, targets=response.targets))
        return response

    def detect_parts(self, method):
        """Ask perception for the parts in its latest frame, raise CalibrationError if there are none."""
        if not self.perception.wait_for_service(timeout_sec=1.0):
            raise CalibrationError(
                ErrorCodes.PERCEPTION_UNAVAILABLE, f"Perception not running (no {self.perception.service_name} service)"
            )
        answered = threading.Event()
        future = self.perception.call_async(DetectParts.Request(method=method))
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(self.perception_timeout):
            self.perception.remove_pending_request(future)
            raise CalibrationError(
                ErrorCodes.PERCEPTION_UNAVAILABLE, f"No answer from perception within {self.perception_timeout:.1f} s"
            )

        detected = future.result()
        if detected.error_code != ErrorCodes.NONE:
            raise CalibrationError(detected.error_code, detected.message)  # e.g. NO_IMAGE, NO_PARTS_FOUND
        return detected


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
        calibration_node = CalibrationNode()
    except CalibrationError as error:  # wrong calibration points in the parameters
        rclpy.logging.get_logger("calibration_node").fatal(f"{error}, shutting down")
        rclpy.try_shutdown()
        return 1
    executor = MultiThreadedExecutor()
    executor.add_node(calibration_node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch forwards Ctrl+C a second time
    calibration_node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
