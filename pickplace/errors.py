"""Error codes and error types shared by all parts.

Every error prints as "[Code] : message", for example
"[WebcamMissing] : Webcam 0 not available (disconnected, in use or no permission)".
"""

from enum import Enum


class ErrorCode(str, Enum):
    # camera and local image
    WEBCAM_MISSING = "WebcamMissing"  # webcam does not open
    WEBCAM_READ_FAILED = "WebcamReadFailed"  # webcam is open but returns no frame
    CAMERA_UNAVAILABLE = "CameraUnavailable"  # still no frame after all retries
    IMAGE_MISSING = "ImageMissing"  # local image not found
    IMAGE_UNREADABLE = "ImageUnreadable"  # local image corrupt or in an unsupported format

    # calibration
    CALIBRATION_MISSING = "CalibrationMissing"  # calibration file not found
    CALIBRATION_INVALID = "CalibrationInvalid"  # calibration file broken, or its points disagree
    DETECTIONS_MISSING = "DetectionsMissing"  # detections file from Part 1 not found
    DETECTIONS_INVALID = "DetectionsInvalid"  # detections file is not readable as Part 1 output
    POSES_MISSING = "PosesMissing"  # poses file from Part 2 not found
    POSES_INVALID = "PosesInvalid"  # poses file is not readable as Part 2 output

    # robot and cycle
    EMERGENCY_STOP = "EmergencyStop"  # emergency stop active: motion refused or interrupted
    POSE_UNREACHABLE = "PoseUnreachable"  # pose outside the robot's workspace
    GRIP_FAILED = "GripFailed"  # no part in the gripper after all attempts
    PART_TIMEOUT = "PartTimeout"  # no part arrived within the timeout

    # input and output
    CONFIG_MISSING = "ConfigMissing"  # a configuration file was not found
    NO_SOURCE = "NoSource"  # neither a webcam nor a local image was given
    INVALID_CONFIG = "InvalidConfig"  # a setting is out of range or unknown
    INVALID_IMAGE = "InvalidImage"  # image is not an 8-bit colour image
    RESULT_NOT_SAVED = "ResultNotSaved"  # results folder or files cannot be written


class PickPlaceError(Exception):
    def __init__(self, code: ErrorCode, message: str):
        self.code = ErrorCode(code)
        # .value, because str() of an enum member differs between Python versions
        super().__init__(f"[{self.code.value}] : {message}")


class InputError(PickPlaceError, ValueError):
    """Bad settings or input data handed over by the caller."""


class OutputError(PickPlaceError, OSError):
    """Results could not be written."""
