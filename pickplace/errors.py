"""Error codes and error types shared by all parts.

Every error prints as "[Code] : message", for example
"[WebcamMissing] : Webcam 0 not available, unable to open it (...)".
"""

from enum import Enum


class ErrorCode(str, Enum):
    # camera and local image
    WEBCAM_MISSING = "WebcamMissing"  # webcam does not open
    WEBCAM_READ_FAILED = "WebcamReadFailed"  # webcam is open but returns no frame
    CAMERA_UNAVAILABLE = "CameraUnavailable"  # still no frame after all retries
    IMAGE_MISSING = "ImageMissing"  # local image not found
    IMAGE_UNREADABLE = "ImageUnreadable"  # local image corrupt or in an unsupported format

    # input and output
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
