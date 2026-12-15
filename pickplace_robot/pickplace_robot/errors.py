# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Robot errors, carrying a code from pickplace_msgs/ErrorCodes."""

from pickplace_msgs.msg import ErrorCodes

# code -> name, e.g. 401 -> "EMERGENCY_STOP"
CODE_NAMES = {
    value: name for name, value in vars(ErrorCodes).items() if name.isupper() and isinstance(value, int)
}


class RobotError(Exception):
    """Printed as "[NAME] : message", e.g. "[POSE_UNREACHABLE] : Pose (500, 0) mm out of reach"."""

    def __init__(self, code, message):
        super().__init__(f"[{CODE_NAMES.get(code, code)}] : {message}")
        self.code = code
        self.message = message
