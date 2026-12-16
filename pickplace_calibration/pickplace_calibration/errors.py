# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Calibration errors, carrying a code from pickplace_msgs/ErrorCodes."""

from pickplace_msgs.msg import ErrorCodes

# code -> name, e.g. 301 -> "CALIBRATION_INVALID"
CODE_NAMES = {
    value: name for name, value in vars(ErrorCodes).items() if name.isupper() and isinstance(value, int)
}


class CalibrationError(Exception):
    """Printed as "[NAME] : message", e.g. "[CALIBRATION_INVALID] : Calibration points lie on one line"."""

    def __init__(self, code, message):
        super().__init__(f"[{CODE_NAMES.get(code, code)}] : {message}")
        self.code = code
        self.message = message
