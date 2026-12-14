# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Perception errors, carrying a code from pickplace_msgs/ErrorCodes."""

from pickplace_msgs.msg import ErrorCodes

# code -> name, e.g. 204 -> "NO_PARTS_FOUND"
CODE_NAMES = {
    value: name for name, value in vars(ErrorCodes).items() if name.isupper() and isinstance(value, int)
}


class PerceptionError(Exception):
    """Printed as "[NAME] : message", e.g. "[NO_IMAGE] : No image received yet"."""

    def __init__(self, code, message):
        super().__init__(f"[{CODE_NAMES.get(code, code)}] : {message}")
        self.code = code
        self.message = message
