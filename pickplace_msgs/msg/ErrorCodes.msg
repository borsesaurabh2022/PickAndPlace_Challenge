# Error codes shared by all pick-and-place interfaces.
# Ranges: camera 1xx, perception 2xx, calibration 3xx, robot 4xx, cycle 5xx.

uint16 NONE=0

# camera 1xx
uint16 WEBCAM_MISSING=101
uint16 WEBCAM_READ_FAILED=102
uint16 CAMERA_UNAVAILABLE=103
uint16 IMAGE_MISSING=104
uint16 IMAGE_UNREADABLE=105

# perception 2xx
uint16 NO_IMAGE=201
uint16 INVALID_IMAGE=202
uint16 INVALID_METHOD=203
uint16 NO_PARTS_FOUND=204

# calibration 3xx
uint16 CALIBRATION_INVALID=301
uint16 OUTSIDE_CALIBRATED_AREA=302
uint16 PERCEPTION_UNAVAILABLE=303

# robot 4xx
uint16 EMERGENCY_STOP=401
uint16 POSE_UNREACHABLE=402
uint16 RESET_REQUIRED=403

# cycle 5xx
uint16 PART_TIMEOUT=501
uint16 GRIP_FAILED=502
uint16 SERVER_UNAVAILABLE=503   # an action or service the cycle needs is not running
uint16 GOAL_REJECTED=504
