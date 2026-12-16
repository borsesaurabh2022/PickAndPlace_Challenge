# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Find rectangular and round parts lying on white paper: centre in pixels and angle of the long side.

Angles are in degrees within (-90, 90], measured from the image u-axis. The v-axis points down,
so a positive angle means clockwise on screen. A round part has no long side and gets angle 0.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np

from pickplace_msgs.msg import ErrorCodes
from pickplace_perception.errors import PerceptionError

METHODS = ("threshold", "edges")


@dataclass(frozen=True)
class DetectorConfig:
    method: str = "threshold"

    # threshold method: how far a pixel must stand out from the paper. Colour (Lab chroma) and darkness have
    # separate limits, so a soft or slightly tinted shadow is ignored while a pastel part is still found.
    chroma_margin: int = 25
    darkness_margin: int = 80

    # edges method: Canny hysteresis limits, high enough to ignore the soft outline of a shadow
    canny_low: int = 35
    canny_high: int = 125

    # sizes are fractions of the image, so the same values work at any resolution
    blur_fraction: float = 0.01
    min_area_fraction: float = 0.005
    max_area_fraction: float = 0.25
    border_margin_fraction: float = 0.005

    # blob area / convex hull area; two touching parts leave a notch and score lower (an L-shape 0.73)
    min_solidity: float = 0.8

    # round: the part fills most of its smallest enclosing circle (a disc 1.0, a square 0.64)
    round_min_fill: float = 0.85

    def __post_init__(self):
        if self.method not in METHODS:
            raise PerceptionError(
                ErrorCodes.INVALID_METHOD, f"Unknown detection method {self.method!r} (use: {', '.join(METHODS)})"
            )


@dataclass(frozen=True)
class Detection:
    part_id: int
    u: float  # centre, px
    v: float  # centre, px
    angle_deg: float  # long side vs. u-axis, (-90, 90]
    length: float  # long side, px
    width: float  # short side, px
    corners: tuple  # the 4 box corners (u, v), for drawing


def detect_parts(image, config=DetectorConfig()):
    """Detect the parts in a BGR image, numbered from top to bottom, then left to right."""
    if image is None or image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise PerceptionError(ErrorCodes.INVALID_IMAGE, "Image must be 8-bit BGR")

    height, width = image.shape[:2]
    mask = foreground_mask(image, config)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    boxes = []
    for contour in contours:
        box = _part_box(contour, width, height, config)
        if box is not None:
            boxes.append(box)
    boxes.sort(key=lambda box: (box[0][0][1], box[0][0][0]))
    return [_to_detection(i + 1, box, is_round) for i, (box, is_round) in enumerate(boxes)]


def foreground_mask(image, config=DetectorConfig()):
    """255 where a pixel belongs to a part, 0 where it is paper."""
    k = _odd_kernel(config.blur_fraction * min(image.shape[:2]))
    if config.method == "edges":
        return _edge_mask(image, config, k)
    return _threshold_mask(image, config, k)


def normalize_angle(angle_deg):
    """Bring an angle into (-90, 90]. A rectangle looks the same after a half turn."""
    angle_deg %= 180.0
    if angle_deg > 90.0:
        angle_deg -= 180.0
    return angle_deg


def _threshold_mask(image, config, k):
    blurred = cv2.GaussianBlur(image, (k, k), 0)
    lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB).astype(np.float32)
    darkness = 255 - cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)[:, :, 2]

    # The paper covers most of the image, so the median pixel tells what paper looks like.
    # Chroma, unlike HSV saturation, does not grow in dark areas such as shadows.
    paper_a, paper_b = np.median(lab[:, :, 1]), np.median(lab[:, :, 2])
    coloured = np.hypot(lab[:, :, 1] - paper_a, lab[:, :, 2] - paper_b) > config.chroma_margin
    dark = darkness > np.median(darkness) + config.darkness_margin
    mask = (coloured | dark).astype(np.uint8) * 255

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)  # remove specks
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # close small gaps


def _edge_mask(image, config, k):
    blurred = cv2.GaussianBlur(image, (5, 5), 0)

    # Canny on each colour channel: an edge between two colours of similar brightness
    # would disappear in a grey image.
    edges = np.zeros(image.shape[:2], np.uint8)
    for channel in cv2.split(blurred):
        edges |= cv2.Canny(channel, config.canny_low, config.canny_high)

    # Thicken the edges to close small gaps, fill every closed outline, then shrink back.
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    outlines = cv2.dilate(edges, kernel)
    contours, _ = cv2.findContours(outlines, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    filled = np.zeros_like(outlines)
    cv2.drawContours(filled, contours, -1, 255, cv2.FILLED)
    return cv2.erode(filled, kernel)


def _part_box(contour, width, height, config):
    """Rotated box of the contour and whether the part is round, if it looks like a single whole part, else None."""
    image_area = width * height
    area = cv2.contourArea(contour)
    if not config.min_area_fraction * image_area <= area <= config.max_area_fraction * image_area:
        return None  # noise, a printed detail, or the background

    margin = config.border_margin_fraction * min(width, height)
    x, y, w, h = cv2.boundingRect(contour)
    if x <= margin or y <= margin or x + w >= width - margin or y + h >= height - margin:
        return None  # cut off by the image border

    if area < config.min_solidity * cv2.contourArea(cv2.convexHull(contour)):
        return None  # not one convex part, e.g. two touching parts

    box = cv2.minAreaRect(contour)
    centre, (w, h), _ = box
    _, radius = cv2.minEnclosingCircle(contour)
    is_round = area >= config.round_min_fill * math.pi * radius**2
    if is_round:
        size = (w + h) / 2.0
        box = (centre, (size, size), 0.0)  # upright: the angle of a round part is arbitrary
    return box, is_round


def _to_detection(part_id, box, is_round=False):
    corners = cv2.boxPoints(box)
    long_side = corners[1] - corners[0]
    short_side = corners[2] - corners[1]
    if np.hypot(*long_side) < np.hypot(*short_side):
        long_side, short_side = short_side, long_side

    # OpenCV changed the angle convention of minAreaRect between versions,
    # so the angle is taken from the long side instead.
    angle = 0.0 if is_round else normalize_angle(math.degrees(math.atan2(long_side[1], long_side[0])))
    return Detection(
        part_id=part_id,
        u=float(box[0][0]),
        v=float(box[0][1]),
        angle_deg=angle,
        length=float(np.hypot(*long_side)),
        width=float(np.hypot(*short_side)),
        corners=tuple((float(u), float(v)) for u, v in corners),
    )


def _odd_kernel(size):
    """Round to an odd kernel size of at least 3, as OpenCV needs."""
    n = max(3, int(round(size)))
    return n if n % 2 == 1 else n + 1
