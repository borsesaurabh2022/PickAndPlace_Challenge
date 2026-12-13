"""Find rectangular parts lying on white paper.

For every part we report its centre (u, v) in pixels and the angle of its long side,
measured from the image u-axis, in degrees within (-90, 90]. The v-axis points down
in an image, so a positive angle means clockwise on screen.
"""

import logging
import math
from dataclasses import dataclass

import cv2
import numpy as np

from pickplace.errors import ErrorCode, InputError

log = logging.getLogger(__name__)


MASK_METHODS = ("threshold", "edges")


@dataclass(frozen=True)
class DetectorConfig:
    # "threshold": a pixel belongs to a part if it is clearly more coloured or darker
    #              than the paper. Reliable for dark and coloured parts.
    # "edges":     outlines from Canny are filled in. Can also find white parts,
    #              but only if their outline is visible all the way round.
    method: str = "threshold"

    # threshold method: how much a pixel must stand out from the paper.
    # Colour and darkness have separate limits: a soft shadow is darker than the paper
    # but still grey, while a pastel part is light but clearly coloured.
    saturation_margin: int = 30
    darkness_margin: int = 80

    # edges method: Canny hysteresis limits (weak edges are kept only next to strong ones)
    canny_low: int = 20
    canny_high: int = 60

    # Sizes are fractions of the image, so the same values work at any resolution.
    blur_fraction: float = 0.01
    min_area_fraction: float = 0.005
    max_area_fraction: float = 0.25
    border_margin_fraction: float = 0.005

    # Blob area divided by the area of its rotated box. Two touching parts score lower.
    min_rectangularity: float = 0.8

    def __post_init__(self):
        if self.method not in MASK_METHODS:
            raise InputError(
                ErrorCode.INVALID_CONFIG,
                f"Unknown detection method {self.method!r}, choose one of {MASK_METHODS}",
            )


@dataclass(frozen=True)
class Detection:
    id: int
    center: tuple[float, float]  # (u, v) in px
    angle_deg: float  # long side vs. u-axis, (-90, 90]
    length: float  # long side in px
    width: float  # short side in px
    corners: tuple[tuple[float, float], ...]
    image_size: tuple[int, int]  # (width, height), Part 2 needs it to scale to 640 x 480


def detect_parts(image: np.ndarray, config: DetectorConfig = DetectorConfig()) -> list[Detection]:
    if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise InputError(ErrorCode.INVALID_IMAGE, "Expected an 8-bit BGR image, unable to detect parts")

    height, width = image.shape[:2]
    mask = foreground_mask(image, config)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    boxes = []
    for contour in contours:
        box = _check_contour(contour, (width, height), config)
        if box is not None:
            boxes.append(box)

    # number the parts from top to bottom, then left to right
    boxes.sort(key=lambda box: (box[0][1], box[0][0]))
    parts = [_make_detection(i + 1, box, (width, height)) for i, box in enumerate(boxes)]
    log.info("Detected %d part(s)", len(parts))
    return parts


def foreground_mask(image: np.ndarray, config: DetectorConfig = DetectorConfig()) -> np.ndarray:
    """255 where a pixel belongs to an object, 0 where it is paper."""
    k = _odd_kernel(config.blur_fraction * min(image.shape[:2]))
    if config.method == "edges":
        return _edge_mask(image, config, k)
    return _threshold_mask(image, config, k)


def _threshold_mask(image, config, k):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    saturation = hsv[:, :, 1]
    darkness = 255 - hsv[:, :, 2]

    saturation = cv2.GaussianBlur(saturation, (k, k), 0)
    darkness = cv2.GaussianBlur(darkness, (k, k), 0)

    # The paper covers most of the image, so the median pixel tells us what paper looks like.
    # Comparing against it keeps the limits valid under warm light or a darker exposure.
    coloured = saturation > np.median(saturation) + config.saturation_margin
    dark = darkness > np.median(darkness) + config.darkness_margin
    mask = (coloured | dark).astype(np.uint8) * 255

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)  # remove specks
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # close small gaps
    return mask


def _edge_mask(image, config, k):
    blurred = cv2.GaussianBlur(image, (5, 5), 0)

    # Canny on each colour channel: an edge between two colours of similar
    # brightness would disappear in a grey image.
    edges = np.zeros(image.shape[:2], np.uint8)
    for channel in cv2.split(blurred):
        edges |= cv2.Canny(channel, config.canny_low, config.canny_high)

    # Thicken the edges to close small gaps, fill every closed outline,
    # then shrink by the same amount to get back to the real size.
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    outlines = cv2.dilate(edges, kernel)
    contours, _ = cv2.findContours(outlines, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    filled = np.zeros_like(outlines)
    cv2.drawContours(filled, contours, -1, 255, cv2.FILLED)
    return cv2.erode(filled, kernel)


def normalize_angle(angle_deg: float) -> float:
    """Bring an angle into (-90, 90]. A rectangle looks the same after a half turn."""
    angle_deg %= 180.0
    if angle_deg > 90.0:
        angle_deg -= 180.0
    return angle_deg


def _check_contour(contour, image_size, config):
    """Return the rotated box of the contour if it looks like a single whole part, else None."""
    width, height = image_size
    image_area = width * height
    area = cv2.contourArea(contour)

    if area < config.min_area_fraction * image_area:
        return None  # noise or a small printed detail
    if area > config.max_area_fraction * image_area:
        log.info("Skipped a blob covering %.0f%% of the image (background?)", 100 * area / image_area)
        return None

    margin = config.border_margin_fraction * min(width, height)
    x, y, w, h = cv2.boundingRect(contour)
    if x <= margin or y <= margin or x + w >= width - margin or y + h >= height - margin:
        log.info("Skipped a blob near (%d, %d): it touches the image border", x + w // 2, y + h // 2)
        return None

    box = cv2.minAreaRect(contour)
    (cx, cy), (box_w, box_h), _ = box
    rectangularity = area / (box_w * box_h)
    if rectangularity < config.min_rectangularity:
        log.info("Skipped a blob near (%.0f, %.0f): not rectangular (%.2f), parts touching?",
                 cx, cy, rectangularity)
        return None
    return box


def _make_detection(part_id, box, image_size):
    corners = cv2.boxPoints(box)
    long_side = corners[1] - corners[0]
    short_side = corners[2] - corners[1]
    if np.hypot(*long_side) < np.hypot(*short_side):
        long_side, short_side = short_side, long_side

    length = float(np.hypot(*long_side))
    width = float(np.hypot(*short_side))
    if length < 1.1 * width:
        log.warning("Part %d is almost square, so its angle is only known modulo 90 deg", part_id)

    # OpenCV changed the angle convention of minAreaRect between versions,
    # so we take the angle from the long side ourselves.
    angle = normalize_angle(math.degrees(math.atan2(long_side[1], long_side[0])))

    return Detection(
        id=part_id,
        center=(float(box[0][0]), float(box[0][1])),
        angle_deg=angle,
        length=length,
        width=width,
        corners=tuple((float(u), float(v)) for u, v in corners),
        image_size=image_size,
    )


def _odd_kernel(size):
    """OpenCV kernels need an odd size of at least 3."""
    n = max(3, int(round(size)))
    return n if n % 2 == 1 else n + 1
