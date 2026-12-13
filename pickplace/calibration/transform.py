"""Pixel to robot coordinates, fitted from the calibration points.

The camera looks straight down at the table, so every pixel maps to the table plane with
an affine transform:  robot (x, y) = A @ pixel (u, v) + t.  It has six unknowns; four point
pairs give eight equations, so the fit also tells us whether the points agree with each other.
"""

import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from pickplace.errors import ErrorCode, InputError
from pickplace.perception.detection import normalize_angle

DEFAULT_CALIBRATION_FILE = Path(__file__).resolve().parents[2] / "config" / "calibration.yaml"

# Points that disagree by more than this point to a typo or a swapped pair.
MAX_RESIDUAL_MM = 1.0


class Calibration:
    """Converts pixels of the calibrated camera image into robot base coordinates (mm)."""

    def __init__(self, pixels, robot_points, camera_resolution=(640, 480),
                 max_residual_mm: float = MAX_RESIDUAL_MM):
        pixels = np.asarray(pixels, dtype=float)
        robot_points = np.asarray(robot_points, dtype=float)
        if pixels.ndim != 2 or pixels.shape[1] != 2 or pixels.shape != robot_points.shape:
            raise InputError(ErrorCode.CALIBRATION_INVALID,
                             "Calibration needs matching lists of (u, v) and (x, y) points")
        if len(pixels) < 3:
            raise InputError(ErrorCode.CALIBRATION_INVALID,
                             f"Calibration needs at least 3 points, got {len(pixels)}")

        # Solve [u v 1] @ M = [x y] for the 3 x 2 matrix M in the least-squares sense.
        design = np.column_stack([pixels, np.ones(len(pixels))])
        m, _, rank, _ = np.linalg.lstsq(design, robot_points, rcond=None)
        if rank < 3:
            raise InputError(ErrorCode.CALIBRATION_INVALID,
                             "Calibration points lie on one line, unable to fit the mapping")

        # With only one spare point the error spreads over all points, so we report how far
        # they disagree rather than guessing which one is wrong.
        residuals = np.linalg.norm(design @ m - robot_points, axis=1)
        if residuals.max() > max_residual_mm:
            raise InputError(
                ErrorCode.CALIBRATION_INVALID,
                f"Calibration points disagree by up to {residuals.max():.1f} mm, "
                "unable to trust the calibration (typo or swapped point?)",
            )

        self.matrix = m[:2].T  # 2 x 2, robot = matrix @ (u, v) + offset
        self.offset = m[2]
        self.camera_resolution = tuple(camera_resolution)
        self.residual_mm = float(residuals.max())
        self._area = cv2.convexHull(pixels.astype(np.float32))

    @classmethod
    def from_file(cls, path=DEFAULT_CALIBRATION_FILE) -> "Calibration":
        path = Path(path)
        if not path.is_file():
            raise InputError(ErrorCode.CALIBRATION_MISSING,
                             f"Calibration file {path} not found, unable to convert pixels")
        try:
            data = yaml.safe_load(path.read_text())
        except yaml.YAMLError as error:
            raise InputError(ErrorCode.CALIBRATION_INVALID,
                             f"Calibration file {path} is not valid YAML, unable to read it") from error
        try:
            pixels = [p["pixel"] for p in data["points"]]
            robot_points = [p["robot"] for p in data["points"]]
            resolution = data.get("camera_resolution", (640, 480))
        except (KeyError, TypeError, AttributeError) as error:
            raise InputError(ErrorCode.CALIBRATION_INVALID,
                             f"Calibration file {path} needs 'points' with 'pixel' and 'robot' "
                             "entries, unable to read it") from error
        return cls(pixels, robot_points, resolution)

    def scale_to_camera(self, u: float, v: float, image_size) -> tuple[float, float]:
        """Pixel of a photo of any size -> pixel of the calibrated camera image.

        The photo must have the camera's aspect ratio (4:3): then u and v are scaled by the
        same factor, and angles measured in the photo stay valid.
        """
        width, height = image_size
        cam_width, cam_height = self.camera_resolution
        if abs(width / height - cam_width / cam_height) > 0.01:
            raise InputError(
                ErrorCode.INVALID_IMAGE,
                f"Image is {width}x{height} but the calibration is for a {cam_width}x{cam_height} "
                "camera, unable to convert its pixels (aspect ratio differs)",
            )
        return u * cam_width / width, v * cam_height / height

    def to_robot(self, u: float, v: float) -> tuple[float, float]:
        """Robot (x, y) in mm for a pixel (u, v) of the calibrated camera image."""
        x, y = self.matrix @ (u, v) + self.offset
        return float(x), float(y)

    def to_robot_yaw(self, angle_deg: float) -> float:
        """Robot yaw for an image angle, both in degrees within (-90, 90].

        A direction in the image is mapped through the same transform as the points,
        so axis swaps or a mirrored camera are taken care of by the calibration itself.
        """
        a = math.radians(angle_deg)
        dx, dy = self.matrix @ (math.cos(a), math.sin(a))
        # round off floating-point dust, so 90.0000000001 does not wrap around to -90
        return normalize_angle(round(math.degrees(math.atan2(dy, dx)), 6))

    def is_inside(self, u: float, v: float) -> bool:
        """True if the pixel lies within the area spanned by the calibration points."""
        return cv2.pointPolygonTest(self._area, (float(u), float(v)), False) >= 0
