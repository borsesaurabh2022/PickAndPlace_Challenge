"""Frame acquisition for the vision pipeline: a webcam, or a local image as fallback."""

import logging
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Protocol

import cv2
import numpy as np

from pickplace.errors import ErrorCode, InputError, PickPlaceError

log = logging.getLogger(__name__)

# Resolution of the camera described in the assignment. We ask the webcam for it,
# but drivers are free to ignore the request.
CAMERA_RESOLUTION = (640, 480)


class FrameAcquisitionError(PickPlaceError, RuntimeError):
    """No frame could be read from the webcam or the local image."""


@dataclass(frozen=True)
class Frame:
    image: np.ndarray  # BGR, uint8, at the source's own resolution
    source: str  # e.g. "camera 0" or "image file data/test_photo.jpg"
    is_live: bool  # False when the frame comes from the local image


class FrameReader(Protocol):
    """Anything CameraSource can read from: the webcam, a local image, later a simulator."""

    name: str

    def read(self) -> np.ndarray: ...

    def close(self) -> None: ...


class WebcamSource:
    """Webcam read through OpenCV.

    The first few frames after opening are thrown away while auto-exposure settles.
    After a failed read the device is released, so the next read reconnects.
    """

    def __init__(self, index: int = 0, resolution=CAMERA_RESOLUTION, warmup_frames: int = 5,
                 capture_factory: Callable[[int], cv2.VideoCapture] = cv2.VideoCapture):
        self.index = index
        self.name = f"camera {index}"
        self.resolution = resolution
        self.warmup_frames = warmup_frames
        self._capture_factory = capture_factory  # tests pass a fake VideoCapture here
        self._capture = None

    def read(self) -> np.ndarray:
        if self._capture is None:
            self._open()
        return self._grab()

    def close(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None

    def _open(self):
        capture = self._capture_factory(self.index)
        if not capture.isOpened():
            capture.release()
            raise FrameAcquisitionError(
                ErrorCode.WEBCAM_MISSING,
                f"Webcam {self.index} not available, unable to open it "
                "(not connected, used by another program, or no permission)",
            )
        width, height = self.resolution
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self._capture = capture
        for _ in range(self.warmup_frames):
            self._grab()

    def _grab(self):
        ok, frame = self._capture.read()
        if not ok or frame is None or frame.size == 0:
            self.close()
            raise FrameAcquisitionError(
                ErrorCode.WEBCAM_READ_FAILED,
                f"Webcam {self.index} is open but returned no frame, unable to read an image",
            )
        return frame


class ImageFileSource:
    """A photo stored on disk, used when no webcam is available."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.name = f"image file {self.path}"

    def read(self) -> np.ndarray:
        if not self.path.is_file():
            raise FrameAcquisitionError(
                ErrorCode.IMAGE_MISSING, f"Image file {self.path} not found, unable to load it"
            )
        image = cv2.imread(str(self.path), cv2.IMREAD_COLOR)
        if image is None:
            raise FrameAcquisitionError(
                ErrorCode.IMAGE_UNREADABLE,
                f"Image file {self.path} could not be decoded, unable to use it "
                "(corrupt, unsupported format, or no permission)",
            )
        return image

    def close(self) -> None:
        pass  # the file is read in one go, nothing stays open


class CameraSource:
    """Provide frames for the vision pipeline, at the source's own resolution.

    - Webcam: read first, and retried with a clear error message when it fails.
    - Local image: a stored image file, used when no webcam is configured.
    - Fallback: if the webcam still fails after the last retry, the local image is used,
      and if neither works, FrameAcquisitionError is raised.
    """

    def __init__(self, camera: FrameReader | None = None, image: FrameReader | None = None,
                 attempts: int = 3, retry_delay_s: float = 1.0,
                 sleep: Callable[[float], None] = time.sleep):
        if camera is None and image is None:
            raise InputError(ErrorCode.NO_SOURCE,
                             "No webcam and no local image given, unable to get a frame")
        if attempts < 1:
            raise InputError(ErrorCode.INVALID_CONFIG, f"attempts must be at least 1, got {attempts}")
        self.camera = camera
        self.image = image
        self.attempts = attempts
        self.retry_delay_s = retry_delay_s
        self._sleep = sleep  # tests replace this so they don't really wait

    def read(self) -> Frame:
        if self.camera is not None:
            try:
                return Frame(self._read_camera_with_retry(), self.camera.name, is_live=True)
            except FrameAcquisitionError:
                if self.image is None:
                    raise
                log.warning("Webcam unavailable, falling back to %s (not a live image)",
                            self.image.name)
        return Frame(self.image.read(), self.image.name, is_live=False)

    def close(self) -> None:
        for reader in (self.camera, self.image):
            if reader is not None:
                reader.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _read_camera_with_retry(self):
        last_error = None
        for attempt in range(1, self.attempts + 1):
            try:
                return self.camera.read()
            except FrameAcquisitionError as error:
                last_error = error
                log.error("Attempt %d/%d failed: %s", attempt, self.attempts, error)
                if attempt < self.attempts:
                    log.info("Retrying in %.1f s", self.retry_delay_s)
                    self._sleep(self.retry_delay_s)
        raise FrameAcquisitionError(
            ErrorCode.CAMERA_UNAVAILABLE,
            f"Still no frame from {self.camera.name} after {self.attempts} attempts, unable to continue",
        ) from last_error
