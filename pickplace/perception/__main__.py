"""Part 1 on its own: read a frame, detect the parts, save the annotated image and the results.

Examples:
    python -m pickplace.perception --image data/test_photo.jpg
    python -m pickplace.perception --camera 0 --image data/test_photo.jpg   # webcam, photo as fallback
    python -m pickplace.perception --image data/test_photo.jpg --method edges --output results/edges
    python -m pickplace.perception --image data/test_photo.jpg --show   # also open the result
    python -m pickplace.perception --image data/test_photo.jpg --expected 5   # OK only if 5 found
"""

import argparse
import logging
import os
import sys
from pathlib import Path

import cv2

from pickplace.errors import ErrorCode, PickPlaceError
from pickplace.perception.annotate import annotate, save_results
from pickplace.perception.camera import CameraSource, ImageFileSource, WebcamSource
from pickplace.perception.detection import MASK_METHODS, DetectorConfig, detect_parts

log = logging.getLogger("pickplace.perception")


def main(argv=None) -> int:
    args = _parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(levelname)-7s %(message)s")
    # OpenCV prints its own low-level warnings when a camera is missing;
    # our messages already say what went wrong.
    cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_SILENT)

    try:
        return _run(args)
    except PickPlaceError as error:
        log.error("%s", error)
        return 1


def _run(args) -> int:
    camera = WebcamSource(args.camera) if args.camera is not None else None
    image = ImageFileSource(args.image) if args.image else None
    with CameraSource(camera, image, attempts=args.attempts, retry_delay_s=args.retry_delay) as source:
        frame = source.read()

    height, width = frame.image.shape[:2]
    log.info("Frame from %s (%dx%d, %s)", frame.source, width, height, "live" if frame.is_live else "not live")

    parts = detect_parts(frame.image, DetectorConfig(method=args.method))
    if not parts:
        log.warning("No parts found. Try --method edges, or check the lighting and the background.")
    elif args.expected is not None and len(parts) != args.expected:
        log.warning("Expected %d part(s), detected %d. White parts on white paper? Try --method edges.",
                    args.expected, len(parts))

    # where the frame really came from: a webcam failure with an image fallback shows "Image"
    if frame.is_live:
        summary = f"Source: Webcam  |  Camera: {args.camera}  |  Method: {args.method}"
    else:
        summary = f"Source: Image  |  Image: {Path(args.image).name}  |  Method: {args.method}"
    annotated = annotate(frame.image, parts, summary, expected=args.expected)
    info = {"source": frame.source, "is_live": frame.is_live, "method": args.method,
            "image_size": [width, height], "expected_parts": args.expected}
    image_path, json_path = save_results(annotated, parts, args.output, info)

    _print_table(parts)
    log.info("Saved %s", image_path.resolve())
    log.info("Saved %s", json_path.resolve())
    if args.show:
        _show(annotated, f"Part 1: {args.method}, {len(parts)} part(s)", image_path)
    return 0


def _parse_args(argv):
    parser = argparse.ArgumentParser(
        prog="python -m pickplace.perception",
        description="Detect rectangular parts on white paper and save an annotated image.",
    )
    parser.add_argument("--image", help="photo to use, or the fallback if --camera fails")
    parser.add_argument("--camera", type=int, help="webcam index, e.g. 0")
    parser.add_argument("--method", choices=MASK_METHODS, default="threshold",
                        help="how parts are separated from the paper (default: threshold)")
    parser.add_argument("--output", default="results", help="folder for the results (default: results)")
    parser.add_argument("--attempts", type=int, default=3, help="webcam attempts before giving up")
    parser.add_argument("--retry-delay", type=float, default=1.0, help="seconds between webcam attempts")
    parser.add_argument("--expected", type=int, metavar="N",
                        help="number of parts on the table: the status is OK only if N are detected")
    parser.add_argument("--show", action="store_true",
                        help="also open the annotated image in a window (any key closes it)")
    parser.add_argument("-v", "--verbose", action="store_true", help="show debug messages")
    args = parser.parse_args(argv)
    if args.image is None and args.camera is None:
        parser.error(f"[{ErrorCode.NO_SOURCE.value}] : No image source: use --image, --camera or both")
    if args.expected is not None and args.expected < 1:
        parser.error(f"[{ErrorCode.INVALID_CONFIG.value}] : Expected parts must be at least 1 "
                     f"(got {args.expected})")
    return args


def _show(image, title, saved_path, max_size=(1280, 900)):
    """Open the image in a window that fits on the screen; any key or the close button ends it."""
    if not _has_display():
        log.warning("Cannot open a window (no display), see %s", saved_path)
        return
    height, width = image.shape[:2]
    scale = min(1.0, max_size[0] / width, max_size[1] / height)
    try:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, int(width * scale), int(height * scale))
        cv2.imshow(title, image)
        log.info("Showing the result, press any key to close the window")
        while cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) >= 1:
            if cv2.waitKey(100) != -1:
                break
        cv2.destroyAllWindows()
    except cv2.error:  # e.g. an OpenCV build without window support
        log.warning("Cannot open a window with this OpenCV build, see %s", saved_path)


def _has_display() -> bool:
    # On Linux a window needs an X11 or Wayland session; opening one without it can crash OpenCV.
    if sys.platform.startswith("linux"):
        return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    return True


def _print_table(parts):
    print()
    print(f"{'part':>4}  {'u [px]':>9}  {'v [px]':>9}  {'theta [deg]':>11}  {'length x width [px]':>19}")
    for d in parts:
        size = f"{d.length:.0f} x {d.width:.0f}"
        print(f"{d.id:>4}  {d.center[0]:>9.1f}  {d.center[1]:>9.1f}  {d.angle_deg:>11.1f}  {size:>19}")
    print()


if __name__ == "__main__":
    sys.exit(main())
