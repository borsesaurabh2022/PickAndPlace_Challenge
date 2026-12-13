"""Part 1 on its own: read a frame, detect the parts, save the annotated image and the results.

Examples:
    python -m pickplace.perception --image data/test_photo.jpg
    python -m pickplace.perception --camera 0 --image data/test_photo.jpg   # webcam, photo as fallback
    python -m pickplace.perception --image data/test_photo.jpg --method edges --output results/edges
"""

import argparse
import logging
import sys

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

    live = "live" if frame.is_live else "not live"
    summary = f"method: {args.method} | {frame.source} | {width}x{height} | {live}"
    annotated = annotate(frame.image, parts, summary)
    info = {"source": frame.source, "is_live": frame.is_live, "method": args.method,
            "image_size": [width, height]}
    image_path, json_path = save_results(annotated, parts, args.output, info)

    _print_table(parts)
    log.info("Saved %s", image_path.resolve())
    log.info("Saved %s", json_path.resolve())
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
    parser.add_argument("-v", "--verbose", action="store_true", help="show debug messages")
    args = parser.parse_args(argv)
    if args.image is None and args.camera is None:
        parser.error(f"[{ErrorCode.NO_SOURCE.value}] : No webcam and no local image given, "
                     "use --image, --camera, or both")
    return args


def _print_table(parts):
    print()
    print(f"{'part':>4}  {'u [px]':>9}  {'v [px]':>9}  {'theta [deg]':>11}  {'length x width [px]':>19}")
    for d in parts:
        size = f"{d.length:.0f} x {d.width:.0f}"
        print(f"{d.id:>4}  {d.center[0]:>9.1f}  {d.center[1]:>9.1f}  {d.angle_deg:>11.1f}  {size:>19}")
    print()


if __name__ == "__main__":
    sys.exit(main())
