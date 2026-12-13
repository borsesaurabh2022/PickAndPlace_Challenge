"""Part 2 on its own: turn Part 1's detections into robot pick and approach poses.

Examples:
    python -m pickplace.calibration                                  # reads results/detections.json
    python -m pickplace.calibration results/edges/detections.json --output results/edges
"""

import argparse
import logging
import sys

from pickplace.calibration.poses import (
    APPROACH_OFFSET_MM,
    PICK_HEIGHT_MM,
    pick_targets,
    read_detections,
    save_poses,
)
from pickplace.calibration.transform import DEFAULT_CALIBRATION_FILE, Calibration
from pickplace.errors import PickPlaceError

log = logging.getLogger("pickplace.calibration")


def main(argv=None) -> int:
    args = _parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(levelname)-7s %(message)s")
    try:
        return _run(args)
    except PickPlaceError as error:
        log.error("%s", error)
        return 1


def _run(args) -> int:
    calibration = Calibration.from_file(args.calibration)
    log.info("Calibration %s: points agree within %.3f mm", args.calibration, calibration.residual_mm)

    parts, info = read_detections(args.detections)
    log.info("%d part(s) from %s (%s)", len(parts), args.detections,
             "live camera" if info.get("is_live") else "stored image")
    if not parts:
        log.warning("No parts in %s, nothing to pick", args.detections)

    targets = pick_targets(parts, calibration, args.pick_height, args.approach_offset)
    path = save_poses(targets, args.output, {
        "detections": str(args.detections),
        "calibration": str(args.calibration),
        "source": info.get("source"),
        "is_live": info.get("is_live"),
    })

    _print_table(targets)
    log.info("Saved %s", path.resolve())
    return 0


def _parse_args(argv):
    parser = argparse.ArgumentParser(
        prog="python -m pickplace.calibration",
        description="Convert detected parts (pixels) into robot pick and approach poses (mm).",
    )
    parser.add_argument("detections", nargs="?", default="results/detections.json",
                        help="Part 1 output (default: results/detections.json)")
    parser.add_argument("--calibration", default=DEFAULT_CALIBRATION_FILE,
                        help="calibration file (default: config/calibration.yaml)")
    parser.add_argument("--output", default="results", help="folder for poses.json (default: results)")
    parser.add_argument("--pick-height", type=float, default=PICK_HEIGHT_MM,
                        help=f"z of the pick pose in mm (default: {PICK_HEIGHT_MM:g})")
    parser.add_argument("--approach-offset", type=float, default=APPROACH_OFFSET_MM,
                        help=f"approach pose height above the pick pose in mm (default: {APPROACH_OFFSET_MM:g})")
    parser.add_argument("-v", "--verbose", action="store_true", help="show debug messages")
    return parser.parse_args(argv)


def _print_table(targets):
    print()
    print(f"{'part':>4}  {'x [mm]':>8}  {'y [mm]':>8}  {'pick z':>6}  {'approach z':>10}  "
          f"{'yaw [deg]':>9}  calibrated area")
    for t in targets:
        p = t.pick
        area = "inside" if t.in_calibrated_area else "OUTSIDE"
        print(f"{t.part_id:>4}  {p.x:>8.1f}  {p.y:>8.1f}  {p.z:>6.0f}  {t.approach.z:>10.0f}  "
              f"{p.yaw:>9.1f}  {area}")
    print()


if __name__ == "__main__":
    sys.exit(main())
