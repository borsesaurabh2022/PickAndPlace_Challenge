"""Pick and approach poses for the detected parts, in the robot base frame."""

import json
import logging
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from pickplace.calibration.transform import Calibration
from pickplace.errors import ErrorCode, InputError, OutputError
from pickplace.perception.detection import Detection
from pickplace.pose import Pose

log = logging.getLogger(__name__)

PICK_HEIGHT_MM = 20.0
APPROACH_OFFSET_MM = 50.0  # the approach pose is this far above the pick pose
FRAME_NOTE = ("robot base frame, x/y/z in mm, yaw in degrees counter-clockwise about +z "
              "seen from above, tool pointing straight down")


@dataclass(frozen=True)
class PickTarget:
    part_id: int
    pick: Pose
    approach: Pose
    in_calibrated_area: bool  # False: the position is extrapolated and less certain


def pick_targets(detections: list[Detection], calibration: Calibration,
                 pick_height_mm: float = PICK_HEIGHT_MM,
                 approach_offset_mm: float = APPROACH_OFFSET_MM) -> list[PickTarget]:
    """One pick target per detected part: pick pose at pick_height_mm, approach pose above it."""
    if approach_offset_mm <= 0:
        raise InputError(ErrorCode.INVALID_CONFIG,
                         f"Approach offset must be positive (got {approach_offset_mm} mm)")

    targets = []
    for d in detections:
        u, v = calibration.scale_to_camera(*d.center, d.image_size)
        x, y = calibration.to_robot(u, v)
        pick = Pose(x, y, pick_height_mm, calibration.to_robot_yaw(d.angle_deg))
        approach = replace(pick, z=pick_height_mm + approach_offset_mm)

        inside = calibration.is_inside(u, v)
        if not inside:
            log.warning("Part %d at (%.0f, %.0f) px lies outside the calibrated area, "
                        "its robot position is less certain", d.id, u, v)
        targets.append(PickTarget(d.id, pick, approach, inside))
    return targets


def read_detections(path) -> tuple[list[Detection], dict]:
    """Read Part 1's detections.json. Returns the parts and the other entries (source, ...)."""
    path = Path(path)
    if not path.is_file():
        raise InputError(ErrorCode.DETECTIONS_MISSING,
                         f"Detections file not found: {path} (run Part 1 first)")
    try:
        data = json.loads(path.read_text())
        parts = [
            Detection(
                id=p["id"],
                center=tuple(p["center"]),
                angle_deg=p["angle_deg"],
                length=p["length"],
                width=p["width"],
                corners=tuple(tuple(c) for c in p["corners"]),
                image_size=tuple(p["image_size"]),
            )
            for p in data["parts"]
        ]
    except (json.JSONDecodeError, KeyError, TypeError) as error:
        raise InputError(ErrorCode.DETECTIONS_INVALID,
                         f"Detections file is not valid Part 1 output: {path}") from error
    info = {key: value for key, value in data.items() if key != "parts"}
    return parts, info


def read_pick_targets(path) -> tuple[list[PickTarget], dict]:
    """Read Part 2's poses.json. Returns the pick targets and the other entries (source, ...)."""
    path = Path(path)
    if not path.is_file():
        raise InputError(ErrorCode.POSES_MISSING, f"Poses file not found: {path} (run Part 2 first)")
    try:
        data = json.loads(path.read_text())
        targets = [
            PickTarget(
                part_id=t["part_id"],
                pick=Pose(**t["pick"]),
                approach=Pose(**t["approach"]),
                in_calibrated_area=t["in_calibrated_area"],
            )
            for t in data["targets"]
        ]
    except (json.JSONDecodeError, KeyError, TypeError) as error:
        raise InputError(ErrorCode.POSES_INVALID, f"Poses file is not valid Part 2 output: {path}") from error
    info = {key: value for key, value in data.items() if key != "targets"}
    return targets, info


def save_poses(targets: list[PickTarget], out_dir, info: dict | None = None) -> Path:
    """Write poses.json into out_dir and return its path."""
    out_dir = Path(out_dir)
    path = out_dir / "poses.json"
    data = dict(info or {})
    data["frame"] = FRAME_NOTE
    data["targets"] = [
        {
            "part_id": t.part_id,
            "in_calibrated_area": t.in_calibrated_area,
            "pick": {key: round(value, 2) for key, value in asdict(t.pick).items()},
            "approach": {key: round(value, 2) for key, value in asdict(t.approach).items()},
        }
        for t in targets
    ]
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data, indent=2))
    except OSError as error:
        raise OutputError(ErrorCode.RESULT_NOT_SAVED,
                          f"Cannot write poses to {out_dir}: {error.strerror or error}") from error
    return path
