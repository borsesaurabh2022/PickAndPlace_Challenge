"""Draw detected parts on the image and save the results for the next step.

Overlay conventions:
- green outline = accepted part; status line green (OK) or yellow (warning), as in IEC 60073
- axes: x/u in red, y/v in green, as in ROS / RViz
- labels: white ASCII text with units on a translucent black box
"""

import json
import math
from pathlib import Path

import cv2
import numpy as np

from pickplace.errors import ErrorCode, OutputError
from pickplace.perception.detection import Detection

# BGR colours
GREEN = (0, 200, 0)
RED = (0, 0, 255)
YELLOW = (0, 215, 255)
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
BAR = (30, 30, 30)

FONT = cv2.FONT_HERSHEY_SIMPLEX
ANGLE_CONVENTION = "long side vs. +u axis, degrees in (-90, 90], positive = clockwise on screen"


def annotate(image: np.ndarray, detections: list[Detection], info: str = "",
             expected: int | None = None) -> np.ndarray:
    """Return a copy of the image with the parts drawn on it and an info bar below it.

    With `expected` (the number of parts really on the table) the status is only OK
    when that many parts were detected.
    """
    out = image.copy()
    s = max(image.shape[:2]) / 640
    thick = max(1, round(2 * s))

    _draw_image_axes(out, s, thick)
    for d in detections:
        _draw_part(out, d, thick)

    taken = [_bounds(d.corners) for d in detections]
    for d in detections:
        taken.append(_draw_label(out, d, s, taken))

    # source, image and method in white; only the status is green (OK) or yellow (warning)
    status, colour = detection_status(len(detections), expected)
    pieces = [(f"{info}  |  ", WHITE)] if info else []
    return _add_info_bar(out, pieces + [(status, colour)], s)


def detection_status(found: int, expected: int | None = None):
    """Status text and colour for the info bar."""
    if expected is not None:
        if found == expected:
            return f"Status: OK, {found} of {expected} parts detected", GREEN
        return f"Status: WARNING, {found} of {expected} parts detected", YELLOW
    if found == 0:
        return "Status: WARNING, no parts detected", YELLOW
    return f"Status: OK, {found} part{'s' if found != 1 else ''} detected", GREEN


def save_results(annotated: np.ndarray, detections: list[Detection], out_dir, info: dict | None = None):
    """Write annotated.jpg and detections.json into out_dir. Returns both paths."""
    out_dir = Path(out_dir)
    image_path = out_dir / "annotated.jpg"
    json_path = out_dir / "detections.json"

    data = dict(info or {})
    data["units"] = "px"
    data["angle_convention"] = ANGLE_CONVENTION
    data["parts"] = [_part_to_json(d) for d in detections]

    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(image_path), annotated):
            raise OSError(f"{image_path.name} could not be encoded")
        json_path.write_text(json.dumps(data, indent=2))
    except OSError as error:
        raise OutputError(ErrorCode.RESULT_NOT_SAVED,
                          f"Cannot write results to {out_dir}: {error.strerror or error}") from error
    return image_path, json_path


def _draw_image_axes(img, s, thick):
    # pixel frame: origin top-left, u to the right, v downwards
    origin = (round(8 * s), round(8 * s))
    length = round(45 * s)
    u_end = (origin[0] + length, origin[1])
    v_end = (origin[0], origin[1] + length)
    _arrow(img, origin, u_end, RED, thick)
    _arrow(img, origin, v_end, GREEN, thick)

    font_scale, text_thick = 0.45 * s, max(1, round(s))
    cv2.putText(img, "u", (u_end[0] + round(5 * s), u_end[1] + round(5 * s)),
                FONT, font_scale, RED, text_thick, cv2.LINE_AA)
    cv2.putText(img, "v", (v_end[0] - round(4 * s), v_end[1] + round(15 * s)),
                FONT, font_scale, GREEN, text_thick, cv2.LINE_AA)


def _draw_part(img, d, thick):
    corners = np.round(np.array(d.corners)).astype(np.int32)
    cv2.polylines(img, [corners], True, GREEN, thick, cv2.LINE_AA)

    # the part's own frame at its centre: x' along the long side, y' along the short side
    a = math.radians(d.angle_deg)
    cx, cy = d.center
    x_end = (cx + 0.5 * d.length * math.cos(a), cy + 0.5 * d.length * math.sin(a))
    y_end = (cx - 0.5 * d.width * math.sin(a), cy + 0.5 * d.width * math.cos(a))
    _arrow(img, _pt(d.center), _pt(x_end), RED, thick)
    _arrow(img, _pt(d.center), _pt(y_end), GREEN, thick)


def _arrow(img, start, end, colour, thick):
    # a thin black halo keeps the arrow visible on white paper and on coloured parts alike
    cv2.arrowedLine(img, start, end, BLACK, thick + max(1, thick // 3), cv2.LINE_AA, tipLength=0.2)
    cv2.arrowedLine(img, start, end, colour, thick, cv2.LINE_AA, tipLength=0.2)


def _draw_label(img, d, s, taken):
    """Draw the label of one part and return the rectangle it occupies."""
    lines = [
        f"u = {d.center[0]:.1f} px",
        f"v = {d.center[1]:.1f} px",
        f"angle = {d.angle_deg:.1f} deg",
    ]
    font_scale, text_thick = 0.33 * s, max(1, round(s))
    sizes = [cv2.getTextSize(text, FONT, font_scale, text_thick)[0] for text in lines]
    pad = round(3 * s)
    line_h = max(h for _, h in sizes) + pad
    box_w = max(w for w, _ in sizes) + 2 * pad
    box_h = line_h * len(lines) + pad

    # Below the part, centred. Only if that covers a part or another label, or runs off
    # the image, try above, right and left, and keep the spot that covers the least.
    x0, y0, x1, y1 = _bounds(d.corners)
    cx, cy = d.center
    gap = round(5 * s)
    candidates = [
        (cx - box_w / 2, y1 + gap),
        (cx - box_w / 2, y0 - gap - box_h),
        (x1 + gap, cy - box_h / 2),
        (x0 - gap - box_w, cy - box_h / 2),
    ]
    img_h, img_w = img.shape[:2]
    best = None
    for x, y in candidates:
        x = int(min(max(x, 0), img_w - box_w))
        y = int(min(max(y, 0), img_h - box_h))
        rect = (x, y, x + box_w, y + box_h)
        covered = sum(_overlap(rect, other) for other in taken)
        if best is None or covered < best[0]:
            best = (covered, rect)
    x, y, _, _ = best[1]

    box = img[y:y + box_h, x:x + box_w]
    box[:] = (box * 0.3).astype(np.uint8)  # translucent black
    for i, text in enumerate(lines):
        cv2.putText(img, text, (x + pad, y + (i + 1) * line_h), FONT, font_scale, WHITE,
                    text_thick, cv2.LINE_AA)
    return best[1]


def _add_info_bar(img, pieces, s):
    """Draw (text, colour) pieces in a bar below the image; a piece that does not fit starts a new line."""
    font_scale, text_thick = 0.4 * s, max(1, round(s))
    margin = round(8 * s)
    lines, x = [[]], margin
    for text, colour in pieces:
        width = cv2.getTextSize(text, FONT, font_scale, text_thick)[0][0]
        if lines[-1] and x + width > img.shape[1] - margin:
            lines.append([])
            x = margin
        lines[-1].append((x, text, colour))
        x += width

    line_h = cv2.getTextSize("Ag", FONT, font_scale, text_thick)[0][1] + round(8 * s)
    bar = np.full((line_h * len(lines) + round(6 * s), img.shape[1], 3), BAR, np.uint8)
    for i, line in enumerate(lines):
        for x, text, colour in line:
            cv2.putText(bar, text, (x, (i + 1) * line_h), FONT, font_scale, colour,
                        text_thick, cv2.LINE_AA)
    return np.vstack([img, bar])


def _bounds(corners):
    us = [u for u, _ in corners]
    vs = [v for _, v in corners]
    return min(us), min(vs), max(us), max(vs)


def _overlap(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    return w * h if w > 0 and h > 0 else 0


def _part_to_json(d):
    return {
        "id": d.id,
        "center": [round(d.center[0], 2), round(d.center[1], 2)],
        "angle_deg": round(d.angle_deg, 2),
        "length": round(d.length, 2),
        "width": round(d.width, 2),
        "corners": [[round(u, 1), round(v, 1)] for u, v in d.corners],
        "image_size": list(d.image_size),
    }


def _pt(p):
    return round(p[0]), round(p[1])
