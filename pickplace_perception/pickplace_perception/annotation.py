# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Draw the bounding box and label of each detected part, with a one-line info bar below the image.

Boxes green, status green (OK) or yellow (warning) as in IEC 60073.
"""

import cv2
import numpy as np

# BGR colours
GREEN = (0, 200, 0)
YELLOW = (0, 215, 255)
WHITE = (255, 255, 255)
BAR = (30, 30, 30)

FONT = cv2.FONT_HERSHEY_SIMPLEX


def annotate(image, detections, info=""):
    """Return a copy of the image with the parts, their labels and the info bar drawn on it."""
    out = image.copy()
    s = max(image.shape[:2]) / 640  # sizes are tuned for 640 px wide images and scaled from there
    thick = max(1, round(s))

    for d in detections:
        corners = np.round(np.array(d.corners)).astype(np.int32)
        cv2.polylines(out, [corners], True, GREEN, thick, cv2.LINE_AA)
    taken = [_bounds(d.corners) for d in detections]
    for d in detections:
        taken.append(_draw_label(out, d, s, taken))

    # info in white, only the status in green or yellow
    status, colour = detection_status(len(detections))
    pieces = [(f"{info}  |  ", WHITE)] if info else []
    return _add_info_bar(out, pieces + [(status, colour)], s)


def info_text(source, source_name, method):
    """Info bar text, e.g. "Source: Image  |  Image: six_objects.jpg  |  Method: edges"."""
    if source == "webcam":
        text = "Source: Webcam" + (f"  |  Camera: {source_name}" if source_name else "")
    else:
        text = "Source: Image" + (f"  |  Image: {source_name}" if source_name else "")
    return f"{text}  |  Method: {method}"


def detection_status(found):
    if found == 0:
        return "Status: WARNING, no parts detected", YELLOW
    return f"Status: OK, {found} part{'s' if found != 1 else ''} detected", GREEN


def _draw_label(img, d, s, taken):
    """Draw the label of one part and return the rectangle it covers."""
    lines = [f"u = {d.u:.1f} px", f"v = {d.v:.1f} px", f"angle = {d.angle_deg:.1f} deg"]
    font_scale, text_thick = 0.33 * s, max(1, round(s))
    sizes = [cv2.getTextSize(text, FONT, font_scale, text_thick)[0] for text in lines]
    pad = round(3 * s)
    line_h = max(h for _, h in sizes) + pad
    box_w = max(w for w, _ in sizes) + 2 * pad
    box_h = line_h * len(lines) + pad

    # Below the part, centred. If that covers a part or another label, or runs off the image,
    # try above, right and left, and keep the spot that covers the least.
    x0, y0, x1, y1 = _bounds(d.corners)
    gap = round(5 * s)
    candidates = [
        (d.u - box_w / 2, y1 + gap),
        (d.u - box_w / 2, y0 - gap - box_h),
        (x1 + gap, d.v - box_h / 2),
        (x0 - gap - box_w, d.v - box_h / 2),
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
        cv2.putText(img, text, (x + pad, y + (i + 1) * line_h), FONT, font_scale, WHITE, text_thick, cv2.LINE_AA)
    return best[1]


def _add_info_bar(img, pieces, s):
    """Draw (text, colour) pieces in a bar below the image, a piece that does not fit starts a new line."""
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
            cv2.putText(bar, text, (x, (i + 1) * line_h), FONT, font_scale, colour, text_thick, cv2.LINE_AA)
    return np.vstack([img, bar])


def _bounds(corners):
    us = [u for u, _ in corners]
    vs = [v for _, v in corners]
    return min(us), min(vs), max(us), max(vs)


def _overlap(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    return w * h if w > 0 and h > 0 else 0
