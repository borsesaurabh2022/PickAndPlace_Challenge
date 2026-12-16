# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Draw the bounding box, centre and tag of each detected part, with a one-line info bar below the image.

Boxes green, status green (OK) or yellow (warning) as in IEC 60073.
"""

import cv2
import numpy as np

# BGR colours
GREEN = (0, 200, 0)
BOX = (0, 140, 0)  # darker green, white text on it stays readable
YELLOW = (0, 215, 255)
WHITE = (255, 255, 255)
BAR = (30, 30, 30)

FONT = cv2.FONT_HERSHEY_SIMPLEX


def annotate(image, detections, info=""):
    """Return a copy of the image with the parts, their tags and the info bar drawn on it."""
    out = image.copy()
    s = max(image.shape[:2]) / 640  # sizes are tuned for 640 px wide images and scaled from there
    thick = max(2, round(2 * s))

    for d in detections:
        corners = np.round(np.array(d.corners)).astype(np.int32)
        cv2.polylines(out, [corners], True, BOX, thick, cv2.LINE_AA)
        centre, radius = (round(d.u), round(d.v)), max(3, round(3 * s))
        cv2.circle(out, centre, radius + max(1, round(s)), WHITE, cv2.FILLED, cv2.LINE_AA)  # visible on dark parts
        cv2.circle(out, centre, radius, BOX, cv2.FILLED, cv2.LINE_AA)
    boxes = [_bounds(d.corners) for d in detections]
    tags = []
    for i, d in enumerate(detections):
        tags.append(_draw_tag(out, d, s, boxes[:i] + boxes[i + 1:] + tags))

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


def _draw_tag(img, d, s, taken):
    """Draw the tag of one part, e.g. "P1 (170, 140) 30.0 deg", along an edge of its box.

    Return the rectangle the tag covers.
    """
    text = f"P{d.part_id} ({d.u:.0f}, {d.v:.0f}) {d.angle_deg:.1f} deg"
    font_scale, text_thick = 0.28 * s, max(1, round(s))
    (text_w, text_h), _ = cv2.getTextSize(text, FONT, font_scale, text_thick)
    pad = max(2, round(2 * s))
    tag_w, tag_h = text_w + 2 * pad, text_h + 2 * pad
    tag = np.full((tag_h, tag_w, 3), BOX, np.uint8)
    cv2.putText(tag, text, (pad, pad + text_h), FONT, font_scale, WHITE, text_thick, cv2.LINE_AA)

    # The two box edges closest to horizontal, so the text tilts 45 deg at most: the upper and the lower one,
    # each from its left end to its right end.
    corners = np.array(d.corners)
    edges = [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
    flat = sorted(edges, key=lambda e: abs(e[1][1] - e[0][1]) / (abs(e[1][0] - e[0][0]) + 1e-6))[:2]
    top, bottom = sorted((sorted(e, key=lambda p: p[0]) for e in flat), key=lambda e: e[0][1] + e[1][1])
    along = (top[1] - top[0]) / max(np.linalg.norm(top[1] - top[0]), 1e-6)
    down = np.array([-along[1], along[0]])

    # On the top edge from its left end. If that covers a part or another tag, or runs off the image,
    # try it from the right end, then under the bottom edge, and keep the spot that covers the least.
    candidates = [
        top[0] - tag_h * down,
        top[1] - tag_w * along - tag_h * down,
        bottom[0],
        bottom[1] - tag_w * along,
    ]
    img_h, img_w = img.shape[:2]
    best = None
    for origin in candidates:
        outline = [origin + x * along + y * down for x, y in ((0, 0), (tag_w, 0), (tag_w, tag_h), (0, tag_h))]
        rect = _bounds(outline)
        off_image = (rect[2] - rect[0]) * (rect[3] - rect[1]) - _overlap(rect, (0, 0, img_w, img_h))
        covered = off_image + sum(_overlap(rect, other) for other in taken)
        if best is None or covered < best[0]:
            best = (covered, origin, rect)
    _, origin, rect = best
    shift = np.array([max(0.0, -rect[0]) - max(0.0, rect[2] - img_w), max(0.0, -rect[1]) - max(0.0, rect[3] - img_h)])
    origin, rect = origin + shift, (rect[0] + shift[0], rect[1] + shift[1], rect[2] + shift[0], rect[3] + shift[1])

    # paste the tag turned along the edge, into the part of the image it covers
    x0, y0 = max(0, int(rect[0])), max(0, int(rect[1]))
    x1, y1 = min(img_w, int(np.ceil(rect[2])) + 1), min(img_h, int(np.ceil(rect[3])) + 1)
    if x1 <= x0 or y1 <= y0:
        return rect
    to_image = np.array([[along[0], down[0], origin[0] - x0], [along[1], down[1], origin[1] - y0]])
    patch = cv2.warpAffine(tag, to_image, (x1 - x0, y1 - y0))
    alpha = cv2.warpAffine(np.full((tag_h, tag_w), 255, np.uint8), to_image, (x1 - x0, y1 - y0))
    alpha = alpha[..., None] / 255.0
    roi = img[y0:y1, x0:x1]
    roi[:] = (roi * (1.0 - alpha) + patch * alpha).astype(np.uint8)
    return rect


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
