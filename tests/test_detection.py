"""Detection accuracy on synthetic scenes with known parts, for both mask methods.

Run with `pytest -s -k accuracy` to also see the accuracy table of every scene.
"""

import math
from pathlib import Path

import cv2
import pytest

from pickplace.perception.detection import DetectorConfig, detect_parts

DATA = Path(__file__).parent / "data"
CENTRE_TOLERANCE_PX = 3.0
ANGLE_TOLERANCE_DEG = 1.0

# Synthetic test images with the (u, v, angle) of each object as it was rendered.

# four_objects.jpg: 640 x 480, plain paper with uneven light and noise
FOUR_OBJECTS = {
    "black domino": (170, 140, 30),
    "yellow eraser": (460, 125, -60),
    "blue matchbox": (200, 350, 0),
    "red eraser": (470, 345, 85),
}

# six_objects.jpg: 2016 x 1512 with shadows, pips, a printed label and JPEG noise
SIX_OBJECTS = {
    "white domino": (380, 360, 20),
    "red domino": (1010, 330, -35),
    "black domino": (1640, 380, 70),
    "matchbox": (420, 1080, 10),
    "pink eraser": (1040, 1110, -60),
    "white eraser": (1620, 1100, 45),
}

# White parts on white paper do not stand out in colour or brightness: a known limit
# of the threshold method. The edge method finds them through their outline.
MISSED_BY_THRESHOLD = {"white domino", "white eraser"}


SCENES = {"four_objects": FOUR_OBJECTS, "six_objects": SIX_OBJECTS}


def load_scene(name):
    """Return the image and the true (u, v, angle) of every object in it."""
    image = cv2.imread(str(DATA / f"{name}.jpg"))
    assert image is not None, f"test image {name}.jpg is missing in {DATA}"
    return image, SCENES[name]


@pytest.mark.parametrize("method", ["threshold", "edges"])
@pytest.mark.parametrize("scene", ["four_objects", "six_objects"])
def test_detection_accuracy(scene, method):
    image, truth = load_scene(scene)
    known_misses = [obj for obj in truth if method == "threshold" and obj in MISSED_BY_THRESHOLD]

    parts = detect_parts(image, DetectorConfig(method=method))

    note = f" ({len(known_misses)} known misses: white on white paper)" if known_misses else ""
    print(f"\n{scene} / {method}: {len(parts)} found / {len(truth)} expected{note}")
    print(f"{'object':<14} {'true (u, v)':>14} {'found (u, v)':>18} {'err px':>7} "
          f"{'true deg':>9} {'found deg':>10} {'err deg':>8}")
    remaining = list(parts)
    for obj, (u, v, angle) in truth.items():
        if obj in known_misses:
            print(f"{obj:<14} ({u:5.0f}, {v:5.0f})   not detected: white on white paper "
                  "(known limit of threshold)")
            continue
        found = min(remaining, key=lambda p: math.dist(p.center, (u, v)), default=None)
        assert found is not None, f"{obj} not detected"
        centre_error = math.dist(found.center, (u, v))
        angle_error = (found.angle_deg - angle + 90) % 180 - 90  # 180 deg turns are the same part
        print(f"{obj:<14} ({u:5.0f}, {v:5.0f}) ({found.center[0]:7.1f}, {found.center[1]:7.1f}) "
              f"{centre_error:7.2f} {angle:9.1f} {found.angle_deg:10.1f} {angle_error:8.2f}")

        assert centre_error <= CENTRE_TOLERANCE_PX, f"{obj}: centre off by {centre_error:.1f} px"
        assert abs(angle_error) <= ANGLE_TOLERANCE_DEG, f"{obj}: angle off by {angle_error:.1f} deg"
        remaining.remove(found)

    assert not remaining, f"unexpected parts at {[p.center for p in remaining]}"
