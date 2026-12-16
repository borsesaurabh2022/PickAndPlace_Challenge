# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""Detection accuracy on synthetic images with known parts, for both methods.

Run with `pytest -s` to also see the accuracy table of every case.
"""

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from pickplace_perception.detection import detect_parts, DetectorConfig

DATA = Path(__file__).parents[1] / "data"  # the package's images
CENTRE_TOLERANCE_PX = 3.0
ANGLE_TOLERANCE_DEG = 1.0

# (u, v, angle) of each object as it was rendered
SCENES = {
    # 640 x 480, plain paper with uneven light and noise
    "four_objects": {
        "black domino": (170, 140, 30),
        "yellow eraser": (460, 125, -60),
        "blue matchbox": (200, 350, 0),
        "red eraser": (470, 345, 85),
    },
    # 2016 x 1512 with shadows, pips, a printed label and JPEG noise
    "six_objects": {
        "white domino": (380, 360, 20),
        "red domino": (1010, 330, -35),
        "black domino": (1640, 380, 70),
        "matchbox": (420, 1080, 10),
        "pink eraser": (1040, 1110, -60),
        "white eraser": (1620, 1100, 45),
    },
}

# White parts on white paper do not stand out in colour or brightness: a known limit of the
# threshold method. The edge method finds them through their outline.
MISSED_BY_THRESHOLD = {"white domino", "white eraser"}


@pytest.mark.parametrize("method", ["threshold", "edges"])
@pytest.mark.parametrize("scene", SCENES.keys())
def test_detection_accuracy(scene, method):
    image = cv2.imread(str(DATA / f"{scene}.jpg"))
    truth = SCENES[scene]
    known_misses = [obj for obj in truth if method == "threshold" and obj in MISSED_BY_THRESHOLD]

    parts = detect_parts(image, DetectorConfig(method=method))

    print(f"\n{scene} / {method}: {len(parts)} found / {len(truth)} expected")
    remaining = list(parts)
    for obj, (u, v, angle) in truth.items():
        if obj in known_misses:
            print(f"{obj:<14} not detected: white on white paper (known limit of threshold)")
            continue
        found = min(remaining, key=lambda p: math.dist((p.u, p.v), (u, v)), default=None)
        assert found is not None, f"{obj} not detected"
        centre_error = math.dist((found.u, found.v), (u, v))
        angle_error = (found.angle_deg - angle + 90) % 180 - 90  # half turns are the same part
        print(f"{obj:<14} centre error {centre_error:5.2f} px   angle error {angle_error:5.2f} deg")

        assert centre_error <= CENTRE_TOLERANCE_PX, f"{obj}: centre off by {centre_error:.1f} px"
        assert abs(angle_error) <= ANGLE_TOLERANCE_DEG, f"{obj}: angle off by {angle_error:.1f} deg"
        remaining.remove(found)

    assert not remaining, f"unexpected parts at {[(p.u, p.v) for p in remaining]}"


@pytest.mark.parametrize("method", ["threshold", "edges"])
def test_round_part(method):
    """A disc is found with angle 0; two parts touching in an L-shape are not taken for one part."""
    image = np.full((480, 640, 3), 235, np.uint8)
    cv2.circle(image, (200, 240), 50, (40, 40, 160), cv2.FILLED, cv2.LINE_AA)
    cv2.rectangle(image, (400, 160), (500, 200), (30, 30, 30), cv2.FILLED)
    cv2.rectangle(image, (400, 200), (440, 300), (30, 30, 30), cv2.FILLED)

    parts = detect_parts(image, DetectorConfig(method=method))

    assert len(parts) == 1
    assert math.dist((parts[0].u, parts[0].v), (200, 240)) <= CENTRE_TOLERANCE_PX
    assert parts[0].angle_deg == 0.0
