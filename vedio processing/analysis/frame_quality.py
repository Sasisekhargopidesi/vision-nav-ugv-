"""Cheap check that the camera image is usable at all (not black, blown out, or covered)."""
from __future__ import annotations

import numpy as np

import config


def check_frame_quality(frame: np.ndarray) -> tuple[bool, str]:
    """Return (ok, note). When not ok, the decision engine must not trust the detections."""
    mean = float(frame.mean())
    if mean < config.FRAME_MIN_BRIGHTNESS:
        return False, "Camera image too dark"
    if mean > config.FRAME_MAX_BRIGHTNESS:
        return False, "Camera image overexposed"
    if float(frame.std()) < config.FRAME_MIN_CONTRAST:
        return False, "Camera image has no detail (covered or blank)"
    return True, ""
