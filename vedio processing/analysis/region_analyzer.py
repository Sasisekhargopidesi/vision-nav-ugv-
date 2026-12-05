"""Splits a frame into LEFT / CENTRE / RIGHT and draws the dividers."""
from __future__ import annotations

import cv2
import numpy as np

import config


def resize_frame(frame: np.ndarray) -> np.ndarray:
    """Return a resized COPY; the original frame is never modified."""
    return cv2.resize(frame, (config.PROCESS_WIDTH, config.PROCESS_HEIGHT))


def region_bounds(width: int) -> dict[str, tuple[int, int]]:
    """x-pixel range (start, end) for each region."""
    x1 = int(width * config.REGION_SPLITS[0])
    x2 = int(width * config.REGION_SPLITS[1])
    left, centre, right = config.REGION_NAMES
    return {left: (0, x1), centre: (x1, x2), right: (x2, width)}


def region_of_x(x: int, width: int) -> str:
    """Which region does a given x-coordinate fall in? (used by detection in Phase 3)"""
    for name, (start, end) in region_bounds(width).items():
        if start <= x < end:
            return name
    return config.REGION_NAMES[-1]


def draw_regions(frame: np.ndarray) -> None:
    """Draw vertical dividing lines and region names (in place)."""
    h, w = frame.shape[:2]
    for name, (start, end) in region_bounds(w).items():
        if start > 0:
            cv2.line(frame, (start, 0), (start, h), (255, 255, 0), 1)
        cv2.putText(frame, name, ((start + end) // 2 - 30, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2, cv2.LINE_AA)
