"""Drawing helpers. This module only draws; it never makes decisions."""
from __future__ import annotations

import textwrap

import cv2
import numpy as np

from analysis.obstacle_analyzer import BLOCKED, CAUTION, CLEAR, AnalysisResult, AnalyzedObject
from analysis.region_analyzer import region_bounds
from decision.direction_engine import DirectionDecision

_OBSTACLE_COLOR = (0, 140, 255)  # BGR orange: detected AND counts as an obstacle
_IGNORED_COLOR = (170, 170, 170)  # grey: detected but not treated as an obstacle
STATUS_COLORS = {CLEAR: (60, 180, 60), CAUTION: (0, 200, 255), BLOCKED: (50, 50, 230)}  # BGR


def draw_objects(frame: np.ndarray, objects: list[AnalyzedObject]) -> None:
    """Draw a box and 'label conf% [REGION]' for each object (in place). Obstacles are orange."""
    for o in objects:
        d = o.detection
        color = _OBSTACLE_COLOR if o.is_obstacle else _IGNORED_COLOR
        cv2.rectangle(frame, (d.x1, d.y1), (d.x2, d.y2), color, 2)
        text = f"{d.label} {d.confidence * 100:.0f}% [{d.region}]"
        (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        top = max(d.y1 - th - base - 4, 0)
        cv2.rectangle(frame, (d.x1, top), (d.x1 + tw + 6, top + th + base + 4), color, -1)
        cv2.putText(frame, text, (d.x1 + 3, top + th + 2), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 0), 1, cv2.LINE_AA)


_DIRECTION_COLORS = {
    "FORWARD": (60, 180, 60), "LEFT": (230, 160, 40), "RIGHT": (230, 160, 40),
    "STOP": (50, 50, 230), "UNCERTAIN": (0, 140, 255),
}  # BGR


def draw_decision(frame: np.ndarray, decision: DirectionDecision) -> None:
    """Banner (top right) with the recommended direction, confidence and the reason (in place)."""
    h, w = frame.shape[:2]
    x0, y0, x1 = 270, 4, w - 4
    color = _DIRECTION_COLORS.get(decision.direction, (120, 120, 120))
    lines = textwrap.wrap(decision.reason, width=44)[:3]
    y1 = y0 + 44 + 18 * len(lines)
    cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 0, 0), -1)
    cv2.rectangle(frame, (x0, y0), (x1, y0 + 36), color, -1)
    cv2.putText(frame, f"{decision.direction}   conf {decision.confidence:.2f}", (x0 + 8, y0 + 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2, cv2.LINE_AA)
    for i, line in enumerate(lines):
        cv2.putText(frame, line, (x0 + 8, y0 + 56 + i * 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (255, 255, 255), 1, cv2.LINE_AA)


def draw_region_status(frame: np.ndarray, result: AnalysisResult) -> None:
    """Colour band per region showing CLEAR / CAUTION / BLOCKED and the obstacle that caused it (in place)."""
    h, w = frame.shape[:2]
    y0, y1 = h - 62, h - 34  # sits just above the LEFT/CENTRE/RIGHT labels
    overlay = frame.copy()
    for name, (start, end) in region_bounds(w).items():
        status = result.regions[name]
        cv2.rectangle(overlay, (start + 2, y0), (end - 2, y1), STATUS_COLORS[status.status], -1)
    cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, dst=frame)  # semi-transparent bands
    for name, (start, end) in region_bounds(w).items():
        status = result.regions[name]
        # e.g. "BLOCKED person"; just "CLEAR" when nothing relevant is in the region
        text = f"{status.status} {status.closest_label}".strip()
        (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.putText(frame, text, ((start + end - tw) // 2, y1 - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (255, 255, 255), 1, cv2.LINE_AA)
