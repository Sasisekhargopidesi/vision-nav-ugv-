"""Direction decision engine. Independent of the camera, OpenCV and YOLO: it only consumes
per-region statuses, so it can be unit-tested with hand-made inputs (see tests/).

Two stages:
  1. _raw_decision()  - rules applied to ONE frame (can flicker).
  2. DirectionEngine.update() - temporal smoothing: a new direction must win several frames in a
     row (and respect a minimum hold time) before it is reported. Switching to STOP/UNCERTAIN is
     deliberately faster than switching away from it.

ADVISORY ONLY. A single webcam cannot measure distance or see many hazards, so this output must
never drive a vehicle by itself.
"""
from __future__ import annotations

import time
from dataclasses import dataclass

import config
from analysis.obstacle_analyzer import BLOCKED, CAUTION, CLEAR, RegionStatus

FORWARD = "FORWARD"
LEFT = "LEFT"
RIGHT = "RIGHT"
STOP = "STOP"
UNCERTAIN = "UNCERTAIN"
_FAST_DIRECTIONS = (STOP, UNCERTAIN)  # reached quickly, left slowly


@dataclass(frozen=True)
class DirectionDecision:
    direction: str            # FORWARD / LEFT / RIGHT / STOP / UNCERTAIN
    reason: str
    left_status: str
    centre_status: str
    right_status: str
    confidence: float         # strength of the evidence behind the decision (0..1), not a safety guarantee

    def to_dict(self) -> dict:
        return {
            "recommended_direction": self.direction,
            "reason": self.reason,
            "left_status": self.left_status,
            "centre_status": self.centre_status,
            "right_status": self.right_status,
            "confidence": round(self.confidence, 2),
        }


@dataclass(frozen=True)
class _Raw:
    direction: str
    reason: str
    confidence: float


def _describe(regions: dict[str, RegionStatus], level: str) -> str:
    """'centre (person), left (chair)' for every region at the given status level."""
    parts = []
    for name in ("CENTRE", "LEFT", "RIGHT"):
        r = regions[name]
        if r.status == level:
            parts.append(f"{name.lower()} ({r.closest_label})" if r.closest_label else name.lower())
    return ", ".join(parts)


def _weakest_confidence(regions: list[RegionStatus]) -> float:
    """Weakest-link confidence over the regions the decision rests on (1.0 if none)."""
    confs = [r.max_confidence for r in regions if r.status != CLEAR]
    return min(confs) if confs else 1.0


def _raw_decision(
    regions: dict[str, RegionStatus],
    frame_ok: bool,
    frame_note: str,
    previous_side: str | None,
) -> _Raw:
    if not frame_ok:
        return _Raw(UNCERTAIN, f"{frame_note} - not enough visual evidence", 0.0)

    left, centre, right = regions["LEFT"], regions["CENTRE"], regions["RIGHT"]

    # Rule 1: everything blocked -> STOP
    if all(r.status == BLOCKED for r in (left, centre, right)):
        conf = _weakest_confidence([left, centre, right])
        return _guard(_Raw(STOP, "All three regions are blocked", conf))

    # Does the centre need to be avoided?
    avoid = centre.status == BLOCKED or (centre.status == CAUTION and config.DECISION_AVOID_CAUTION_AHEAD)

    # Rule 2: centre clear (or tolerated caution) -> FORWARD
    if not avoid:
        if centre.status == CAUTION:
            return _Raw(FORWARD, f"Caution ahead ({centre.closest_label})", _weakest_confidence([centre]))
        others = _describe(regions, BLOCKED) or _describe(regions, CAUTION)
        if others:
            return _Raw(FORWARD, f"Centre is clear (obstacle at {others})", config.DECISION_CLEAR_CONFIDENCE)
        return _Raw(FORWARD, "No recognised obstacles ahead", config.DECISION_CLEAR_CONFIDENCE)

    # Centre must be avoided. Which sides are clear?
    why = f"Obstacle ahead ({centre.closest_label})"
    clear_sides = [r for r in (left, right) if r.status == CLEAR]
    if len(clear_sides) == 2:
        # Rule 5: both sides clear -> the side with more visual space (with a margin to avoid dithering)
        diff = left.free_fraction - right.free_fraction
        if abs(diff) >= config.DECISION_SPACE_MARGIN:
            side = LEFT if diff > 0 else RIGHT
        else:
            side = previous_side or config.DECISION_TIE_PREFERENCE
    elif len(clear_sides) == 1:
        # Rules 3 and 4
        side = LEFT if clear_sides[0] is left else RIGHT
    else:
        return _guard(_Raw(STOP, f"{why}; no clear side", _weakest_confidence([left, centre, right])))

    return _guard(_Raw(side, f"{why}; {side.lower()} is clear", _weakest_confidence([centre])))


def _guard(raw: _Raw) -> _Raw:
    """Rules 6/7: do not act aggressively on weak evidence."""
    if raw.confidence < config.DECISION_MIN_CONFIDENCE:
        return _Raw(UNCERTAIN, f"Low detection confidence ({raw.confidence:.2f}): {raw.reason}", raw.confidence)
    return raw


class DirectionEngine:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._stable = UNCERTAIN
        self._stable_reason = "Gathering evidence"
        self._stable_conf = 0.0
        self._candidate = UNCERTAIN
        self._candidate_frames = 0
        self._last_change = float("-inf")
        self._last_side: str | None = None  # last LEFT/RIGHT we chose (tie-break, avoids dithering)

    def update(
        self,
        regions: dict[str, RegionStatus],
        frame_ok: bool = True,
        frame_note: str = "",
        now: float | None = None,
    ) -> DirectionDecision:
        now = time.monotonic() if now is None else now
        raw = _raw_decision(regions, frame_ok, frame_note, self._last_side)

        # Count how many frames in a row the same raw direction has won.
        if raw.direction == self._candidate:
            self._candidate_frames += 1
        else:
            self._candidate, self._candidate_frames = raw.direction, 1

        if raw.direction == self._stable:
            # Agreement: refresh the live reason/confidence.
            self._stable_reason, self._stable_conf = raw.reason, raw.confidence
        else:
            fast = raw.direction in _FAST_DIRECTIONS
            need = config.DECISION_FAST_FRAMES if fast else config.DECISION_STABLE_FRAMES
            held = fast or (now - self._last_change) >= config.DECISION_MIN_HOLD_SECONDS
            if self._candidate_frames >= need and held:
                self._stable, self._stable_reason, self._stable_conf = raw.direction, raw.reason, raw.confidence
                self._last_change = now
                if raw.direction in (LEFT, RIGHT):
                    self._last_side = raw.direction

        reason = self._stable_reason
        if raw.direction != self._stable:
            reason += f"  [confirming {raw.direction}...]"
        return DirectionDecision(
            direction=self._stable,
            reason=reason,
            left_status=regions["LEFT"].status,
            centre_status=regions["CENTRE"].status,
            right_status=regions["RIGHT"].status,
            confidence=self._stable_conf,
        )
