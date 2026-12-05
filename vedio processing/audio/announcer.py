"""Decides WHAT to say and WHEN. Pure logic (no audio, no threads) so it can be unit-tested."""
from __future__ import annotations

import time

import config
from analysis.obstacle_analyzer import BLOCKED, CAUTION, RegionStatus
from decision.direction_engine import FORWARD, LEFT, RIGHT, STOP, UNCERTAIN, DirectionDecision

_SPOKEN_NAME = {"LEFT": "on the left", "CENTRE": "ahead", "RIGHT": "on the right"}


def _blocked_phrase(regions: dict[str, RegionStatus], names: tuple[str, ...],
                    levels: tuple[str, ...] = (BLOCKED,)) -> str:
    """'ahead by person and on the left by chair' for the regions among `names` at the given levels."""
    parts = []
    for name in names:
        r = regions[name]
        if r.status in levels:
            parts.append(f"{_SPOKEN_NAME[name]} by {r.closest_label}" if r.closest_label else _SPOKEN_NAME[name])
    return " and ".join(parts)


def build_announcement(decision: DirectionDecision, regions: dict[str, RegionStatus]) -> str | None:
    """Short sentence for the current decision, or None when nothing should be said."""
    d = decision.direction
    centre = regions["CENTRE"]

    if d == UNCERTAIN:
        if "Camera image" in decision.reason:
            return "Camera view is unclear. Stop."
        if "Gathering evidence" in decision.reason:
            return None  # start-up: say nothing
        return "Not sure. Slow down."

    if d == STOP:
        if all(r.status == BLOCKED for r in regions.values()):
            return "Stop. All three directions are blocked."
        # Also name CAUTION regions: STOP can happen with no region fully BLOCKED (e.g. all CAUTION).
        phrase = _blocked_phrase(regions, ("CENTRE", "LEFT", "RIGHT"), levels=(BLOCKED, CAUTION))
        return f"Stop. Obstacles {phrase}. No clear side."

    if d in (LEFT, RIGHT):
        side = d.lower()
        if centre.status == BLOCKED:
            return f"Blocked ahead by {centre.closest_label}. Take {side}. It is clear."
        return f"Obstacle ahead, {centre.closest_label}. Take {side}. It is clear."

    # FORWARD
    side_block = _blocked_phrase(regions, ("LEFT", "RIGHT"))
    if centre.status == CAUTION:
        return f"Caution ahead, {centre.closest_label}. Go slowly."
    if side_block:
        return f"Blocked {side_block}. Path ahead is clear."
    return "Path is clear. Go forward."


class Announcer:
    """Rate-limits announcements: speak on change, repeat warnings now and then, never spam."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._last_text: str | None = None
        self._last_time = float("-inf")

    def update(self, decision: DirectionDecision, regions: dict[str, RegionStatus],
               now: float | None = None) -> str | None:
        now = time.monotonic() if now is None else now
        text = build_announcement(decision, regions)
        if text is None:
            return None

        elapsed = now - self._last_time
        if text != self._last_text:
            # STOP is urgent and bypasses the minimum interval.
            if decision.direction == STOP or elapsed >= config.SPEECH_MIN_INTERVAL:
                return self._speak(text, now)
            return None  # too soon; the next frame will try again

        # Unchanged message: repeat warnings periodically, but never repeat "path is clear".
        if (decision.direction != FORWARD and config.SPEECH_REPEAT_SECONDS > 0
                and elapsed >= config.SPEECH_REPEAT_SECONDS):
            return self._speak(text, now)
        return None

    def _speak(self, text: str, now: float) -> str:
        self._last_text, self._last_time = text, now
        return text
