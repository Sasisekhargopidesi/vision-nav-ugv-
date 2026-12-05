"""Webcam-free tests for the decision engine and the announcer. Run from the project folder:
    .\\.venv\\Scripts\\python.exe -m unittest discover -s tests -t . -v

Region statuses are hand-made, so no camera, YOLO or OpenCV is involved.
"""
import unittest

import config
from analysis.obstacle_analyzer import BLOCKED, CAUTION, CLEAR, RegionStatus
from audio.announcer import Announcer, build_announcement
from decision.direction_engine import (FORWARD, LEFT, RIGHT, STOP, UNCERTAIN, DirectionEngine,
                                       _raw_decision)


def region(name, status=CLEAR, label="", conf=0.9, free=1.0) -> RegionStatus:
    if status != CLEAR and not label:
        label = "person"
    return RegionStatus(name, status, 0 if status == CLEAR else 1,
                        0.0 if status == CLEAR else conf, label if status != CLEAR else "", free)


def regions(l=CLEAR, c=CLEAR, r=CLEAR, conf=0.9, free_l=1.0, free_r=1.0, labels=("person", "person", "person")):
    return {
        "LEFT": region("LEFT", l, labels[0], conf, free_l),
        "CENTRE": region("CENTRE", c, labels[1], conf),
        "RIGHT": region("RIGHT", r, labels[2], conf, free_r),
    }


def raw(**kw):
    return _raw_decision(regions(**kw), True, "", None)


def settle(engine, regs, frames=10, start=0.0, step=0.1, ok=True, note=""):
    """Feed the same input for several frames; return the last decision."""
    d = None
    for i in range(frames):
        d = engine.update(regs, ok, note, now=start + i * step)
    return d


class RawRuleTests(unittest.TestCase):
    def test_no_objects_forward(self):
        r = raw()
        self.assertEqual(r.direction, FORWARD)

    def test_centre_clear_forward_even_if_sides_blocked(self):
        self.assertEqual(raw(l=BLOCKED, r=BLOCKED).direction, FORWARD)

    def test_centre_blocked_left_clear_goes_left(self):
        self.assertEqual(raw(l=CLEAR, c=BLOCKED, r=BLOCKED).direction, LEFT)

    def test_centre_blocked_right_clear_goes_right(self):
        self.assertEqual(raw(l=BLOCKED, c=BLOCKED, r=CLEAR).direction, RIGHT)

    def test_obstacles_on_both_sides_and_centre_stop(self):
        self.assertEqual(raw(l=BLOCKED, c=BLOCKED, r=BLOCKED).direction, STOP)

    def test_centre_blocked_sides_caution_stop(self):
        self.assertEqual(raw(l=CAUTION, c=BLOCKED, r=CAUTION).direction, STOP)

    def test_both_sides_clear_picks_side_with_more_space(self):
        self.assertEqual(raw(c=BLOCKED, free_l=0.9, free_r=0.5).direction, LEFT)
        self.assertEqual(raw(c=BLOCKED, free_l=0.4, free_r=0.9).direction, RIGHT)

    def test_both_sides_equal_uses_tie_preference(self):
        self.assertEqual(raw(c=BLOCKED).direction, config.DECISION_TIE_PREFERENCE)

    def test_centre_caution_steers_to_clear_side(self):
        self.assertEqual(raw(l=CLEAR, c=CAUTION, r=BLOCKED).direction, LEFT)

    def test_low_confidence_blocking_is_uncertain(self):
        r = raw(c=BLOCKED, conf=0.42)
        self.assertEqual(r.direction, UNCERTAIN)

    def test_low_confidence_all_blocked_is_uncertain_not_stop(self):
        self.assertEqual(raw(l=BLOCKED, c=BLOCKED, r=BLOCKED, conf=0.42).direction, UNCERTAIN)

    def test_bad_frame_is_uncertain(self):
        r = _raw_decision(regions(), False, "Camera image too dark", None)
        self.assertEqual(r.direction, UNCERTAIN)
        self.assertIn("too dark", r.reason)

    def test_forward_confidence_is_not_overstated(self):
        self.assertLess(raw().confidence, 0.9)


class SmoothingTests(unittest.TestCase):
    def test_starts_uncertain_then_settles_to_forward(self):
        e = DirectionEngine()
        first = e.update(regions(), now=0.0)
        self.assertEqual(first.direction, UNCERTAIN)
        self.assertEqual(settle(e, regions(), frames=10).direction, FORWARD)

    def test_single_frame_blip_does_not_change_decision(self):
        e = DirectionEngine()
        settle(e, regions(), frames=10)
        blip = e.update(regions(c=BLOCKED, l=CLEAR), now=5.0)  # one bad frame
        self.assertEqual(blip.direction, FORWARD)
        after = e.update(regions(), now=5.1)
        self.assertEqual(after.direction, FORWARD)

    def test_left_right_flicker_is_suppressed(self):
        e = DirectionEngine()
        settle(e, regions(), frames=10)
        seen = set()
        for i in range(20):  # centre stays blocked, the clear side alternates every frame
            regs = regions(l=CLEAR, c=BLOCKED, r=BLOCKED) if i % 2 == 0 else regions(l=BLOCKED, c=BLOCKED, r=CLEAR)
            seen.add(e.update(regs, now=10 + i * 0.1).direction)
        self.assertEqual(seen, {FORWARD})  # never committed to a side

    def test_persistent_obstacle_switches_after_stable_frames(self):
        e = DirectionEngine()
        settle(e, regions(), frames=10)
        regs = regions(l=CLEAR, c=BLOCKED, r=BLOCKED)
        directions = [e.update(regs, now=10 + i * 0.3).direction for i in range(config.DECISION_STABLE_FRAMES + 2)]
        self.assertEqual(directions[0], FORWARD)
        self.assertEqual(directions[-1], LEFT)

    def test_stop_is_reached_faster_than_other_changes(self):
        e = DirectionEngine()
        settle(e, regions(), frames=10)
        regs = regions(l=BLOCKED, c=BLOCKED, r=BLOCKED)
        d = None
        for i in range(config.DECISION_FAST_FRAMES):
            d = e.update(regs, now=10 + i * 0.05)
        self.assertEqual(d.direction, STOP)

    def test_min_hold_time_blocks_rapid_changes(self):
        e = DirectionEngine()
        settle(e, regions(), frames=10, step=0.5)       # becomes FORWARD around t=2.5
        changed_at = e._last_change
        regs = regions(l=CLEAR, c=BLOCKED, r=BLOCKED)
        # enough frames, but all within the hold time
        d = None
        for i in range(config.DECISION_STABLE_FRAMES + 3):
            d = e.update(regs, now=changed_at + 0.01 * (i + 1))
        self.assertEqual(d.direction, FORWARD)

    def test_reset_clears_state(self):
        e = DirectionEngine()
        settle(e, regions(), frames=10)
        e.reset()
        self.assertEqual(e.update(regions(), now=0.0).direction, UNCERTAIN)

    def test_output_dict_has_required_keys(self):
        d = settle(DirectionEngine(), regions(l=CLEAR, c=BLOCKED, r=CAUTION), frames=12).to_dict()
        self.assertEqual(set(d), {"recommended_direction", "reason", "left_status", "centre_status",
                                  "right_status", "confidence"})
        self.assertEqual((d["left_status"], d["centre_status"], d["right_status"]), (CLEAR, BLOCKED, CAUTION))


class AnnouncementTests(unittest.TestCase):
    def _decide(self, regs, frames=12):
        return settle(DirectionEngine(), regs, frames=frames, step=0.3)

    def test_blocked_ahead_take_side(self):
        regs = regions(l=CLEAR, c=BLOCKED, r=BLOCKED, labels=("", "person", "chair"))
        text = build_announcement(self._decide(regs), regs)
        self.assertIn("Blocked ahead by person", text)
        self.assertIn("Take left", text)

    def test_all_blocked_says_stop(self):
        regs = regions(l=BLOCKED, c=BLOCKED, r=BLOCKED)
        self.assertEqual(build_announcement(self._decide(regs), regs), "Stop. All three directions are blocked.")

    def test_stop_without_any_blocked_region_still_names_obstacles(self):
        # centre BLOCKED, both sides only CAUTION -> STOP; sentence must not have an empty gap
        regs = regions(l=CAUTION, c=BLOCKED, r=CAUTION, labels=("chair", "person", "bottle"))
        text = build_announcement(self._decide(regs), regs)
        self.assertEqual(text, "Stop. Obstacles ahead by person and on the left by chair and on the right by bottle. No clear side.")
        regs2 = regions(l=CAUTION, c=CAUTION, r=CAUTION)
        text2 = build_announcement(self._decide(regs2), regs2)
        self.assertNotIn("Blocked .", text2)
        self.assertIn("Obstacles ahead by person", text2)

    def test_clear_path(self):
        regs = regions()
        self.assertEqual(build_announcement(self._decide(regs), regs), "Path is clear. Go forward.")

    def test_forward_with_blocked_left_mentions_it(self):
        regs = regions(l=BLOCKED, labels=("chair", "", ""))
        text = build_announcement(self._decide(regs), regs)
        self.assertIn("Blocked on the left by chair", text)
        self.assertIn("ahead is clear", text)

    def test_startup_is_silent(self):
        regs = regions()
        d = DirectionEngine().update(regs, now=0.0)
        self.assertIsNone(build_announcement(d, regs))

    def test_dark_camera_announces_unclear_view(self):
        regs = regions()
        e = DirectionEngine()
        d = settle(e, regs, frames=5, ok=False, note="Camera image too dark")
        self.assertEqual(build_announcement(d, regs), "Camera view is unclear. Stop.")


class AnnouncerRateLimitTests(unittest.TestCase):
    def setUp(self):
        self.a = Announcer()
        self.clear = regions()
        self.clear_dec = settle(DirectionEngine(), self.clear, frames=12, step=0.3)
        self.stop_regs = regions(l=BLOCKED, c=BLOCKED, r=BLOCKED)
        self.stop_dec = settle(DirectionEngine(), self.stop_regs, frames=12, step=0.3)

    def test_speaks_once_then_stays_quiet_for_forward(self):
        self.assertIsNotNone(self.a.update(self.clear_dec, self.clear, now=0))
        for t in (1, 5, 20, 100):
            self.assertIsNone(self.a.update(self.clear_dec, self.clear, now=t))  # FORWARD never repeats

    def test_stop_repeats_periodically(self):
        self.assertIsNotNone(self.a.update(self.stop_dec, self.stop_regs, now=0))
        self.assertIsNone(self.a.update(self.stop_dec, self.stop_regs, now=3))
        self.assertIsNotNone(self.a.update(self.stop_dec, self.stop_regs, now=config.SPEECH_REPEAT_SECONDS + 0.1))

    def test_different_message_too_soon_is_deferred_but_stop_is_immediate(self):
        self.a.update(self.clear_dec, self.clear, now=0)
        # STOP interrupts at once, even inside the minimum interval
        self.assertIsNotNone(self.a.update(self.stop_dec, self.stop_regs, now=0.5))
        # but a non-urgent change right after is held back
        self.assertIsNone(self.a.update(self.clear_dec, self.clear, now=1.0))
        self.assertIsNotNone(self.a.update(self.clear_dec, self.clear, now=0.5 + config.SPEECH_MIN_INTERVAL))


if __name__ == "__main__":
    unittest.main()
