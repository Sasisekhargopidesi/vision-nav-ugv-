"""Fuses the camera's direction advice with the ultrasonic readings into ONE drive plan.

Pure logic: no serial port, no camera, no clock of its own. That makes it testable with hand-made inputs.

The camera is advice (a webcam cannot measure distance). The ultrasonic sensors are the measured truth about
what is close. The ESP32 firmware additionally has its own hard vetoes, so this module is the second layer,
not the only one.

Rules, in priority order (a STOP wins over everything below it):
  1. no sensor data, or the camera says STOP / UNCERTAIN           -> STOP
  2. the firmware reports a veto for front / hall / rail / gyro     -> STOP
  3. front ultrasonic unknown (-1) or closer than FRONT_HARD_CM     -> STOP  (the car cannot turn on the spot)
  4. camera FORWARD but front closer than FRONT_AVOID_CM            -> steer to the side that has more room
  5. camera LEFT / RIGHT but that side is closer than SIDE_MIN_CM   -> STOP (never steer into a measured obstacle)
  6. otherwise                                                      -> do what the camera says
The car never reverses by itself.

Headings are in the ESP32 yaw frame (degrees, clockwise positive, zero at power-up).
  FORWARD  hold the heading the car had when it started going straight (so a drifting car is steered back)
  LEFT     target = current yaw - TURN_STEP_DEG   (re-aimed every tick, so the car keeps turning until the advice changes)
  RIGHT    target = current yaw + TURN_STEP_DEG
All distances and angles below are ASSUMED starting values, not measured on this car.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import config
from control import protocol as p
from decision.direction_engine import FORWARD, LEFT, RIGHT, STOP, UNCERTAIN


@dataclass(frozen=True)
class AutopilotParams:
    front_avoid_cm: int = 180      # ultrasonic: something this close ahead starts an avoidance turn
    front_hard_cm: int = 110       # ultrasonic: closer than this = stop (the firmware's own veto is at 100)
    side_min_cm: int = 40          # ultrasonic: a side with less room than this may not be steered into
    turn_step_deg: float = 30.0    # how far ahead of the car's current heading the turn target is placed
    side_hold_s: float = 1.0       # once an ultrasonic-chosen side is picked, keep it this long (no dithering)
    side_tie_cm: int = 20          # sides within this many cm count as equal


@dataclass(frozen=True)
class Ultrasonic:
    front: int      # cm, -1 = no reading
    left: int
    right: int
    back: int
    veto: int       # the firmware's veto bit mask (protocol.VETO_*)


@dataclass(frozen=True)
class Plan:
    go: bool
    heading_deg: float    # target yaw (only meaningful when go is True)
    action: str           # STOP / FORWARD / LEFT / RIGHT
    reason: str


_BLOCKING_VETOES = ((p.VETO_FRONT, "front"), (p.VETO_HALL, "hall sensor"), (p.VETO_ESTOP, "rail / e-stop"),
                    (p.VETO_GYRO, "gyro"))


class Autopilot:
    def __init__(self, params: Optional[AutopilotParams] = None) -> None:
        self.prm = params or AutopilotParams()
        self.reset()

    def reset(self) -> None:
        self._mode: Optional[str] = None
        self._hold: Optional[float] = None
        self._side: Optional[str] = None
        self._side_until = float("-inf")
        self._last_side: Optional[str] = None

    def _stop(self, why: str) -> Plan:
        self._mode = None
        self._hold = None
        return Plan(False, 0.0, STOP, why)

    def _pick_side(self, us: Ultrasonic, left_ok: bool, right_ok: bool, now: float) -> Optional[str]:
        if self._side is not None and now < self._side_until:
            if (self._side == LEFT and left_ok) or (self._side == RIGHT and right_ok):
                return self._side
        if left_ok and right_ok:
            diff = us.left - us.right
            if abs(diff) <= self.prm.side_tie_cm:
                side = self._last_side or config.DECISION_TIE_PREFERENCE
            else:
                side = LEFT if diff > 0 else RIGHT
        elif left_ok:
            side = LEFT
        elif right_ok:
            side = RIGHT
        else:
            return None
        self._side, self._side_until, self._last_side = side, now + self.prm.side_hold_s, side
        return side

    def step(self, camera: Optional[str], us: Optional[Ultrasonic], yaw_deg: Optional[float], now: float) -> Plan:
        prm = self.prm
        if us is None or yaw_deg is None:
            return self._stop("no sensor data from the ESP32")
        if camera in (None, STOP, UNCERTAIN):
            return self._stop(f"camera says {camera or 'nothing'}")
        for bit, name in _BLOCKING_VETOES:
            if us.veto & bit:
                return self._stop(f"firmware veto: {name}")
        if us.front < 0:
            return self._stop("front ultrasonic has no reading")
        if us.front < prm.front_hard_cm:
            return self._stop(f"front ultrasonic: {us.front} cm is too close")

        left_ok = us.left >= prm.side_min_cm and not (us.veto & p.VETO_LEFT)
        right_ok = us.right >= prm.side_min_cm and not (us.veto & p.VETO_RIGHT)

        want, why = camera, f"camera: {camera}"
        if camera == FORWARD and us.front < prm.front_avoid_cm:
            side = self._pick_side(us, left_ok, right_ok, now)
            if side is None:
                return self._stop(f"obstacle {us.front} cm ahead and both sides blocked (L {us.left}, R {us.right} cm)")
            want, why = side, f"ultrasonic: obstacle {us.front} cm ahead, steering {side.lower()} (L {us.left}, R {us.right} cm)"
        elif camera == LEFT and not left_ok:
            return self._stop(f"camera says LEFT but the left side has only {us.left} cm")
        elif camera == RIGHT and not right_ok:
            return self._stop(f"camera says RIGHT but the right side has only {us.right} cm")

        if want == FORWARD:
            if self._mode != FORWARD or self._hold is None:
                self._hold = yaw_deg
            self._mode = FORWARD
            return Plan(True, self._hold, FORWARD, why)
        self._hold = None
        self._mode = want
        step = -prm.turn_step_deg if want == LEFT else prm.turn_step_deg
        return Plan(True, yaw_deg + step, want, why)
