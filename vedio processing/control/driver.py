"""Supervisor between the autopilot and the ESP32 link: owns arming, driving, stopping and the time limit.

Safety design (the ESP32 firmware is the real safety layer; this is the laptop's part):
  * DRY RUN (live=False): never sends ARM or a drive command. It only computes and shows what it WOULD send.
  * The car is armed only by an explicit request_arm(), and only while telemetry is fresh, the firmware is
    DISARMED, the gyro is calibrated and the rail is sensed.
  * Arming does not start driving. Driving starts only with request_go() and ends with request_pause().
  * Every drive command is valid for 400 ms and is re-sent every tick; if the laptop freezes, the camera
    hangs or the cable is pulled, the car stops by itself (ESP32 watchdog 0.5 s).
  * No fresh telemetry, a FAULT, an ESP32 reboot or a disarm = we stop driving immediately.
  * A driving session ends by itself after max_drive_s and the car is disarmed.
  * emergency() sends STOP and DISARM (twice) and always works, even in dry run.
"""
from __future__ import annotations

import time
from typing import Callable, Optional

from control import protocol as p
from control.autopilot import Autopilot, Plan, Ultrasonic

DISARMED, ARMING, ARMED, DRIVING, FAULT = "DISARMED", "ARMING", "ARMED", "DRIVING", "FAULT"
DRIVE_TTL_MS = 400


class Driver:
    def __init__(self, link, autopilot: Autopilot, *, live: bool, max_drive_s: float = 20.0,
                 clock: Callable[[], float] = time.monotonic, min_send_interval: float = 0.05,
                 tel_max_age: float = 0.5, arm_timeout: float = 2.0) -> None:
        self.link, self.autopilot, self.live = link, autopilot, live
        self.max_drive_s, self._clock = max_drive_s, clock
        self.min_send_interval, self.tel_max_age, self.arm_timeout = min_send_interval, tel_max_age, arm_timeout
        self.mode = DISARMED
        self.message = "Disarmed." if live else "DRY RUN: nothing will be sent to the car."
        self.plan: Optional[Plan] = None
        self.tel: Optional[p.Telemetry] = None
        self.us: Optional[Ultrasonic] = None
        self.last_sent = "nothing"
        self._epoch = link.epoch
        self._arm_at = 0.0
        self._drive_start = 0.0
        self._last_send = float("-inf")
        self._ignore_armed_until = float("-inf")     # telemetry just after our own DISARM can still say "armed"

    # ------------------------------------------------------------------ requests from the operator
    def request_arm(self) -> None:
        if not self.live:
            self.message = "DRY RUN: not arming. Start with --live (or --sim) to arm."
            return
        if self.mode in (ARMING, ARMED, DRIVING):
            self.message = "Already armed."
            return
        t = self._fresh_tel()
        if t is None:
            self.message = "Cannot arm: no fresh telemetry from the ESP32."
        elif t.state == "FAULT":
            self.message = "Cannot arm: the ESP32 is in FAULT. Press SPACE to disarm and reset it first."
        elif t.state != "DISARMED":
            self.mode, self.message = ARMED, "The ESP32 was already armed."
        elif t.veto & p.VETO_GYRO:
            self.message = "Cannot arm: gyro not ready (keep the car still for about 1 s after power-up)."
        elif t.veto & p.VETO_ESTOP:
            self.message = "Cannot arm: 5 V rail not sensed (battery chain off or e-stop pressed)."
        elif self.link.arm():
            self.mode, self._arm_at, self.message = ARMING, self._clock(), "Arm sent; waiting for the ESP32 to confirm."
        else:
            self.message = "Arm not sent: link is down."

    def request_go(self) -> None:
        if not self.live:
            self.message = "DRY RUN: not driving. Start with --live (or --sim)."
        elif self.mode == DRIVING:
            self.request_pause()
        elif self.mode != ARMED:
            self.message = "Arm first (key A), wait for ARMED, then press G."
        else:
            self.mode, self._drive_start = DRIVING, self._clock()
            self.autopilot.reset()
            self.message = f"DRIVING (auto-stops after {self.max_drive_s:.0f} s). SPACE = emergency stop."

    def request_pause(self) -> None:
        if self.mode == DRIVING:
            self.link.stop()
            self.mode, self.message = ARMED, "Paused: car stopped, still armed."
            self.autopilot.reset()

    def emergency(self, why: str = "EMERGENCY STOP: stop + disarm sent.") -> None:
        for _ in range(2):
            self.link.stop()
            self.link.disarm()
        self.mode, self.message, self.last_sent = DISARMED, why, "S + DISARM"
        self._ignore_armed_until = self._clock() + 0.5
        self.autopilot.reset()

    # ------------------------------------------------------------------ one tick (call once per camera frame)
    def _fresh_tel(self) -> Optional[p.Telemetry]:
        got = self.link.latest_telemetry()
        return got[0] if got is not None and got[1] <= self.tel_max_age else None

    def tick(self, camera_direction: Optional[str]) -> None:
        now = self._clock()
        if self.link.epoch != self._epoch:                       # the ESP32 (re)connected = it rebooted = disarmed
            self._epoch = self.link.epoch
            self.mode, self.message = DISARMED, "ESP32 (re)connected: disarmed. Arm again if wanted."
            self.autopilot.reset()
        t = self._fresh_tel()
        self.tel, self.us = t, None
        if t is None:
            if self.mode in (ARMING, ARMED, DRIVING, FAULT):
                self.mode, self.message = DISARMED, "No telemetry: the car stops by itself within 0.5 s."
            self.plan = self.autopilot.step(camera_direction, None, None, now)
            self.last_sent = "nothing (no telemetry)"
            return
        self.us = Ultrasonic(t.front, t.left, t.right, t.back, t.veto)

        if t.state == "FAULT":
            if self.mode != FAULT:
                self.link.stop()
                self.message = "ESP32 FAULT (latched). Press SPACE to disarm and reset it."
            self.mode = FAULT
        elif t.state == "DISARMED":
            if self.mode in (ARMED, DRIVING):
                self.message = "The ESP32 disarmed itself (e-stop, rail lost or a fault)."
            if self.mode == ARMING and now - self._arm_at > self.arm_timeout:
                self.message = "The ESP32 did not arm (PCA9685 not found, or gyro/rail not ready)."
                self.mode = DISARMED
            elif self.mode != ARMING:
                self.mode = DISARMED
        elif self.mode in (DISARMED, ARMING, FAULT) and now >= self._ignore_armed_until:
            self.mode = ARMED
            self.message = "ESP32 is armed. Press G to start driving."

        self.plan = self.autopilot.step(camera_direction, self.us, t.yaw / 10.0, now)
        if self.mode == DRIVING:
            if now - self._drive_start > self.max_drive_s:
                self.emergency(f"Time limit of {self.max_drive_s:.0f} s reached: stopped and disarmed.")
            else:
                self._send(self.plan, now)
        elif not self.live:
            pl = self.plan
            self.last_sent = f"DRY RUN would send: {'D %.0f deg GO' % pl.heading_deg if pl.go else 'S (stop)'}"
        else:
            self.last_sent = "nothing (not driving)"

    def _send(self, plan: Plan, now: float) -> None:
        if now - self._last_send < self.min_send_interval:
            return
        self._last_send = now
        if plan.go:
            ok = self.link.drive_deg(plan.heading_deg, True, DRIVE_TTL_MS)
            self.last_sent = f"D heading {plan.heading_deg:.0f} deg GO" + ("" if ok else " (NOT SENT: link down)")
        else:
            ok = self.link.stop()
            self.last_sent = "S stop" + ("" if ok else " (NOT SENT: link down)")
