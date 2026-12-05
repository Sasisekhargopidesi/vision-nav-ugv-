"""A fake car for testing the whole flow on the desk (camera -> decision -> ultrasonic fusion -> commands -> buttons).

It plugs the Python firmware model (control/firmware_model.py, the specification the real ESP32 sketch follows)
into an in-memory USB cable, and adds a crude car:
  * forward button  -> the car moves at SPEED_MM_S and the Hall sensor counts pulses
  * left / right    -> yaw changes at STEER_DPS, but only while a drive button is down (a car cannot pivot)
  * obstacles       -> you place them by hand (toggle()); the ultrasonic readings follow
All numbers are made up. It tests the LOGIC of the flow, not the real car's behaviour.
It never touches a serial port.
"""
from __future__ import annotations

import time
from typing import Callable, Optional

from control.esp32_link import Esp32Link
from control.firmware_model import (NO_BUTTONS, Buttons, FirmwareDevice, FirmwareModel, FwParams, HalInputs)
from control.heading_controller import DeadbandHeadingController
from control.transport import VirtualUsb

SPEED_MM_S = 400.0
STEER_DPS = 25.0
MM_PER_PULSE = 104.7
FREE_CM = 250                      # what an ultrasonic sensor reads with nothing near it
SIDES = ("front", "left", "right", "back")
CLEARS_AFTER_DEG = 25.0            # a front obstacle disappears once the car has turned this far (it went around it)


class SimCar:
    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self.usb = VirtualUsb()
        self.model = FirmwareModel(FwParams(), DeadbandHeadingController())
        self.device = FirmwareDevice(self.model, self.usb)
        self.obstacle: dict[str, Optional[int]] = {s: None for s in SIDES}
        self._front_yaw: Optional[float] = None
        self._start = clock()
        self._ms = 0
        self._ticks = 0
        self._true_yaw = 0.0
        self._dist_mm = 0.0
        self.buttons: Buttons = NO_BUTTONS     # what the servos are pressing right now

    def link(self, **kw) -> Esp32Link:
        return Esp32Link(self.usb.connect, clock=self._clock, **kw)

    def toggle(self, side: str, cm: int) -> None:
        """Put an obstacle at `cm` on that side, or take it away if it is already there."""
        if self.obstacle[side] == cm:
            self.obstacle[side] = None
        else:
            self.obstacle[side] = cm
            if side == "front":
                self._front_yaw = self._true_yaw

    def pump(self) -> None:
        """Advance the simulated car to 'now' in 10 ms steps (call it once per camera frame)."""
        target = int((self._clock() - self._start) * 1000)
        if target - self._ms > 300:                  # never try to catch up a long pause
            self._ms = target - 300
        while self._ms + 10 <= target:
            self._tick()

    def _reading(self, side: str, i: int) -> Optional[int]:
        """One new reading every 100 ms per sensor, staggered; +-1 cm jitter like a real HC-SR04."""
        if self._ticks % 10 != i * 2:
            return None
        base = self.obstacle[side]
        return (FREE_CM if base is None else base) + (self._ticks // 10) % 3 - 1

    def _tick(self) -> None:
        self._ms += 10
        self._ticks += 1
        b = self.buttons
        move = SPEED_MM_S if b.forward else (-SPEED_MM_S if b.back else 0.0)
        rate = 0.0
        if move:
            rate = STEER_DPS if b.right else (-STEER_DPS if b.left else 0.0)
            self._dist_mm += abs(move) * 0.01
            self._true_yaw += rate * 0.01
        if self.obstacle["front"] is not None and self._front_yaw is not None \
                and abs(self._true_yaw - self._front_yaw) >= CLEARS_AFTER_DEG:
            self.obstacle["front"] = None
        noise = 0.05 * ((self._ticks % 7) - 3) / 3.0          # a frozen gyro value would be flagged as a fault
        hal = HalInputs(gyro_dps=-rate + noise, hall_count=int(self._dist_mm / MM_PER_PULSE),
                        us_front=self._reading("front", 0), us_left=self._reading("left", 1),
                        us_right=self._reading("right", 2), us_back=self._reading("back", 3))
        self.buttons = self.device.step(self._ms, hal)

    @property
    def yaw(self) -> float:
        return self._true_yaw
