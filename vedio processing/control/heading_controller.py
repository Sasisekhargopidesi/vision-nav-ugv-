"""Heading controller used by the desk simulator (control/sim_car.py).

It is a line-for-line copy of the placeholder controller in firmware/car_firmware/car_firmware.ino
(controllerUpdate): a dead-band on/off controller, because the car has only press / release steering.
    error = target yaw - yaw (wrapped to -180..180, clockwise positive)
    release -> press RIGHT when error > ON_DEG, press LEFT when error < -ON_DEG,
    and let go again once the error is inside OFF_DEG.
The numbers 6 and 2 degrees are ASSUMED, not measured on the real car.
"""
from __future__ import annotations


class DeadbandHeadingController:
    def __init__(self, on_deg: float = 6.0, off_deg: float = 2.0) -> None:
        self.on_deg, self.off_deg = on_deg, off_deg
        self._want = 0

    def reset(self) -> None:
        self._want = 0

    def update(self, now_ms: int, target_tenths: int, yaw_deg: float, rate_dps: float) -> int:
        """-1 = press left, 0 = none, +1 = press right."""
        err = (target_tenths / 10.0 - yaw_deg + 180.0) % 360.0 - 180.0
        if self._want == 0:
            if err > self.on_deg:
                self._want = 1
            elif err < -self.on_deg:
                self._want = -1
        elif self._want > 0 and err < self.off_deg:
            self._want = 0
        elif self._want < 0 and err > -self.off_deg:
            self._want = 0
        return self._want
