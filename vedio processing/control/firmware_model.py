"""A Python model of the ESP32 firmware: THE SPECIFICATION the C++ firmware must match.

It holds every rule the real firmware will enforce, with no hardware access: sensor values come in
as a HalInputs snapshot, button states go out as Buttons, serial bytes go in/out through feed() /
take_tx(). The simulator drives it at 100 Hz on a virtual clock; the C++ port is later checked
against the same test vectors.

Rules implemented (each has tests in tests/test_firmware_model.py):
  * boots DISARMED, all buttons released; ARM needs: gyro calibrated, no fault, no e-stop
  * ARM / DISARM / S; D and M are ignored unless ARMED; old/duplicate sequence numbers ignored
  * command validity = min(TTL, 0.5 s watchdog since the last accepted command)
  * ultrasonic veto per direction (median of 3, hysteresis, unknown / stale / stuck => blocked)
  * interlocks: never left+right, never forward+back, pause after a direction reversal
  * steering only while forward is pressed (a car cannot pivot), never into a side obstacle
  * Hall check: forward pressed but no wheel pulses for 1 s => FAULT (latched until DISARM)
  * gyro: bias calibration at boot (restarts if the car moves), dropout / implausible / stuck
    detection, yaw integrated at 100 Hz, clockwise-positive
  * e-stop input => DISARMED and ARM refused while active
  * telemetry T at 20 Hz, GPS G at 1 Hz

NOT yet modelled (added with the fault-injection tests): re-zeroing the gyro bias while stationary
and detecting a bias step. Every number in FwParams marked 'assumed' is an invented starting value.

Sign convention: yaw increases CLOCKWISE (compass-like, same as GPS course). The MPU-6050's Z axis
(up) is counter-clockwise positive, so raw gyro readings are multiplied by gyro_sign = -1.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Optional, Protocol

from control import protocol as p
from control.transport import TransportError

US_FAR = 999        # module answered with its 'nothing in range' pulse: clear
US_FAULT = -1       # Echo pin never rose: no response (disconnected / dead): a FAULT, not "clear"


# ------------------------------------------------------------------ parameters
@dataclass
class FwParams:
    # --- fixed by the plan
    watchdog_ms: int = 500                 # plan section 5
    telemetry_period_ms: int = 50          # 20 Hz
    gps_period_ms: int = 1000
    # --- command handling (assumed)
    manual_ttl_ms: int = 400               # assumed: bench M command stays valid this long
    # --- ultrasonic (assumed until stopping distance is measured)
    front_stop_cm: int = 100               # assumed: forward vetoed below this
    side_stop_cm: int = 30                 # assumed: steering towards a side blocked below this
    back_stop_cm: int = 50                 # assumed
    veto_hysteresis_cm: int = 10           # assumed: veto clears only above stop + this
    us_stale_ms: int = 500                 # assumed: a sensor silent this long is a fault
    us_fault_run: int = 2                  # consecutive 'no response' readings that make a fault
    us_stuck_readings: int = 20            # assumed: identical front reading this often while moving = stuck
    # --- interlocks (assumed except the 300 ms from the original plan)
    steer_reverse_pause_ms: int = 100      # assumed
    drive_reverse_pause_ms: int = 300      # original plan: pause after every direction change
    # --- hall / odometry (assumed: 20 cm wheel, 6 magnets)
    hall_required: bool = True             # False only for benches with no Hall sensor fitted
    hall_timeout_ms: int = 1000            # plan: no pulses within a second of forward => fault
    mm_per_pulse: float = 104.7            # assumed: pi*0.200 m / 6
    still_ms: int = 500                    # no pulses for this long = car is standing still
    speed_window_ms: int = 500
    # --- gyro (assumed)
    gyro_sign: float = -1.0                # MPU-6050 Z up is counter-clockwise positive
    gyro_scale: float = 1.0                # scale correction from the 90 degree bench test
    cal_samples: int = 100                 # 1 s at 100 Hz
    cal_max_range_dps: float = 3.0         # noisier than this => the car is moving: restart
    cal_max_bias_dps: float = 20.0         # bigger offset => broken gyro
    gyro_dropout_samples: int = 5          # consecutive failed reads => fault (50 ms)
    gyro_max_plausible_dps: float = 150.0  # this vehicle never turns this fast
    gyro_implausible_samples: int = 3
    gyro_stuck_samples: int = 100          # identical raw value this often => frozen (0 disables)
    # --- GPS
    gps_fresh_ms: int = 2000


# ------------------------------------------------------------------ interfaces
@dataclass(frozen=True)
class Buttons:
    forward: bool = False
    back: bool = False
    left: bool = False
    right: bool = False

    def any(self) -> bool:
        return self.forward or self.back or self.left or self.right


NO_BUTTONS = Buttons()


@dataclass(frozen=True)
class GpsSample:
    fix: int
    sats: int
    hdop: int        # 0.01 units
    lat: int         # 1e-7 deg
    lon: int
    cog: int         # 0.1 deg, -1 unknown
    sog: int         # mm/s


@dataclass
class HalInputs:
    """Everything the firmware reads from the world in one 10 ms tick.

    gyro_dps: raw Z rate in deg/s, counter-clockwise positive, None = the I2C read failed
    hall_count: cumulative number of Hall pulses (the interrupt counter)
    us_*: None = no NEW reading this tick; US_FAR = timeout pulse; US_FAULT = no response; else cm
    gps: None = no new fix sentence this tick"""
    gyro_dps: Optional[float] = 0.0
    hall_count: int = 0
    us_front: Optional[int] = None
    us_left: Optional[int] = None
    us_right: Optional[int] = None
    us_back: Optional[int] = None
    estop: bool = False
    gps: Optional[GpsSample] = None


class HeadingController(Protocol):
    def reset(self) -> None: ...
    def update(self, now_ms: int, target_tenths: int, yaw_deg: float, rate_dps: float) -> int:
        """Return the wanted steering button right now: -1 left, 0 none, +1 right."""


class NullHeadingController:
    """Placeholder: never steers. The real controller is control/heading_controller.py."""
    def reset(self) -> None:
        pass

    def update(self, now_ms, target_tenths, yaw_deg, rate_dps) -> int:
        return 0


# ------------------------------------------------------------------ internals
@dataclass
class _Cmd:
    kind: str                # 'D' or 'M'
    expiry_ms: int
    hdg: int = 0             # D: target heading, 0.1 deg
    go: bool = False         # D: spd > 0
    dir: str = "S"           # M


class _Us:
    """One ultrasonic sensor: median-of-3, fault detection, latched veto with hysteresis."""

    def __init__(self) -> None:
        self.vals: deque[int] = deque(maxlen=3)
        self.last_ms: Optional[int] = None
        self.fault_run = 0
        self.same_run = 0
        self.last_raw: Optional[int] = None
        self.stuck = False          # latched until the reading changes (no flapping)
        self.veto = True            # unknown until the first reading
        self.fault = True
        self.filtered: Optional[int] = None

    def push(self, now: int, reading: int) -> None:
        self.last_ms = now
        if reading == US_FAULT:
            self.fault_run += 1
            return
        self.fault_run = 0
        self.vals.append(reading)
        self.same_run = self.same_run + 1 if (reading == self.last_raw and reading != US_FAR) else 0
        self.last_raw = reading

    def evaluate(self, now: int, stop_cm: int, hyst_cm: int, prm: FwParams, stuck_check: bool) -> None:
        stale = self.last_ms is None or now - self.last_ms > prm.us_stale_ms
        if stuck_check and self.same_run >= prm.us_stuck_readings:
            self.stuck = True
        elif self.same_run == 0:
            self.stuck = False
        self.fault = stale or self.fault_run >= prm.us_fault_run or self.stuck or not self.vals
        self.filtered = sorted(self.vals)[len(self.vals) // 2] if self.vals else None
        if self.fault or self.filtered is None:
            self.veto = True
        elif self.veto:
            if self.filtered >= stop_cm + hyst_cm:
                self.veto = False
        elif self.filtered < stop_cm:
            self.veto = True

    def shown(self) -> int:
        return -1 if (self.fault or self.filtered is None) else min(self.filtered, p.DIST_MAX_CM)


# ------------------------------------------------------------------ the model
class FirmwareModel:
    def __init__(self, params: Optional[FwParams] = None,
                 controller: Optional[HeadingController] = None, now_ms: int = 0) -> None:
        self.prm = params or FwParams()
        self.controller: HeadingController = controller or NullHeadingController()
        self.boot(now_ms)

    # ---------------------------------------------------------------- boot / reset
    def boot(self, now_ms: int = 0) -> None:
        """Power-up: everything forgotten, DISARMED, buttons released."""
        self._framer = p.LineFramer()
        self._seq = p.SeqTracker()
        self._lines: list[bytes] = []
        self._tx = bytearray()
        self.armed = False
        self.fault: Optional[str] = None        # 'HALL' | 'GYRO' (latched, armed only)
        self.gyro_fault = False
        self.estop = False
        self._cmd: Optional[_Cmd] = None
        self._buttons = NO_BUTTONS
        self._released_at = {n: -10**9 for n in ("forward", "back", "left", "right")}
        self._last_ms: Optional[int] = None
        self._last_cmd_ms = now_ms
        self.controller.reset()
        # gyro
        self.yaw = 0.0                          # degrees, clockwise positive
        self.rate = 0.0                         # deg/s, clockwise positive, bias removed
        self.bias = 0.0
        self.calibrated = False
        self._cal: list[float] = []
        self._gyro_missing = 0
        self._gyro_implausible = 0
        self._gyro_same = 0
        self._gyro_last: Optional[float] = None
        # hall
        self._hall_last: Optional[int] = None
        self._last_pulse_ms = now_ms
        self._press_since: Optional[int] = None
        self._dir = 1
        self.odo_mm = 0.0
        self._odo_hist: deque[tuple[int, float]] = deque()
        self.speed_mm_s = 0
        # ultrasonic
        self._us = {"front": _Us(), "left": _Us(), "right": _Us(), "back": _Us()}
        # gps
        self._gps: Optional[GpsSample] = None
        self._gps_ms = -10**9
        self._next_tel = now_ms
        self._next_gps = now_ms
        # counters for tests / debugging
        self.rejected_lines = 0
        self.stale_commands = 0

    # ---------------------------------------------------------------- serial plumbing
    def feed(self, data: bytes) -> None:
        self._lines.extend(self._framer.feed(data))

    def take_tx(self) -> bytes:
        data = bytes(self._tx)
        self._tx.clear()
        return data

    # ---------------------------------------------------------------- state
    @property
    def state(self) -> str:
        if self.fault:
            return "FAULT"
        if not self.armed:
            return "DISARMED"
        return "DRIVING" if (self._buttons.forward or self._buttons.back) else "IDLE"

    @property
    def buttons(self) -> Buttons:
        return self._buttons

    @property
    def veto_mask(self) -> int:
        m = 0
        if self._us["front"].veto:
            m |= p.VETO_FRONT
        if self._us["left"].veto:
            m |= p.VETO_LEFT
        if self._us["right"].veto:
            m |= p.VETO_RIGHT
        if self._us["back"].veto:
            m |= p.VETO_BACK
        if self.fault == "HALL":
            m |= p.VETO_HALL
        if self.estop:
            m |= p.VETO_ESTOP
        if self.gyro_fault or not self.calibrated:
            m |= p.VETO_GYRO
        return m

    # ---------------------------------------------------------------- one 10 ms tick
    def step(self, now_ms: int, hal: HalInputs) -> Buttons:
        dt = 0.01 if self._last_ms is None else min(max((now_ms - self._last_ms) / 1000.0, 0.0), 0.1)
        self._last_ms = now_ms
        self._read_estop(hal)
        self._read_gyro(hal, dt)
        self._read_hall(now_ms, hal)
        self._read_ultrasonic(now_ms, hal)
        self._read_gps(now_ms, hal)
        self._process_serial(now_ms)
        self._expire_command(now_ms)
        want = self._desired_buttons(now_ms)
        want = self._hall_check(now_ms, want)
        want = self._interlock(now_ms, want)
        self._buttons = want
        self._emit_telemetry(now_ms)
        return want

    # ---------------------------------------------------------------- sensors
    def _read_estop(self, hal: HalInputs) -> None:
        self.estop = hal.estop
        if hal.estop and self.armed:
            self._disarm()

    def _read_gyro(self, hal: HalInputs, dt: float) -> None:
        prm = self.prm
        raw = hal.gyro_dps
        if raw is None:
            self._gyro_missing += 1
            if self._gyro_missing >= prm.gyro_dropout_samples:
                self._set_gyro_fault()
            return
        self._gyro_missing = 0
        if prm.gyro_stuck_samples:
            self._gyro_same = self._gyro_same + 1 if raw == self._gyro_last else 0
            self._gyro_last = raw
            if self._gyro_same >= prm.gyro_stuck_samples:
                self._set_gyro_fault()
        if self.gyro_fault:
            return
        if not self.calibrated:
            self._calibrate(raw, hal)
            return
        self.rate = prm.gyro_sign * (raw - self.bias) * prm.gyro_scale
        if abs(self.rate) > prm.gyro_max_plausible_dps:
            self._gyro_implausible += 1
            if self._gyro_implausible >= prm.gyro_implausible_samples:
                self._set_gyro_fault()
                return
        else:
            self._gyro_implausible = 0
        self.yaw += self.rate * dt

    def _calibrate(self, raw: float, hal: HalInputs) -> None:
        prm = self.prm
        moved = self._hall_last is not None and hal.hall_count != self._hall_last
        if moved:
            self._cal.clear()                      # the car is rolling: not a valid still period
            return
        self._cal.append(raw)
        if len(self._cal) < prm.cal_samples:
            return
        window, self._cal = self._cal, []
        if max(window) - min(window) > prm.cal_max_range_dps:
            return                                 # shaken during the window: measure again
        mean = sum(window) / len(window)
        if abs(mean) > prm.cal_max_bias_dps:
            self._set_gyro_fault()
            return
        self.bias = mean
        self.calibrated = True
        self.rate = 0.0

    def _set_gyro_fault(self) -> None:
        self.gyro_fault = True
        self.rate = 0.0
        if self.armed and not self.fault:
            self._enter_fault("GYRO")

    def _read_hall(self, now: int, hal: HalInputs) -> None:
        if self._hall_last is None or hal.hall_count < self._hall_last:
            self._hall_last = hal.hall_count
            return
        pulses = hal.hall_count - self._hall_last
        self._hall_last = hal.hall_count
        if pulses:
            self._last_pulse_ms = now
            self.odo_mm += self._dir * pulses * self.prm.mm_per_pulse
        self._odo_hist.append((now, self.odo_mm))
        while self._odo_hist and now - self._odo_hist[0][0] > self.prm.speed_window_ms:
            self._odo_hist.popleft()
        t0, o0 = self._odo_hist[0]
        self.speed_mm_s = int(round((self.odo_mm - o0) / ((now - t0) / 1000.0))) if now > t0 else 0

    def _read_ultrasonic(self, now: int, hal: HalInputs) -> None:
        prm = self.prm
        for name, reading in (("front", hal.us_front), ("left", hal.us_left),
                              ("right", hal.us_right), ("back", hal.us_back)):
            if reading is not None:
                self._us[name].push(now, reading)
        moving = now - self._last_pulse_ms < prm.still_ms
        stuck_check = moving and self._buttons.forward
        self._us["front"].evaluate(now, prm.front_stop_cm, prm.veto_hysteresis_cm, prm, stuck_check)
        self._us["left"].evaluate(now, prm.side_stop_cm, prm.veto_hysteresis_cm, prm, False)
        self._us["right"].evaluate(now, prm.side_stop_cm, prm.veto_hysteresis_cm, prm, False)
        self._us["back"].evaluate(now, prm.back_stop_cm, prm.veto_hysteresis_cm, prm, False)

    def _read_gps(self, now: int, hal: HalInputs) -> None:
        if hal.gps is not None:
            self._gps, self._gps_ms = hal.gps, now

    # ---------------------------------------------------------------- commands
    def _process_serial(self, now: int) -> None:
        lines, self._lines = self._lines, []
        for line in lines:
            try:
                msg = p.decode_line(line)
            except p.ProtocolError:
                self.rejected_lines += 1
                continue
            if isinstance(msg, p.Arm):
                self._arm()
            elif isinstance(msg, p.Disarm):
                self._disarm()
            elif isinstance(msg, p.Stop):
                self._cmd = None
            elif isinstance(msg, (p.Drive, p.Manual)):
                if not self.armed or self.fault:
                    continue
                if not self._seq.accept(msg.seq):
                    self.stale_commands += 1
                    continue
                self._last_cmd_ms = now
                if isinstance(msg, p.Drive):
                    self._cmd = _Cmd("D", now + msg.ttl, hdg=msg.hdg, go=msg.spd > 0)
                else:
                    self._cmd = _Cmd("M", now + self.prm.manual_ttl_ms, dir=msg.dir)
            # anything else (telemetry types coming the wrong way) is ignored

    def _arm(self) -> None:
        if self.estop or self.fault or self.gyro_fault or not self.calibrated:
            return
        self.armed = True
        self._seq.reset()                 # a restarted laptop starts its sequence over
        self._cmd = None
        self.controller.reset()
        self._last_cmd_ms = self._last_ms if self._last_ms is not None else 0

    def _disarm(self) -> None:
        self.armed = False
        self._cmd = None
        self.controller.reset()
        self.fault = None
        if self.gyro_fault:               # recover: the gyro must be re-calibrated before ARM
            self.gyro_fault = False
            self.calibrated = False
            self._cal = []
            self._gyro_missing = self._gyro_implausible = self._gyro_same = 0

    def _enter_fault(self, reason: str) -> None:
        self.fault = reason
        self._cmd = None
        self.controller.reset()

    def _expire_command(self, now: int) -> None:
        c = self._cmd
        if c is None:
            return
        if now >= c.expiry_ms or now - self._last_cmd_ms >= self.prm.watchdog_ms:
            self._cmd = None
            self.controller.reset()

    # ---------------------------------------------------------------- what to press
    def _desired_buttons(self, now: int) -> Buttons:
        c = self._cmd
        if not self.armed or self.fault or self.estop or c is None:
            return NO_BUTTONS
        us = self._us
        if c.kind == "D":
            if not c.go or us["front"].veto:
                self.controller.reset()
                return NO_BUTTONS
            steer = self.controller.update(now, c.hdg, self.yaw, self.rate)
            return Buttons(forward=True,
                           left=steer < 0 and not us["left"].veto,
                           right=steer > 0 and not us["right"].veto)
        if c.dir == "F":
            return Buttons(forward=not us["front"].veto)
        if c.dir == "B":
            return Buttons(back=not us["back"].veto)
        if c.dir == "L":
            return Buttons(left=not us["left"].veto)
        if c.dir == "R":
            return Buttons(right=not us["right"].veto)
        return NO_BUTTONS

    def _hall_check(self, now: int, want: Buttons) -> Buttons:
        if not (want.forward or want.back) or not self.prm.hall_required:
            self._press_since = None
            return want
        if self._press_since is None:
            self._press_since = now
        waiting_since = max(self._press_since, self._last_pulse_ms)
        if now - waiting_since > self.prm.hall_timeout_ms:
            self._enter_fault("HALL")
            return NO_BUTTONS
        return want

    def _interlock(self, now: int, want: Buttons) -> Buttons:
        f, b, l, r = want.forward, want.back, want.left, want.right
        prev, rel, prm = self._buttons, self._released_at, self.prm

        def mark_releases() -> None:
            # a button released THIS tick counts as released now (so a same-tick reversal is paused)
            for name, now_pressed in (("forward", f), ("back", b), ("left", l), ("right", r)):
                if getattr(prev, name) and not now_pressed:
                    rel[name] = now

        if l and r:
            l = r = False                 # never both steering buttons
        if f and b:
            f = b = False                 # never forward and back together
        mark_releases()
        if f and not prev.forward and now - rel["back"] < prm.drive_reverse_pause_ms:
            f = False
        if b and not prev.back and now - rel["forward"] < prm.drive_reverse_pause_ms:
            b = False
        if not f and (self._cmd is None or self._cmd.kind == "D"):
            l = r = False                 # a car cannot pivot: steer only while driving (bench M excepted)
        mark_releases()
        if l and not prev.left and now - rel["right"] < prm.steer_reverse_pause_ms:
            l = False
        if r and not prev.right and now - rel["left"] < prm.steer_reverse_pause_ms:
            r = False
        mark_releases()
        if b:
            self._dir = -1
        elif f:
            self._dir = 1
        return Buttons(f, b, l, r)

    # ---------------------------------------------------------------- output
    def _emit_telemetry(self, now: int) -> None:
        if now >= self._next_tel:
            self._next_tel = now + self.prm.telemetry_period_ms
            us = self._us
            msg = p.Telemetry(
                ms=now & 0xFFFFFFFF, state=self.state,
                yaw=int(round(self.yaw * 10)), rate=int(round(self.rate * 10)),
                odo=int(round(self.odo_mm)), speed=self.speed_mm_s,
                front=us["front"].shown(), left=us["left"].shown(),
                right=us["right"].shown(), back=us["back"].shown(),
                aux=-1, veto=self.veto_mask)
            self._tx += msg.encode()
        if now >= self._next_gps:
            self._next_gps = now + self.prm.gps_period_ms
            g = self._gps
            if g is not None and now - self._gps_ms <= self.prm.gps_fresh_ms:
                msg = p.Gps(now & 0xFFFFFFFF, g.fix, g.sats, g.hdop, g.lat, g.lon, g.cog, g.sog)
            else:
                msg = p.Gps(now & 0xFFFFFFFF, 0, 0, 9999, 0, 0, -1, 0)
            self._tx += msg.encode()


# ------------------------------------------------------------------ model + virtual USB cable
class FirmwareDevice:
    """Connects a FirmwareModel to the device end of a VirtualUsb cable.

    While the cable is out the model keeps running (it is powered by the car's battery): it simply
    hears nothing and its telemetry is lost, so the watchdog is what stops the car. If
    reboot_on_plug is set, a replug reboots it (the USB-powered bench case)."""

    def __init__(self, model: FirmwareModel, usb, reboot_on_plug: bool = False) -> None:
        self.model, self.usb, self.reboot_on_plug = model, usb, reboot_on_plug
        self._plugs = usb.plug_count

    def step(self, now_ms: int, hal: HalInputs) -> Buttons:
        if self.usb.plug_count != self._plugs:
            self._plugs = self.usb.plug_count
            if self.reboot_on_plug:
                self.model.boot(now_ms)
        try:
            data = self.usb.device.read()
        except TransportError:
            data = b""
        if data:
            self.model.feed(data)
        buttons = self.model.step(now_ms, hal)
        tx = self.model.take_tx()
        if tx:
            try:
                self.usb.device.write(tx)
            except TransportError:
                pass                              # cable out: the bytes are simply lost
        return buttons
