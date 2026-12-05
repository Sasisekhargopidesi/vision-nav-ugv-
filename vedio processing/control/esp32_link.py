"""Laptop-side link to the ESP32: connect, reconnect, send commands, collect telemetry.

Design rules (safety first):
  * The whole state machine lives in poll(): read bytes -> frame -> decode -> store, plus connect /
    reconnect with back-off and a silence watchdog. A background thread merely calls poll() in a
    loop, so the simulator can drive the very same code deterministically with a virtual clock.
  * Commands are NEVER queued. If the cable is out, send() returns False and the command is gone.
    A command that arrives late is worse than one that never arrives (the ESP32's TTL would reject
    it anyway).
  * Every outgoing message is validated by the same decoder the ESP32 uses, so the laptop cannot
    send something the ESP32 would reject: that raises ProtocolError here, in the caller.
  * The link never ARMs by itself. A reconnected ESP32 has rebooted: it is DISARMED and its yaw
    frame restarted at 0. ``epoch`` increases on every (re)connect so the layers above know to
    forget old headings and to re-arm only on an explicit decision.
  * Telemetry of a dead session is discarded on disconnect.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

from control import protocol as p
from control.transport import Transport, TransportError

SPD_STOP = 0
SPD_GO = 1           # fixed-speed car: any non-zero speed means "forward button down"


@dataclass
class LinkStats:
    connects: int = 0
    disconnects: int = 0
    rx_bytes: int = 0
    rx_lines: int = 0
    rx_ok: int = 0
    bad_checksum: int = 0
    bad_format: int = 0       # includes the ESP32's boot-ROM text
    bad_range: int = 0
    unexpected: int = 0       # valid message of a laptop->ESP32 type coming back
    overflows: int = 0
    tx_msgs: int = 0
    tx_dropped: int = 0       # not sent because the link was down


class Esp32Link:
    def __init__(self, factory: Callable[[], Transport], *,
                 clock: Callable[[], float] = time.monotonic,
                 reconnect_delay: tuple[float, float] = (0.2, 2.0),
                 silence_timeout: Optional[float] = 2.0,
                 history: int = 1000) -> None:
        """factory: opens the transport (raise TransportError if the port is not there).
        silence_timeout: drop and reopen the port if no VALID message arrives for this long
        (None disables). Raw garbage does not count as life."""
        self._factory = factory
        self._clock = clock
        self._backoff = reconnect_delay
        self._silence = silence_timeout
        self._lock = threading.RLock()
        self._t: Optional[Transport] = None
        self._framer = p.LineFramer()
        self._seq = p.SeqCounter()
        self._next_try = 0.0
        self._delay = reconnect_delay[0]
        self._last_valid = 0.0
        self._epoch = 0
        self._latest_t: Optional[tuple[p.Telemetry, float]] = None
        self._latest_g: Optional[tuple[p.Gps, float]] = None
        self._tel: deque = deque(maxlen=history)
        self._gps: deque = deque(maxlen=history)
        self.bad_lines: deque = deque(maxlen=20)   # recent rejected lines, for debugging
        self.stats = LinkStats()
        self.last_error: Optional[str] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_evt = threading.Event()

    # ---------------------------------------------------------------- state
    @property
    def connected(self) -> bool:
        return self._t is not None

    @property
    def epoch(self) -> int:
        """Number of successful (re)connects. A change means: the ESP32 may have rebooted."""
        return self._epoch

    def latest_telemetry(self) -> Optional[tuple[p.Telemetry, float]]:
        """(message, age in seconds) or None if nothing valid arrived on this connection."""
        with self._lock:
            if self._latest_t is None:
                return None
            msg, rx = self._latest_t
            return msg, self._clock() - rx

    def latest_gps(self) -> Optional[tuple[p.Gps, float]]:
        with self._lock:
            if self._latest_g is None:
                return None
            msg, rx = self._latest_g
            return msg, self._clock() - rx

    def drain_telemetry(self) -> list[tuple[float, p.Telemetry]]:
        """All telemetry received since the last drain, as (rx_time, message)."""
        with self._lock:
            out = list(self._tel)
            self._tel.clear()
            return out

    def drain_gps(self) -> list[tuple[float, p.Gps]]:
        with self._lock:
            out = list(self._gps)
            self._gps.clear()
            return out

    # ---------------------------------------------------------------- the state machine
    def poll(self) -> None:
        """One non-blocking step. Safe to call as often as you like."""
        with self._lock:
            now = self._clock()
            if self._t is None and not self._try_connect(now):
                return
            try:
                data = self._t.read()
            except TransportError as exc:
                self._drop(now, f"read: {exc}")
                return
            if data:
                self.stats.rx_bytes += len(data)
                for line in self._framer.feed(data):
                    self._handle_line(line, now)
                self.stats.overflows = self._framer.overflows
            if self._silence is not None and now - self._last_valid > self._silence:
                self._drop(now, f"silent for more than {self._silence} s")

    def _try_connect(self, now: float) -> bool:
        if now < self._next_try:
            return False
        try:
            self._t = self._factory()
        except (TransportError, OSError) as exc:
            self.last_error = f"connect: {exc}"
            self._delay = min(self._delay * 2, self._backoff[1])    # 0.2 (from _drop), 0.4, 0.8 ... cap
            self._next_try = now + self._delay
            return False
        self._framer = p.LineFramer()
        self._epoch += 1
        self.stats.connects += 1
        self._last_valid = now               # grace period for the board to boot
        self._delay = self._backoff[0]
        return True

    def _drop(self, now: float, why: str) -> None:
        """Close the connection and forget everything belonging to it."""
        self.last_error = why
        if self._t is not None:
            try:
                self._t.close()
            except Exception:  # noqa: BLE001
                pass
            self.stats.disconnects += 1
        self._t = None
        self._latest_t = None
        self._latest_g = None
        self._next_try = now + self._backoff[0]
        self._delay = self._backoff[0]

    def _handle_line(self, line: bytes, now: float) -> None:
        self.stats.rx_lines += 1
        try:
            msg = p.decode_line(line)
        except p.ChecksumError:
            self.stats.bad_checksum += 1
            self.bad_lines.append(line)
            return
        except p.RangeError:
            self.stats.bad_range += 1
            self.bad_lines.append(line)
            return
        except p.ProtocolError:
            self.stats.bad_format += 1
            self.bad_lines.append(line)
            return
        self._last_valid = now
        if isinstance(msg, p.Telemetry):
            self.stats.rx_ok += 1
            self._latest_t = (msg, now)
            self._tel.append((now, msg))
        elif isinstance(msg, p.Gps):
            self.stats.rx_ok += 1
            self._latest_g = (msg, now)
            self._gps.append((now, msg))
        else:
            self.stats.unexpected += 1

    # ---------------------------------------------------------------- sending
    def _send(self, msg: p.Message) -> bool:
        data = msg.encode()
        p.decode_line(data)                  # raises ProtocolError if the ESP32 would reject it
        with self._lock:
            if self._t is None:
                self.stats.tx_dropped += 1
                return False
            try:
                self._t.write(data)
            except TransportError as exc:
                self._drop(self._clock(), f"write: {exc}")
                self.stats.tx_dropped += 1
                return False
            self.stats.tx_msgs += 1
            return True

    def drive(self, hdg_tenths: int, spd: int, ttl_ms: int) -> bool:
        """D message: target yaw in 0.1 deg (ESP32 frame), spd, validity in ms."""
        with self._lock:
            return self._send(p.Drive(self._seq.next(), int(hdg_tenths), int(spd), int(ttl_ms)))

    def drive_deg(self, heading_deg: float, go: bool, ttl_ms: int = 400) -> bool:
        return self.drive(round(heading_deg * 10), SPD_GO if go else SPD_STOP, ttl_ms)

    def manual(self, direction: str) -> bool:
        """Bench-test command: one of F L R B S."""
        with self._lock:
            return self._send(p.Manual(self._seq.next(), direction))

    def stop(self) -> bool:
        return self._send(p.Stop())

    def arm(self) -> bool:
        return self._send(p.Arm())

    def disarm(self) -> bool:
        return self._send(p.Disarm())

    # ---------------------------------------------------------------- background thread
    def start(self, period: float = 0.002) -> None:
        if self._thread is not None:
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, args=(period,), name="esp32-link", daemon=True)
        self._thread.start()

    def _run(self, period: float) -> None:
        while not self._stop_evt.is_set():
            try:
                self.poll()
            except Exception as exc:  # noqa: BLE001 - a bug must not silently kill the link thread
                with self._lock:
                    self._drop(self._clock(), f"internal error: {exc!r}")
            self._stop_evt.wait(period)

    def close(self) -> None:
        """Stop the thread, send a best-effort DISARM, close the port."""
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        with self._lock:
            if self._t is not None:
                try:
                    self._t.write(p.Disarm().encode())
                except TransportError:
                    pass
                try:
                    self._t.close()
                except Exception:  # noqa: BLE001
                    pass
                self._t = None
