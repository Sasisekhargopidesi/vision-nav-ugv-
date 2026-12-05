"""Byte transports for the ESP32 link.

A transport is anything with  read() -> bytes (non-blocking, b"" if nothing)  /  write(bytes)  /
close(), which raises TransportError when the connection is broken. Three implementations:

  SerialTransport  real COM port, ``rfc2217://host:port`` (Wokwi) or ``loop://`` (tests), via pyserial
  VirtualUsb       an in-memory 'USB cable' that can be unplugged and replugged, for the simulator
                   and the tests. The far end (``usb.device``) is what the fake ESP32 talks to.
"""
from __future__ import annotations

import threading
from typing import Protocol


class TransportError(OSError):
    """The connection is gone or could not be opened."""


class Transport(Protocol):
    def read(self) -> bytes: ...
    def write(self, data: bytes) -> None: ...
    def close(self) -> None: ...


# ------------------------------------------------------------------ real pyserial
class SerialTransport:
    """pyserial wrapper. Non-blocking reads; writes time out after 0.2 s instead of freezing.

    NOTE: opening a real ESP32's port can toggle DTR/RTS and RESET the board. That is harmless by
    design: the ESP32 always boots DISARMED with every servo released."""

    def __init__(self, url: str, baud: int = 115200) -> None:
        import serial  # imported here so the in-memory transport works without pyserial
        self._serial = serial
        try:
            self._ser = serial.serial_for_url(url, baudrate=baud, timeout=0, write_timeout=0.2)
        except (serial.SerialException, OSError, ValueError) as exc:
            raise TransportError(f"cannot open {url}: {exc}") from exc
        self.url = url

    def read(self) -> bytes:
        try:
            n = self._ser.in_waiting
            return self._ser.read(n) if n else b""
        except (self._serial.SerialException, OSError, ValueError, TypeError) as exc:
            raise TransportError(f"read failed: {exc}") from exc

    def write(self, data: bytes) -> None:
        try:
            written = self._ser.write(data)
        except (self._serial.SerialException, OSError, ValueError, TypeError) as exc:
            raise TransportError(f"write failed: {exc}") from exc
        if written is not None and written < len(data):
            raise TransportError("short write")

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:  # noqa: BLE001 - closing a dead port must never raise
            pass


def serial_factory(url: str, baud: int = 115200):
    """A zero-argument callable that opens the port, for Esp32Link."""
    return lambda: SerialTransport(url, baud)


# ------------------------------------------------------------------ in-memory 'USB cable'
class _Pipe:
    def __init__(self) -> None:
        self._buf = bytearray()
        self._lock = threading.Lock()

    def put(self, data: bytes) -> None:
        with self._lock:
            self._buf += data

    def take(self) -> bytes:
        with self._lock:
            data = bytes(self._buf)
            self._buf.clear()
            return data

    def clear(self) -> None:
        with self._lock:
            self._buf.clear()


class _Cable:
    """One plug-in session: both ends die together when the cable is unplugged."""
    def __init__(self) -> None:
        self.alive = True


class _End:
    def __init__(self, cable: _Cable, rx: _Pipe, tx: _Pipe) -> None:
        self._cable, self._rx, self._tx = cable, rx, tx
        self._closed = False

    def _check(self) -> None:
        if self._closed or not self._cable.alive:
            raise TransportError("USB disconnected")

    def read(self) -> bytes:
        self._check()
        return self._rx.take()

    def write(self, data: bytes) -> None:
        self._check()
        self._tx.put(data)

    def close(self) -> None:
        self._closed = True


class VirtualUsb:
    """An in-memory serial cable with a laptop end and a device end.

        usb = VirtualUsb()
        link = Esp32Link(usb.connect)      # laptop side
        usb.device.write(...)              # fake ESP32 side (read()/write() like any transport)
        usb.unplug(); usb.plug()           # pull the cable out and back in

    ``unplug`` makes BOTH ends raise TransportError and connect() fail until ``plug`` is called.
    ``plug`` creates a fresh device end (a replugged ESP32 has rebooted, so the firmware model
    should be reset when ``plug_count`` changes). ``open_count`` counts laptop-side opens, which on
    real hardware may also reset the board."""

    def __init__(self, plugged: bool = True) -> None:
        self.plug_count = 0
        self.open_count = 0
        self._cable: _Cable | None = None
        self._to_device = _Pipe()
        self._to_laptop = _Pipe()
        self._device: _End | None = None
        self._laptop: _End | None = None
        if plugged:
            self.plug()

    @property
    def plugged(self) -> bool:
        return self._cable is not None and self._cable.alive

    @property
    def device(self) -> _End:
        if self._device is None:
            raise TransportError("never plugged in")
        return self._device

    def plug(self) -> None:
        if self.plugged:
            return
        self._cable = _Cable()
        self._to_device.clear()
        self._to_laptop.clear()
        self._device = _End(self._cable, rx=self._to_device, tx=self._to_laptop)
        self.plug_count += 1

    def unplug(self) -> None:
        if self._cable is not None:
            self._cable.alive = False

    def connect(self) -> _End:
        """Open the laptop end (the Esp32Link transport factory)."""
        if not self.plugged:
            raise TransportError("no device on the cable")
        if self._laptop is not None:
            self._laptop.close()
        self._to_laptop.clear()            # a freshly opened port starts with an empty buffer
        self._laptop = _End(self._cable, rx=self._to_laptop, tx=self._to_device)
        self.open_count += 1
        return self._laptop
