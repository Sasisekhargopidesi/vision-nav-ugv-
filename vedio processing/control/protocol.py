"""Wire protocol between the laptop and the ESP32 (Version 2 plan, vehicle with on/off steering).

Plain ASCII, one message per line, ``<payload>*<CC>\\n`` where CC is the XOR of every payload
character as TWO UPPERCASE hex digits. Units are integers so the firmware needs no float parsing.

Laptop -> ESP32
    D,seq,hdg,spd,ttl   drive: target heading (0.1 deg, ESP32 yaw frame), spd 0=stop 1..100=go,
                        ttl = ms the command stays valid, after which the ESP32 stops
    M,seq,dir           manual bench command, dir in F L R B S (bench tests only)
    S                   stop now          ARM / DISARM  (no sequence number)
ESP32 -> laptop
    T,ms,state,yaw,rate,odo,speed,front,left,right,back,aux,veto   ~20 Hz
         yaw 0.1 deg | rate 0.1 deg/s | odo mm | speed mm/s | distances cm (-1 = no echo)
         aux cm (-1 = none) | veto = bit mask (VETO_* below)
    G,ms,fix,sats,hdop,lat,lon,cog,sog   GPS, ~1 Hz (an addition to the original plan: GPS must
         reach the laptop somehow). lat/lon in 1e-7 deg, hdop in 0.01, cog 0.1 deg (-1 unknown),
         sog mm/s

KNOWN LIMIT of an XOR checksum: it catches every single-character error, every truncation and most
noise, but NOT two characters swapped or two equal errors that cancel. That is why every field is
also strictly range-checked and why the ESP32 never trusts a value outside its limits.

Sequence numbers (D and M only) are 16 bit and wrap. A message is accepted only if it is *newer*
than the last accepted one (see SeqTracker). ARM resets the receiver's tracker, so a restarted
laptop (sequence back at 0) is not locked out.
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Union

# ------------------------------------------------------------------ limits (part of the wire spec)
SEQ_MOD = 65536
MAX_LINE_LEN = 120               # longer lines are garbage and are dropped by the framer/decoder
HDG_ABS_MAX = 3_600_000          # +-360000 deg in 0.1 deg: far more than yaw can ever reach
SPD_MAX = 100
TTL_MAX_MS = 2000                # a command may never stay valid longer than 2 s
MS_MAX = 2**32 - 1
DIST_MAX_CM = 999
MANUAL_DIRS = ("F", "L", "R", "B", "S")
STATES = ("DISARMED", "IDLE", "DRIVING", "FAULT")

# veto bit mask in telemetry
VETO_FRONT = 1
VETO_LEFT = 2
VETO_RIGHT = 4
VETO_BACK = 8
VETO_HALL = 16       # forward pressed but no wheel pulses
VETO_ESTOP = 32      # emergency-stop input active
VETO_GYRO = 64       # gyro fault / implausible reading
VETO_MAX = 127


class ProtocolError(ValueError):
    """Any line that must be ignored."""


class FormatError(ProtocolError):
    """Not a well-formed line (framing, characters, field count, number syntax, unknown type)."""


class ChecksumError(ProtocolError):
    """Well-formed but the checksum does not match."""


class RangeError(ProtocolError):
    """Numbers are syntactically fine but outside the allowed range."""


# ------------------------------------------------------------------ checksum and framing
def checksum(payload: str) -> int:
    """XOR of the ASCII codes of every character."""
    cc = 0
    for ch in payload:
        cc ^= ord(ch)
    return cc


def frame(payload: str) -> bytes:
    """payload -> b'payload*CC\\n'."""
    return f"{payload}*{checksum(payload):02X}\n".encode("ascii")


_HEX2 = re.compile(r"[0-9A-F]{2}")
_INT = re.compile(r"-?[0-9]{1,12}")


def _int(text: str, name: str, lo: int, hi: int) -> int:
    if not _INT.fullmatch(text):
        raise FormatError(f"{name}: not an integer: {text!r}")
    value = int(text)
    if not lo <= value <= hi:
        raise RangeError(f"{name}={value} outside {lo}..{hi}")
    return value


# ------------------------------------------------------------------ messages
class _Msg:
    def payload(self) -> str:       # pragma: no cover - overridden
        raise NotImplementedError

    def encode(self) -> bytes:
        return frame(self.payload())


@dataclass(frozen=True)
class Drive(_Msg):
    seq: int
    hdg: int        # 0.1 deg, absolute yaw in the ESP32 frame
    spd: int        # 0 = stop, 1..100 = go (fixed-speed car treats any >0 as go)
    ttl: int        # ms

    def payload(self) -> str:
        return f"D,{self.seq},{self.hdg},{self.spd},{self.ttl}"


@dataclass(frozen=True)
class Manual(_Msg):
    seq: int
    dir: str        # one of MANUAL_DIRS

    def payload(self) -> str:
        return f"M,{self.seq},{self.dir}"


@dataclass(frozen=True)
class Stop(_Msg):
    def payload(self) -> str:
        return "S"


@dataclass(frozen=True)
class Arm(_Msg):
    def payload(self) -> str:
        return "ARM"


@dataclass(frozen=True)
class Disarm(_Msg):
    def payload(self) -> str:
        return "DISARM"


@dataclass(frozen=True)
class Telemetry(_Msg):
    ms: int
    state: str
    yaw: int        # 0.1 deg
    rate: int       # 0.1 deg/s
    odo: int        # mm (signed: the car can reverse)
    speed: int      # mm/s
    front: int      # cm, -1 = no echo / unknown
    left: int
    right: int
    back: int
    aux: int        # cm, -1 = none
    veto: int       # VETO_* mask

    def payload(self) -> str:
        return (f"T,{self.ms},{self.state},{self.yaw},{self.rate},{self.odo},{self.speed},"
                f"{self.front},{self.left},{self.right},{self.back},{self.aux},{self.veto}")


@dataclass(frozen=True)
class Gps(_Msg):
    ms: int
    fix: int        # 0 none, 1 GPS, 2 DGPS/better
    sats: int
    hdop: int       # 0.01 units, 9999 = unknown
    lat: int        # 1e-7 deg
    lon: int        # 1e-7 deg
    cog: int        # 0.1 deg 0..3599, -1 unknown
    sog: int        # mm/s

    def payload(self) -> str:
        return (f"G,{self.ms},{self.fix},{self.sats},{self.hdop},{self.lat},{self.lon},"
                f"{self.cog},{self.sog}")


Message = Union[Drive, Manual, Stop, Arm, Disarm, Telemetry, Gps]


# ------------------------------------------------------------------ decoding
def _need(fields: list[str], count: int, kind: str) -> None:
    if len(fields) != count:
        raise FormatError(f"{kind}: expected {count} fields, got {len(fields)}")


def decode_line(line: Union[str, bytes, bytearray]) -> Message:
    """Parse ONE line (a trailing CR/LF is allowed). Raises a ProtocolError subclass for anything
    that must be ignored; never returns a partially valid message."""
    if isinstance(line, (bytes, bytearray)):
        try:
            line = bytes(line).decode("ascii")
        except UnicodeDecodeError as exc:
            raise FormatError("non-ASCII bytes") from exc
    line = line.rstrip("\r\n")
    if len(line) > MAX_LINE_LEN:
        raise FormatError("line too long")
    if len(line) < 4 or line[-3] != "*":
        raise FormatError("missing *CC checksum")
    payload, cc = line[:-3], line[-2:]
    if not _HEX2.fullmatch(cc):
        raise FormatError("checksum is not two uppercase hex digits")
    if any(not 32 <= ord(ch) < 127 for ch in payload) or "*" in payload:
        raise FormatError("illegal character in payload")
    if checksum(payload) != int(cc, 16):
        raise ChecksumError(f"checksum {cc} != {checksum(payload):02X}")

    fields = payload.split(",")
    kind = fields[0]
    if kind == "D":
        _need(fields, 5, "D")
        return Drive(_int(fields[1], "seq", 0, SEQ_MOD - 1),
                     _int(fields[2], "hdg", -HDG_ABS_MAX, HDG_ABS_MAX),
                     _int(fields[3], "spd", 0, SPD_MAX),
                     _int(fields[4], "ttl", 0, TTL_MAX_MS))
    if kind == "M":
        _need(fields, 3, "M")
        if fields[2] not in MANUAL_DIRS:
            raise FormatError(f"M: bad direction {fields[2]!r}")
        return Manual(_int(fields[1], "seq", 0, SEQ_MOD - 1), fields[2])
    if kind in ("S", "ARM", "DISARM") and len(fields) == 1:
        return {"S": Stop, "ARM": Arm, "DISARM": Disarm}[kind]()
    if kind == "T":
        _need(fields, 13, "T")
        if fields[2] not in STATES:
            raise FormatError(f"T: bad state {fields[2]!r}")
        return Telemetry(
            _int(fields[1], "ms", 0, MS_MAX), fields[2],
            _int(fields[3], "yaw", -HDG_ABS_MAX, HDG_ABS_MAX),
            _int(fields[4], "rate", -100_000, 100_000),
            _int(fields[5], "odo", -10**9, 10**9),
            _int(fields[6], "speed", -100_000, 100_000),
            _int(fields[7], "front", -1, DIST_MAX_CM), _int(fields[8], "left", -1, DIST_MAX_CM),
            _int(fields[9], "right", -1, DIST_MAX_CM), _int(fields[10], "back", -1, DIST_MAX_CM),
            _int(fields[11], "aux", -1, 9999), _int(fields[12], "veto", 0, VETO_MAX))
    if kind == "G":
        _need(fields, 9, "G")
        return Gps(
            _int(fields[1], "ms", 0, MS_MAX), _int(fields[2], "fix", 0, 5),
            _int(fields[3], "sats", 0, 99), _int(fields[4], "hdop", 0, 9999),
            _int(fields[5], "lat", -900_000_000, 900_000_000),
            _int(fields[6], "lon", -1_800_000_000, 1_800_000_000),
            _int(fields[7], "cog", -1, 3599), _int(fields[8], "sog", 0, 100_000))
    raise FormatError(f"unknown message {payload[:12]!r}")


# ------------------------------------------------------------------ byte stream -> lines
class LineFramer:
    """Turns an arbitrary chunking of the serial byte stream into complete lines.

    Partial lines are kept until their newline arrives. A line longer than max_len (noise, a lost
    newline) is discarded up to the next newline, so one bad burst never poisons later messages.
    Empty lines are skipped. Lines are returned without CR/LF, as bytes."""

    def __init__(self, max_len: int = MAX_LINE_LEN) -> None:
        self._max = max_len
        self._buf = bytearray()
        self._discarding = False
        self.overflows = 0

    def feed(self, data: bytes) -> list[bytes]:
        self._buf += data
        lines: list[bytes] = []
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                if self._discarding or len(self._buf) > self._max:
                    if not self._discarding:
                        self.overflows += 1
                    self._discarding = True
                    self._buf.clear()
                break
            line = bytes(self._buf[:idx]).rstrip(b"\r")
            del self._buf[:idx + 1]
            if self._discarding:            # tail of an overlong line
                self._discarding = False
                continue
            if len(line) > self._max:
                self.overflows += 1
                continue
            if line:
                lines.append(line)
        return lines


# ------------------------------------------------------------------ sequence numbers
class SeqCounter:
    """Sender side: 0, 1, 2, ... wrapping at 65536."""

    def __init__(self, start: int = 0) -> None:
        self._next = start % SEQ_MOD

    def next(self) -> int:
        value = self._next
        self._next = (self._next + 1) % SEQ_MOD
        return value


class SeqTracker:
    """Receiver side: accept a sequence number only if it is newer than the last accepted one.

    'Newer' means 1..32767 steps ahead modulo 65536, so a lost message (gap) is fine but a
    duplicate, a late (out-of-order) message or a stale replay is rejected. The very first message
    after reset() is always accepted."""

    def __init__(self) -> None:
        self._last: int | None = None

    @property
    def last(self) -> int | None:
        return self._last

    def accept(self, seq: int) -> bool:
        if self._last is not None:
            delta = (seq - self._last) % SEQ_MOD
            if not 1 <= delta < SEQ_MOD // 2:
                return False
        self._last = seq
        return True

    def reset(self) -> None:
        self._last = None
