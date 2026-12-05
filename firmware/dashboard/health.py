"""Sensor health and navigation-tracking logic for the car dashboard. Pure Python, no I/O, no serial.

It only LOOKS at what the ESP32 reports (T = telemetry 20 Hz, G = GPS 1 Hz). It never sends anything.

A sensor is called OK only when there is evidence, in numbers, that it works:
  - ultrasonic: the distance changed by >= 5 cm while you watched (a hand moved in front of it)
  - gyro:       yaw changed by >= 30 deg (you turned the car by hand)
  - hall:       odometer moved >= 90 mm (one magnet pulse is about 105 mm; you spun the wheel)
  - PCA9685 / MPU-6050 / GPS module: the firmware itself reports they answered (aux bits, see below)
A sensor that is reading but has not yet been moved is "action" (do this), never "ok".

aux bits in the T message (firmware v0.2; the laptop control code does not use aux):
  1 PCA9685 answered on I2C | 2 MPU-6050 answered | 4 gyro calibrated | 8 GPS module sending NMEA
  aux = -1 means an older firmware that does not report this.
"""
from __future__ import annotations

import math
from collections import deque

EARTH_R_M = 6_371_000.0
AUX_PCA, AUX_MPU, AUX_CAL, AUX_GPS = 1, 2, 4, 8
VETO_NAMES = ((1, "front"), (2, "left"), (4, "right"), (8, "back"), (16, "hall"), (32, "rail/e-stop"), (64, "gyro"))

LINK_FRESH_S = 2.0          # telemetry older than this = link lost
LINK_OK_HZ = 10.0           # firmware sends 20 Hz
US_SPAN_CM = 5              # distance must change this much to prove the sensor responds
US_BAD_S = 2.0              # a -1 (no echo) lasting this long = fail
TURN_DEG = 30.0             # yaw change that proves the gyro
HALL_MM = 90                # about one pulse (MM_PER_PULSE 104.7 in the firmware, assumes a 20 cm wheel)
GPS_STALE_S = 3.5           # G arrives every 1 s
NAV_WINDOW_S = 12.0
NAV_MIN_S = 4.0
TOWARD_DEG = 30.0
AWAY_DEG = 120.0


# ---------------------------------------------------------------- geometry
def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R_M * math.asin(min(1.0, math.sqrt(a)))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Compass bearing from point 1 to point 2: 0 = north, 90 = east."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def angle_diff(a: float, b: float) -> float:
    """a - b wrapped to -180..180."""
    return (a - b + 540.0) % 360.0 - 180.0


def parse_latlon(text: str) -> tuple[float, float]:
    """'17.385044, 78.486671' (as copied from Google Maps) or 'lat lon'. Raises ValueError."""
    parts = text.replace(",", " ").split()
    if len(parts) != 2:
        raise ValueError("enter two numbers: latitude, longitude")
    lat, lon = float(parts[0]), float(parts[1])
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("latitude must be -90..90 and longitude -180..180")
    return lat, lon


def _row(rid, name, pins, status, detail, how=""):
    return {"id": rid, "name": name, "pins": pins, "status": status, "detail": detail, "how": how}


class Monitor:
    def __init__(self) -> None:
        self.times: deque[float] = deque(maxlen=100)
        self.t = None
        self.t_at: float | None = None
        self.g = None
        self.g_at: float | None = None
        self.track: deque[tuple[float, float, float]] = deque(maxlen=900)   # (time, lat, lon) of fixes
        self.target: tuple[float, float, float] | None = None               # lat, lon, radius m
        self.bad_lines = 0
        self.reset_checks()

    # ------------------------------------------------------------ evidence
    def reset_checks(self) -> None:
        self.us_min = [None] * 4
        self.us_max = [None] * 4
        self.us_bad_since: list[float | None] = [None] * 4
        self.yaw_min = self.yaw_max = None
        self.odo_min = self.odo_max = None
        self.rail_low_seen = False

    def feed_t(self, t, now: float) -> None:
        self.t, self.t_at = t, now
        self.times.append(now)
        for i, v in enumerate((t.front, t.left, t.right, t.back)):
            if v < 0:
                if self.us_bad_since[i] is None:
                    self.us_bad_since[i] = now
            else:
                self.us_bad_since[i] = None
                self.us_min[i] = v if self.us_min[i] is None else min(self.us_min[i], v)
                self.us_max[i] = v if self.us_max[i] is None else max(self.us_max[i], v)
        yaw = t.yaw / 10.0
        self.yaw_min = yaw if self.yaw_min is None else min(self.yaw_min, yaw)
        self.yaw_max = yaw if self.yaw_max is None else max(self.yaw_max, yaw)
        self.odo_min = t.odo if self.odo_min is None else min(self.odo_min, t.odo)
        self.odo_max = t.odo if self.odo_max is None else max(self.odo_max, t.odo)
        if t.veto & 32:
            self.rail_low_seen = True

    def feed_g(self, g, now: float) -> None:
        self.g, self.g_at = g, now
        if g.fix > 0 and (g.lat or g.lon):
            self.track.append((now, g.lat / 1e7, g.lon / 1e7))

    def set_target(self, lat: float, lon: float, radius_m: float = 3.0) -> None:
        self.target = (lat, lon, max(0.5, radius_m))

    def clear_target(self) -> None:
        self.target = None

    # ------------------------------------------------------------ helpers
    def hz(self, now: float) -> float:
        return sum(1 for x in self.times if now - x <= LINK_FRESH_S) / LINK_FRESH_S

    def _fresh(self, now: float) -> bool:
        return self.t is not None and self.t_at is not None and (now - self.t_at) <= LINK_FRESH_S

    # ------------------------------------------------------------ sensor rows
    def sensors(self, now: float) -> list[dict]:
        rows = []
        t = self.t
        if not self._fresh(now):
            if self.t is None:
                msg = "No telemetry received yet. Check: USB cable, correct COM port, car_firmware uploaded, Arduino Serial Monitor closed."
                if self.bad_lines:
                    msg += f" {self.bad_lines} garbled lines seen (wrong sketch or baud rate)."
            else:
                msg = f"No telemetry for {now - self.t_at:.1f} s. Cable unplugged, ESP32 reset, or port taken by another program."
            rows.append(_row("link", "ESP32 USB link", "USB / 115200 baud", "fail", msg))
            for rid, name, pins in self._catalog():
                rows.append(_row(rid, name, pins, "unknown", "No data from the ESP32."))
            return rows

        hz = self.hz(now)
        detail = f"{hz:.0f} telemetry messages per second (firmware sends 20). {self.bad_lines} garbled lines so far."
        rows.append(_row("link", "ESP32 USB link", "USB / 115200 baud", "ok" if hz >= LINK_OK_HZ else "fail", detail,
                         "" if hz >= LINK_OK_HZ else "Link is slow or noisy: try another USB cable or port."))

        fault = t.state == "FAULT"
        veto = ", ".join(n for b, n in VETO_NAMES if t.veto & b) or "none"
        if fault:
            rows.append(_row("state", "Firmware state", "-", "fail", f"FAULT. Blocking now: {veto}.",
                             "Disarm (power-cycle the ESP32) after fixing the cause."))
        else:
            extra = " Servos are being commanded to press buttons." if t.state == "DRIVING" else ""
            rows.append(_row("state", "Firmware state", "-", "ok", f"{t.state}. Blocking now: {veto}.{extra}"))

        aux = t.aux if t.aux >= 0 else None
        old = "Firmware does not report this: upload car_firmware v0.2."

        # PCA9685
        if aux is None:
            rows.append(_row("pca", "PCA9685 servo driver", "I2C 0x40 (SDA 18, SCL 19)", "unknown", old))
        elif aux & AUX_PCA:
            rows.append(_row("pca", "PCA9685 servo driver", "I2C 0x40 (SDA 18, SCL 19)", "ok",
                             "Answered on I2C at 0x40. (This does not move any servo; test servos with the servo test sketch.)"))
        else:
            rows.append(_row("pca", "PCA9685 servo driver", "I2C 0x40 (SDA 18, SCL 19)", "fail",
                             "No answer at I2C 0x40.", "Check SDA GPIO18, SCL GPIO19, 3V3 to PCA VCC, GND. Reboot the ESP32 after fixing."))

        # gyro
        gy = "MPU-6050 gyro"
        gp = "I2C 0x68 (SDA 18, SCL 19)"
        yaw = t.yaw / 10.0
        span = (self.yaw_max - self.yaw_min) if self.yaw_min is not None else 0.0
        if aux is not None and not (aux & AUX_MPU):
            rows.append(_row("mpu", gy, gp, "fail", "No answer at I2C 0x68.",
                             "Check GY-521 wiring: SDA GPIO18, SCL GPIO19, 3V3, GND. Reboot the ESP32 after fixing."))
        elif t.veto & 64:
            rows.append(_row("mpu", gy, gp, "fail", "Gyro fault reported (dropout, stuck, or implausible rate).",
                             "Check the GY-521 wiring and keep the car still while the ESP32 boots."))
        elif aux is not None and not (aux & AUX_CAL):
            rows.append(_row("mpu", gy, gp, "wait", "Answered; calibrating. Keep the car completely still (about 1 s)."))
        elif span >= TURN_DEG:
            rows.append(_row("mpu", gy, gp, "ok", f"Yaw changed by {span:.0f} deg while you watched; now {yaw:.1f} deg, rate {t.rate / 10:.1f} deg/s."))
        else:
            rows.append(_row("mpu", gy, gp, "action", f"Calibrated; yaw {yaw:.1f} deg, rate {t.rate / 10:.1f} deg/s. Not yet proven to respond.",
                             f"Turn the car by hand by at least {TURN_DEG:.0f} deg (clockwise should make yaw rise). Seen so far: {span:.0f} deg."))

        # rail sense
        rp = "GPIO39 via 1k/2k divider"
        if t.veto & 32:
            rows.append(_row("rail", "5 V rail sense (e-stop)", rp, "action",
                             "Rail NOT sensed. Normal with USB only. With the battery chain on, this means the buck is off, the e-stop is pressed, or the divider is wrong.",
                             "Switch the battery chain on and release the e-stop."))
        else:
            seen = " An e-stop press was seen earlier." if self.rail_low_seen else ""
            rows.append(_row("rail", "5 V rail sense (e-stop)", rp, "ok", "Rail sensed high (buck on, e-stop released)." + seen))

        # ultrasonics
        names = (("us_f", "Ultrasonic FRONT", "TRIG 21, ECHO 34"), ("us_l", "Ultrasonic LEFT", "TRIG 22, ECHO 35"),
                 ("us_r", "Ultrasonic RIGHT", "TRIG 23, ECHO 32"), ("us_b", "Ultrasonic BACK", "TRIG 25, ECHO 33"))
        vals = (t.front, t.left, t.right, t.back)
        for i, (rid, name, pins) in enumerate(names):
            v = vals[i]
            if v < 0:
                since = self.us_bad_since[i]
                if since is not None and now - since >= US_BAD_S:
                    rows.append(_row(rid, name, pins, "fail", f"No echo (-1) for {now - since:.0f} s.",
                                     "Check TRIG/ECHO wires, sensor 5 V and GND, and the 1k/2k divider on ECHO."))
                else:
                    rows.append(_row(rid, name, pins, "wait", "No valid reading yet (warming up)."))
                continue
            lo, hi = self.us_min[i], self.us_max[i]
            span_cm = (hi - lo) if lo is not None else 0
            shown = f"{v} cm" if v < 999 else "999 (nothing in range)"
            if span_cm >= US_SPAN_CM:
                rows.append(_row(rid, name, pins, "ok", f"Reads {shown}; changed from {lo} to {hi} cm while you watched."))
            else:
                rows.append(_row(rid, name, pins, "action", f"Reads {shown}; not yet seen changing.",
                                 f"Move a hand slowly in front of this sensor (range 5-100 cm). Need a change of {US_SPAN_CM} cm."))

        # hall
        moved = (self.odo_max - self.odo_min) if self.odo_min is not None else 0
        hp = "GPIO27"
        if t.veto & 16:
            rows.append(_row("hall", "Hall wheel sensor", hp, "fail", "Forward was pressed but no wheel pulses arrived.",
                             "Check the Hall module wiring and magnet gap (a few mm)."))
        elif moved >= HALL_MM:
            rows.append(_row("hall", "Hall wheel sensor", hp, "ok", f"Odometer moved {moved:.0f} mm (about {moved / 104.7:.0f} pulses); now {t.odo} mm."))
        else:
            rows.append(_row("hall", "Hall wheel sensor", hp, "action", f"Odometer {t.odo} mm; no pulses seen yet.",
                             "Spin the drive wheel by hand through at least one magnet."))

        # gps
        rows.append(self._gps_row(now, aux))
        return rows

    @staticmethod
    def _catalog():
        return (("state", "Firmware state", "-"), ("pca", "PCA9685 servo driver", "I2C 0x40"), ("mpu", "MPU-6050 gyro", "I2C 0x68"),
                ("rail", "5 V rail sense (e-stop)", "GPIO39"), ("us_f", "Ultrasonic FRONT", "TRIG 21, ECHO 34"),
                ("us_l", "Ultrasonic LEFT", "TRIG 22, ECHO 35"), ("us_r", "Ultrasonic RIGHT", "TRIG 23, ECHO 32"),
                ("us_b", "Ultrasonic BACK", "TRIG 25, ECHO 33"), ("hall", "Hall wheel sensor", "GPIO27"),
                ("gps", "GPS module", "RX 16, TX 17"))

    def _gps_row(self, now: float, aux) -> dict:
        pins = "GPS TX -> GPIO16"
        g = self.g
        if g is None or self.g_at is None or now - self.g_at > GPS_STALE_S:
            return _row("gps", "GPS module", pins, "fail", "No G messages from the ESP32.", "Firmware not running the v0.2 sketch, or link problem.")
        talking = None if aux is None else bool(aux & AUX_GPS)
        if talking is False:
            return _row("gps", "GPS module", pins, "fail", "ESP32 receives no NMEA text from the GPS module.",
                        "Check GPS TX -> GPIO16, GPS VCC and GND, 9600 baud module. Run stage3\\sketches\\gps_test to see raw text.")
        if g.fix == 0:
            who = "GPS module is talking" if talking else "No fix reported (cannot tell if the module is talking: old firmware)"
            return _row("gps", "GPS module", pins, "wait", f"{who}; no fix yet. Seen {g.sats} satellites.",
                        "Take it outdoors with a clear sky. The first fix can take several minutes.")
        hd = "unknown" if g.hdop >= 9999 else f"{g.hdop / 100:.2f}"
        return _row("gps", "GPS module", pins, "ok", f"Fix {g.fix}, {g.sats} satellites, HDOP {hd}, {g.lat / 1e7:.6f}, {g.lon / 1e7:.6f}.")

    # ------------------------------------------------------------ navigation
    def nav(self, now: float) -> dict:
        tg = self.target
        if tg is None:
            return {"state": "no_target", "message": "Set a target to start tracking."}
        out = {"target": {"lat": tg[0], "lon": tg[1], "radius": tg[2]}}
        g = self.g
        if g is None or self.g_at is None or now - self.g_at > GPS_STALE_S:
            return {**out, "state": "no_gps", "message": "No GPS data from the ESP32."}
        if g.fix == 0 or not (g.lat or g.lon):
            return {**out, "state": "no_fix", "message": f"No GPS fix yet ({g.sats} satellites). Go outdoors and wait."}
        lat, lon = g.lat / 1e7, g.lon / 1e7
        dist = haversine_m(lat, lon, tg[0], tg[1])
        brg = bearing_deg(lat, lon, tg[0], tg[1])
        hdop = None if g.hdop >= 9999 else g.hdop / 100.0
        out.update({"lat": lat, "lon": lon, "distance_m": dist, "bearing_deg": brg, "hdop": hdop,
                    "cog_deg": None if g.cog < 0 else g.cog / 10.0, "speed_mps": g.sog / 1000.0})
        if dist <= tg[2]:
            return {**out, "state": "arrived", "message": f"Arrived: {dist:.1f} m from the target (radius {tg[2]:.0f} m)."}
        pts = [p for p in self.track if now - p[0] <= NAV_WINDOW_S]
        if len(pts) < 2 or pts[-1][0] - pts[0][0] < NAV_MIN_S:
            return {**out, "state": "collecting", "message": f"{dist:.0f} m to go, bearing {brg:.0f} deg. Collecting movement (needs about {NAV_MIN_S:.0f} s of fixes)."}
        dt = pts[-1][0] - pts[0][0]
        moved = haversine_m(pts[0][1], pts[0][2], pts[-1][1], pts[-1][2])
        floor = max(2.0, 2.5 * (hdop or 1.0))
        if moved < floor:
            return {**out, "state": "stationary", "moved_m": moved,
                    "message": f"{dist:.0f} m to go. Not moving: {moved:.1f} m in {dt:.0f} s (GPS noise is about {floor:.1f} m)."}
        track_brg = bearing_deg(pts[0][1], pts[0][2], pts[-1][1], pts[-1][2])
        err = angle_diff(track_brg, brg)
        closing = haversine_m(pts[0][1], pts[0][2], tg[0], tg[1]) - dist
        out.update({"moved_m": moved, "track_bearing_deg": track_brg, "heading_error_deg": err,
                    "closing_mps": closing / dt, "ground_speed_mps": moved / dt})
        if abs(err) <= TOWARD_DEG:
            state, word = "toward", "Heading TOWARD the target"
        elif abs(err) >= AWAY_DEG:
            state, word = "away", "Moving AWAY from the target"
        else:
            state, word = "sideways", "Moving ACROSS the target direction"
        side = "" if abs(err) <= 5 else (f", target is {'left' if err > 0 else 'right'} of the travel direction by {abs(err):.0f} deg")
        return {**out, "state": state,
                "message": f"{word}: {dist:.0f} m to go, closing at {closing / dt:+.2f} m/s, travel bearing {track_brg:.0f} deg vs target {brg:.0f} deg{side}."}

    # ------------------------------------------------------------ snapshot
    def snapshot(self, now: float) -> dict:
        rows = self.sensors(now)
        counts = {k: 0 for k in ("ok", "action", "wait", "fail", "unknown")}
        for r in rows:
            counts[r["status"]] += 1
        t = self.t if self._fresh(now) else None
        values = None
        if t is not None:
            values = {"state": t.state, "yaw": t.yaw / 10.0, "rate": t.rate / 10.0, "odo": t.odo, "speed": t.speed,
                      "front": t.front, "left": t.left, "right": t.right, "back": t.back,
                      "veto": [n for b, n in VETO_NAMES if t.veto & b], "aux": t.aux, "hz": self.hz(now)}
        gps = None
        if self.g is not None and self.g_at is not None and now - self.g_at <= GPS_STALE_S:
            g = self.g
            gps = {"fix": g.fix, "sats": g.sats, "hdop": None if g.hdop >= 9999 else g.hdop / 100.0,
                   "lat": g.lat / 1e7 if g.fix else None, "lon": g.lon / 1e7 if g.fix else None,
                   "cog": None if g.cog < 0 else g.cog / 10.0, "speed_mps": g.sog / 1000.0}
        pts = list(self.track)[-300:]
        return {"sensors": rows, "summary": counts, "values": values, "gps": gps, "nav": self.nav(now),
                "track": [[round(p[1], 7), round(p[2], 7)] for p in pts]}

    def report(self, now: float, stamp: str) -> str:
        snap = self.snapshot(now)
        lines = [f"Sensor check report {stamp}", ""]
        for r in snap["sensors"]:
            lines.append(f"{r['status'].upper():8s} {r['name']} [{r['pins']}]: {r['detail']}")
        s = snap["summary"]
        lines += ["", f"ok={s['ok']} action={s['action']} wait={s['wait']} fail={s['fail']} unknown={s['unknown']}"]
        n = snap["nav"]
        if n.get("state") not in ("no_target", None):
            lines += ["", f"Navigation: {n['message']}"]
        return "\n".join(lines)
