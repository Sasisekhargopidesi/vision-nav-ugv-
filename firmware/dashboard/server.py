"""Car dashboard server: reads the ESP32 over USB and shows sensor health + progress towards a GPS target.

    cd "D:\\autonomus project\\vedio processing"
    .\\.venv\\Scripts\\python.exe "..\\firmware\\dashboard\\server.py"            (auto-detects the ESP32 port)
    .\\.venv\\Scripts\\python.exe "..\\firmware\\dashboard\\server.py" COM7
    .\\.venv\\Scripts\\python.exe "..\\firmware\\dashboard\\server.py" --demo      (fake car, no hardware needed)
    then open http://127.0.0.1:8765 in a browser.

READ-ONLY: this program never writes a command to the ESP32, so it cannot arm it or move the car.
Only one program can hold the serial port: close the Arduino Serial Monitor and bench_console.py first.
It uses only the standard library plus pyserial and the project's control/protocol.py.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent / "vedio processing"))

import health  # noqa: E402
from control import protocol as p  # noqa: E402

LOCK = threading.Lock()
MON = health.Monitor()
STATUS = {"port": None, "message": "starting", "demo": False}


# ---------------------------------------------------------------- one place that turns bytes into monitor updates
class Ingest:
    def __init__(self) -> None:
        self.framer = p.LineFramer()

    def feed(self, data: bytes) -> None:
        for line in self.framer.feed(data):
            try:
                msg = p.decode_line(line)
            except p.ProtocolError:
                with LOCK:
                    MON.bad_lines += 1
                continue
            now = time.monotonic()
            with LOCK:
                if isinstance(msg, p.Telemetry):
                    MON.feed_t(msg, now)
                elif isinstance(msg, p.Gps):
                    MON.feed_g(msg, now)


# ---------------------------------------------------------------- real serial port
def find_esp32_port() -> str | None:
    from serial.tools import list_ports
    for pt in list_ports.comports():
        text = f"{pt.description} {pt.manufacturer} {pt.hwid}".upper()
        if "BLUETOOTH" in text:
            continue
        if pt.vid in (0x10C4, 0x1A86, 0x0403, 0x303A) or any(k in text for k in ("CP210", "CH340", "CH910", "FTDI", "USB SERIAL")):
            return pt.device
    return None


class SerialSource(threading.Thread):
    def __init__(self, wanted: str | None) -> None:
        super().__init__(daemon=True)
        self.wanted = wanted          # None = auto
        self.reconnect = threading.Event()
        self.stop = False

    def choose(self, port: str | None) -> None:
        self.wanted = None if port in (None, "", "auto") else port
        self.reconnect.set()

    def run(self) -> None:
        import serial
        while not self.stop:
            self.reconnect.clear()
            name = self.wanted or find_esp32_port()
            if not name:
                STATUS.update(port=None, message="No ESP32 USB serial port found. Plug the USB cable in (CP210x/CH340 driver installed?).")
                self.reconnect.wait(1.5)
                continue
            try:
                ser = serial.Serial()
                ser.port, ser.baudrate, ser.timeout = name, 115200, 0.1
                ser.dtr = False          # opening the port must not reset the ESP32
                ser.rts = False
                ser.open()
            except Exception as exc:     # noqa: BLE001 - show any open error to the user
                STATUS.update(port=name, message=f"Cannot open {name}: {exc}. Close the Arduino Serial Monitor or other program using it.")
                self.reconnect.wait(2.0)
                continue
            STATUS.update(port=name, message=f"Connected to {name}")
            ing = Ingest()
            try:
                while not self.stop and not self.reconnect.is_set():
                    data = ser.read(512)
                    if data:
                        ing.feed(data)
            except Exception as exc:     # noqa: BLE001 - cable pulled etc.
                STATUS.update(message=f"Lost {name}: {exc}. Retrying...")
                time.sleep(1.0)
            finally:
                try:
                    ser.close()
                except Exception:        # noqa: BLE001
                    pass


# ---------------------------------------------------------------- demo car (no hardware)
DEMO_LAT0, DEMO_LON0 = 17.385000, 78.486000
DEMO_TARGET_NE = (45.0, 60.0)       # metres east, north of the start


def demo_target() -> tuple[float, float]:
    e, n = DEMO_TARGET_NE
    return DEMO_LAT0 + n / 111194.9, DEMO_LON0 + e / (111194.9 * math.cos(math.radians(DEMO_LAT0)))


class DemoSource(threading.Thread):
    """Plays a made-up car through the REAL framing/decoding path. broken=True simulates faults."""

    def __init__(self, broken: bool) -> None:
        super().__init__(daemon=True)
        self.broken = broken
        self.stop = False

    def run(self) -> None:
        STATUS.update(port="DEMO", message="DEMO MODE: fake data, no hardware", demo=True)
        ing = Ingest()
        t0 = time.monotonic()
        next_g = 0.0
        x = y = 0.0                     # metres east / north of the start
        last = 0.0
        tx, ty = DEMO_TARGET_NE
        odo = 0.0
        while not self.stop:
            time.sleep(0.05)
            t = time.monotonic() - t0
            dt, last = t - last, t
            # walk towards the target for 40 s, wander away for 15 s, then head back
            cyc = t % 70.0
            if cyc < 40:
                ang = math.atan2(tx - x, ty - y) + 0.15 * math.sin(t)
            elif cyc < 55:
                ang = math.atan2(tx - x, ty - y) + math.pi * 0.9
            else:
                ang = math.atan2(tx - x, ty - y)
            speed = 1.3 if t > 8 else 0.0
            x += speed * math.sin(ang) * dt
            y += speed * math.cos(ang) * dt
            odo += speed * 1000 * dt if not self.broken else 0
            hand = 25 + 20 * math.sin(t * 1.3) if (t % 14) < 6 else 160
            yaw = (math.degrees(ang) % 360) - 180 if t > 8 else 0.0
            f = -1 if self.broken else int(hand)
            aux = 15 if not self.broken else 1 | 4
            veto = 0 if not self.broken else 32
            ing.feed(p.frame(f"T,{int(t * 1000)},IDLE,{int(yaw * 10)},{int(40 * math.cos(t))},{int(odo)},{int(speed * 1000)},"
                              f"{f},{int(120 + 30 * math.sin(t / 3))},180,{int(80 + 10 * math.sin(t))},{aux},{veto}"))
            if t >= next_g:
                next_g = t + 1.0
                fix = 1 if t > 6 and not self.broken else 0
                lat = DEMO_LAT0 + y / 111194.9
                lon = DEMO_LON0 + x / (111194.9 * math.cos(math.radians(DEMO_LAT0)))
                if fix:
                    ing.feed(p.frame(f"G,{int(t * 1000)},1,9,95,{int(lat * 1e7)},{int(lon * 1e7)},"
                                      f"{int(math.degrees(ang) % 360 * 10) % 3600},{int(speed * 1000)}"))
                else:
                    ing.feed(p.frame(f"G,{int(t * 1000)},0,{0 if self.broken else 3},9999,0,0,-1,0"))


# ---------------------------------------------------------------- HTTP
SOURCE: threading.Thread | None = None


def list_ports_json() -> list[dict]:
    try:
        from serial.tools import list_ports
        return [{"device": pt.device, "description": pt.description} for pt in list_ports.comports()]
    except Exception:  # noqa: BLE001
        return []


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_args) -> None:     # keep the terminal quiet
        pass

    def _send(self, code: int, body: bytes, ctype: str = "application/json") -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj).encode())

    def do_GET(self) -> None:                   # noqa: N802
        if self.path in ("/", "/index.html"):
            self._send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/api/state":
            with LOCK:
                snap = MON.snapshot(time.monotonic())
            snap["status"] = dict(STATUS)
            self._json(snap)
        elif self.path == "/api/ports":
            self._json(list_ports_json())
        elif self.path == "/api/report":
            with LOCK:
                text = MON.report(time.monotonic(), time.strftime("%Y-%m-%d %H:%M:%S"))
            self._send(200, text.encode("utf-8"), "text/plain; charset=utf-8")
        else:
            self._send(404, b'{"error":"not found"}')

    def do_POST(self) -> None:                  # noqa: N802
        try:
            n = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(n) or b"{}")
        except (ValueError, json.JSONDecodeError):
            self._json({"error": "bad request"}, 400)
            return
        if self.path == "/api/target":
            try:
                lat, lon = health.parse_latlon(str(body.get("text", "")))
                radius = float(body.get("radius", 3.0))
            except ValueError as exc:
                self._json({"error": str(exc)}, 400)
                return
            with LOCK:
                MON.set_target(lat, lon, radius)
            self._json({"ok": True})
        elif self.path == "/api/target/clear":
            with LOCK:
                MON.clear_target()
            self._json({"ok": True})
        elif self.path == "/api/reset_checks":
            with LOCK:
                MON.reset_checks()
            self._json({"ok": True})
        elif self.path == "/api/connect":
            if isinstance(SOURCE, SerialSource):
                SOURCE.choose(str(body.get("port", "auto")))
            self._json({"ok": True})
        else:
            self._send(404, b'{"error":"not found"}')


def main() -> None:
    global SOURCE
    ap = argparse.ArgumentParser(description="Car sensor + GPS-progress dashboard (read-only)")
    ap.add_argument("port", nargs="?", help="serial port, e.g. COM7 (default: auto-detect)")
    ap.add_argument("--demo", action="store_true", help="fake car instead of hardware")
    ap.add_argument("--demo-broken", action="store_true", help="fake car with faults (to see what failures look like)")
    ap.add_argument("--http-port", type=int, default=8765)
    args = ap.parse_args()

    if args.demo or args.demo_broken:
        SOURCE = DemoSource(args.demo_broken)
        lat, lon = demo_target()
        MON.set_target(lat, lon, 3.0)
    else:
        SOURCE = SerialSource(args.port)
    SOURCE.start()
    srv = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    print(f"Dashboard: http://127.0.0.1:{args.http_port}   (Ctrl+C to stop). Read-only: it never sends commands to the car.")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        SOURCE.stop = True


if __name__ == "__main__":
    main()
