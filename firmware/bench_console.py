"""Bench console for the car firmware: talks the real laptop protocol, so you never type checksums.

Run from the project folder, with the project's own Python:
    cd "D:\\autonomus project\\vedio processing"
    .\\.venv\\Scripts\\python.exe "..\\firmware\\bench_console.py" COM7

Close the Arduino Serial Monitor first (only one program can open the port).
Commands (type, then Enter):
    arm / disarm         arm needs: gyro calibrated, rail present, PCA9685 found. Disarm stops everything
    s                    stop now
    f 2 | b 2 | l 2 | r 2    press forward/back/left/right for 2 seconds (manual bench command)
    d 90 3               drive towards heading 90 deg (ESP32 yaw frame) for 3 seconds
    q                    disarm and quit
A status line (state, yaw, distances, veto, GPS) prints once a second.
"""
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "vedio processing"))
import serial  # noqa: E402
from control import protocol as p  # noqa: E402

VETO_NAMES = ((p.VETO_FRONT, "front"), (p.VETO_LEFT, "left"), (p.VETO_RIGHT, "right"), (p.VETO_BACK, "back"),
              (p.VETO_HALL, "hall"), (p.VETO_ESTOP, "rail/e-stop"), (p.VETO_GYRO, "gyro"))

port = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else "COM7", 115200, timeout=0.1)
seq = p.SeqCounter()
latest_t = None
latest_g = None
bad_lines = 0
stop_reader = False


def reader() -> None:
    global latest_t, latest_g, bad_lines
    framer = p.LineFramer()
    while not stop_reader:
        data = port.read(256)
        for line in framer.feed(data):
            try:
                msg = p.decode_line(line)
            except p.ProtocolError:
                bad_lines += 1
                continue
            if isinstance(msg, p.Telemetry):
                latest_t = msg
            elif isinstance(msg, p.Gps):
                latest_g = msg


def send(payload: str) -> None:
    port.write(p.frame(payload))


def status() -> str:
    t, g = latest_t, latest_g
    if t is None:
        return f"no telemetry yet (bad lines: {bad_lines}). Is the firmware uploaded and the port right?"
    veto = ",".join(n for bit, n in VETO_NAMES if t.veto & bit) or "none"
    s = (f"{t.state:8s} yaw={t.yaw / 10:7.1f} rate={t.rate / 10:6.1f} odo={t.odo}mm "
         f"F/L/R/B={t.front}/{t.left}/{t.right}/{t.back}cm veto={veto}")
    if g is not None:
        s += (f" | GPS fix={g.fix} sats={g.sats} lat={g.lat / 1e7:.6f} lon={g.lon / 1e7:.6f}" if g.fix
              else " | GPS no fix")
    return s


def printer() -> None:
    while not stop_reader:
        print(status())
        time.sleep(1.0)


def hold(kind: str, arg: str, secs: float) -> None:
    end = time.time() + secs
    while time.time() < end:
        if kind == "M":
            send(f"M,{seq.next()},{arg}")
        else:
            send(f"D,{seq.next()},{int(round(float(arg) * 10))},50,300")
        time.sleep(0.1)
    send("S")


threading.Thread(target=reader, daemon=True).start()
threading.Thread(target=printer, daemon=True).start()
send("DISARM")
print(__doc__)
try:
    while True:
        parts = input().strip().lower().split()
        if not parts:
            continue
        c = parts[0]
        if c == "q":
            break
        elif c == "arm":
            send("ARM")
        elif c == "disarm":
            send("DISARM")
        elif c == "s":
            send("S")
        elif c in ("f", "b", "l", "r"):
            hold("M", c.upper(), float(parts[1]) if len(parts) > 1 else 1.0)
        elif c == "d" and len(parts) >= 2:
            hold("D", parts[1], float(parts[2]) if len(parts) > 2 else 1.0)
        else:
            print("unknown command; see the list above")
finally:
    send("S")
    send("DISARM")
    stop_reader = True
    time.sleep(0.3)
    port.close()
