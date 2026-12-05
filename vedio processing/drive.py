"""Self-driving test program: webcam + YOLO + ultrasonic sensors -> direction -> servo presses on the remote.

    python drive.py            DRY RUN  Camera + YOLO + the real ESP32 sensors. Shows what it WOULD do.
                               Never arms and never sends a drive command.
    python drive.py --sim      SIMULATOR  Same, but the car is fake (no hardware needed). Test the whole flow here first.
    python drive.py --live     LIVE  Can arm and drive the REAL car. Car lifted, e-stop in your hand, first.

Keys (click the video window first, the keys only work while it has focus):
    A      arm the ESP32               (live / sim only)
    G      start driving / pause       (needs ARMED; driving stops by itself after --max-seconds)
    SPACE  EMERGENCY STOP + disarm     Q or ESC  quit (disarms)
    1 5 2 3 4   simulator only: put/remove an obstacle  front 150 cm, front 70 cm, left, right, back

The physical e-stop on the battery line is the real emergency stop. SPACE only works while this window has focus.
See firmware\\dashboard\\ and stage3\\ for the hardware checks that must pass before --live.
"""
from __future__ import annotations

import argparse
import sys
import time

import cv2
import numpy as np

import config
from analysis.frame_quality import check_frame_quality
from analysis.obstacle_analyzer import analyze
from analysis.region_analyzer import draw_regions, resize_frame
from camera.webcam import CameraError, FrameDropped, Webcam
from control.autopilot import Autopilot
from control.driver import ARMED, ARMING, DISARMED, DRIVING, FAULT, Driver
from decision.direction_engine import DirectionEngine
from detection.object_detector import ModelLoadError, ObjectDetector
from visualization.dashboard import draw_decision, draw_objects, draw_region_status

MODE_COLORS = {DISARMED: (90, 90, 90), ARMING: (0, 140, 255), ARMED: (0, 160, 0), DRIVING: (0, 0, 200), FAULT: (0, 0, 255)}


def find_esp32_port() -> str | None:
    from serial.tools import list_ports
    for pt in list_ports.comports():
        text = f"{pt.description} {pt.manufacturer} {pt.hwid}".upper()
        if "BLUETOOTH" in text:
            continue
        if pt.vid in (0x10C4, 0x1A86, 0x0403, 0x303A) or any(k in text for k in ("CP210", "CH340", "CH910", "FTDI")):
            return pt.device
    return None


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Camera + ultrasonic self-driving test (dry run by default)")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--live", action="store_true", help="REAL car: allow arming and driving")
    g.add_argument("--sim", action="store_true", help="simulated car, no hardware")
    ap.add_argument("--port", help="serial port (default: auto-detect the ESP32)")
    ap.add_argument("--camera", type=int, default=config.CAMERA_INDEX)
    ap.add_argument("--max-seconds", type=float, default=20.0, help="a driving session stops and disarms after this long")
    ap.add_argument("--frames", type=int, default=0, help="quit after this many frames (0 = run until quit; for tests)")
    ap.add_argument("--no-window", action="store_true", help="no video window (for automated tests)")
    ap.add_argument("--autostart", action="store_true", help="SIMULATOR ONLY: arm and start by itself (automated tests)")
    args = ap.parse_args()
    if args.autostart and not args.sim:
        ap.error("--autostart is only allowed with --sim (the real car is never armed automatically)")
    return args


def draw_panel(width: int, drv: Driver, runmode: str, decision, car) -> np.ndarray:
    h = 128
    panel = np.zeros((h, width, 3), np.uint8)
    panel[:] = (28, 28, 28)
    font = cv2.FONT_HERSHEY_SIMPLEX

    def put(y, text, color=(230, 230, 230), scale=0.5):
        cv2.putText(panel, text, (8, y), font, scale, color, 1, cv2.LINE_AA)

    cv2.rectangle(panel, (0, 0), (width, 22), MODE_COLORS.get(drv.mode, (90, 90, 90)), -1)
    put(16, f"[{runmode}] {drv.mode}   {drv.message}"[:110], (255, 255, 255))
    t, us = drv.tel, drv.us
    if t is None or us is None:
        put(42, "ESP32: NO TELEMETRY (cable, port, firmware?)", (80, 80, 255))
    else:
        veto = ",".join(n for b, n in ((1, "front"), (2, "left"), (4, "right"), (8, "back"), (16, "hall"), (32, "rail"), (64, "gyro")) if t.veto & b) or "none"
        put(42, f"ultrasonic cm  F {us.front}  L {us.left}  R {us.right}  B {us.back}    ESP32 {t.state}  yaw {t.yaw / 10:.1f}  veto: {veto}")
    pl = drv.plan
    if pl is not None:
        put(64, f"camera {decision.direction}  ->  plan {pl.action}" + (f"  heading {pl.heading_deg:.0f}" if pl.go else "") + f"  | {pl.reason}"[:80],
            (120, 255, 120) if pl.go else (120, 200, 255))
    put(84, f"sent: {drv.last_sent}")
    if car is not None:
        b = car.buttons
        put(104, "servos pressing:  " + "  ".join(f"[{n}]" if getattr(b, k) else f" {n} " for n, k in (("FWD", "forward"), ("BACK", "back"), ("LEFT", "left"), ("RIGHT", "right"))), (0, 220, 255))
        put(122, "A arm | G go/pause | SPACE stop | Q quit | 1 front150 5 front70 2 left 3 right 4 back", (170, 170, 170), 0.42)
    else:
        put(122, "A arm | G go/pause | SPACE emergency stop | Q quit   (click the video window first)", (170, 170, 170), 0.45)
    return panel


def main() -> int:
    args = parse_args()
    runmode = "LIVE" if args.live else ("SIM" if args.sim else "DRY RUN")

    car = None
    if args.sim:
        from control.sim_car import SimCar
        car = SimCar()
        link = car.link()
    else:
        from control.esp32_link import Esp32Link
        from control.transport import serial_factory
        port = args.port or find_esp32_port()
        if port is None:
            print("WARNING: no ESP32 serial port found; continuing with camera only (no telemetry).")
            port = "COM_NOT_FOUND"
        else:
            print(f"ESP32 port: {port}")
        link = Esp32Link(serial_factory(port))
    link.start()

    try:
        cam = Webcam(index=args.camera).open()
    except CameraError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        link.close()
        return 1
    try:
        print(f"Loading model {config.MODEL_NAME} ...")
        detector = ObjectDetector()
        detector.warmup()
    except ModelLoadError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        cam.release()
        link.close()
        return 1

    engine = DirectionEngine()
    driver = Driver(link, Autopilot(), live=args.live or args.sim, max_drive_s=args.max_seconds)
    print(f"Mode: {runmode}. " + ("Click the window, press A to arm, then G to drive." if (args.live or args.sim)
                                  else "Dry run: nothing will be armed or driven."))
    detections = []
    frame_n, last_msg, last_log = 0, "", 0.0
    try:
        while True:
            try:
                frame = cam.read()
            except FrameDropped:
                continue
            if car is not None:
                car.pump()
            processed = resize_frame(frame)
            detections = detector.detect(processed)
            display = processed.copy()
            draw_regions(display)
            result = analyze(detections, display.shape[1], display.shape[0])
            draw_objects(display, result.objects)
            draw_region_status(display, result)
            frame_ok, note = check_frame_quality(processed)
            decision = engine.update(result.regions, frame_ok, note)
            draw_decision(display, decision)

            driver.tick(decision.direction)
            frame_n += 1
            if args.autostart and frame_n > 40:                       # simulator self-test only
                if driver.mode == DISARMED:
                    driver.request_arm()
                elif driver.mode == ARMED:
                    driver.request_go()

            now = time.monotonic()
            if driver.message != last_msg or now - last_log > 2.0:
                last_msg, last_log = driver.message, now
                us = driver.us
                print(f"[{runmode}] {driver.mode:8} cam={decision.direction:9} plan={driver.plan.action if driver.plan else '-':8} "
                      + (f"F{us.front} L{us.left} R{us.right} B{us.back} " if us else "no-telemetry ")
                      + f"| {driver.message}")

            if not args.no_window:
                cv2.imshow("Drive test", np.vstack([display, draw_panel(display.shape[1], driver, runmode, decision, car)]))
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break
                if key == 32:
                    driver.emergency()
                elif key in (ord("a"), ord("A")):
                    driver.request_arm()
                elif key in (ord("g"), ord("G")):
                    driver.request_go()
                elif car is not None and key in (ord("1"), ord("5"), ord("2"), ord("3"), ord("4")):
                    side, cm = {"1": ("front", 150), "5": ("front", 70), "2": ("left", 25), "3": ("right", 25), "4": ("back", 30)}[chr(key)]
                    car.toggle(side, cm)
                if cv2.getWindowProperty("Drive test", cv2.WND_PROP_VISIBLE) < 1:
                    break
            if args.frames and frame_n >= args.frames:
                break
    except CameraError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Interrupted.")
    finally:
        if driver.live:
            driver.emergency("Quit: stop + disarm sent.")
        cam.release()
        link.close()
        cv2.destroyAllWindows()
        print("Stopped. Car disarmed." if driver.live else "Stopped.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
