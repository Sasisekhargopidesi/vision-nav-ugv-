"""Live webcam obstacle detection with a direction recommendation and spoken guidance.

Keys: Q / ESC = quit, M = mute / unmute speech.
ADVISORY ONLY - this program never controls any hardware.
"""
from __future__ import annotations

import argparse
import sys
import time

import cv2

import config
from analysis.frame_quality import check_frame_quality
from analysis.obstacle_analyzer import analyze
from analysis.region_analyzer import draw_regions, resize_frame
from audio.announcer import Announcer
from audio.speaker import Speaker
from camera.webcam import CameraError, Webcam, list_cameras, FrameDropped
from decision.direction_engine import DirectionEngine
from detection.object_detector import Detection, ModelLoadError, ObjectDetector
from visualization.dashboard import draw_decision, draw_objects, draw_region_status


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Webcam obstacle detection (Phase 1: live feed)")
    p.add_argument("--camera", type=int, default=config.CAMERA_INDEX, help="camera index (0, 1, 2...)")
    p.add_argument("--list", action="store_true", help="list working camera indexes and exit")
    p.add_argument("--no-detect", action="store_true", help="live feed only, skip YOLO (no decisions, no speech)")
    p.add_argument("--no-speech", action="store_true", help="do not speak the decisions")
    return p.parse_args()


def draw_overlay(frame, fps: float, resolution: tuple[int, int], cam_index: int,
                 speech_state: str = "OFF") -> None:
    """Draw FPS / resolution text onto the frame (in place - caller passes a copy if needed)."""
    lines = [
        f"FPS: {fps:5.1f}",
        f"Resolution: {resolution[0]}x{resolution[1]}",
        f"Camera index: {cam_index}",
        f"Speech: {speech_state}  (M)",
        "Q / ESC: quit",
    ]
    # Dark backing box so the text is readable on any background.
    # (A thick outline drawn under the text misaligned with it, so we use a box instead.)
    box_h = 12 + len(lines) * 24
    cv2.rectangle(frame, (4, 4), (260, box_h), (0, 0, 0), thickness=-1)
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (10, 24 + i * 24), cv2.FONT_HERSHEY_SIMPLEX,
                    config.OVERLAY_FONT_SCALE, config.OVERLAY_COLOR, 1, cv2.LINE_AA)


def main() -> int:
    args = parse_args()

    if args.list:
        cams = list_cameras()
        if not cams:
            print("No working cameras found.")
            return 1
        for c in cams:
            print(f"  index {c['index']}: {c['width']}x{c['height']}")
        return 0

    try:
        cam = Webcam(index=args.camera).open()
    except CameraError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    print(f"Camera {args.camera} opened at {cam.resolution[0]}x{cam.resolution[1]}. Press Q or ESC to quit.")

    # Load the detector (first run downloads ~5 MB of model weights).
    detector = None
    if not args.no_detect:
        try:
            print(f"Loading model {config.MODEL_NAME} ...")
            detector = ObjectDetector()
            detector.warmup()
        except ModelLoadError as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            cam.release()
            return 1
    detections: list[Detection] = []
    frame_count = 0

    # Phase 5: decision engine + speech (speech runs on its own thread, so the video never waits for it)
    engine = DirectionEngine()
    announcer = Announcer()
    speaker = Speaker(enabled=config.SPEECH_ENABLED and not args.no_speech and detector is not None)
    if speaker.start():
        print("Speech ready. Press M to mute / unmute.")
    last_direction = None

    fps = 0.0
    prev = time.perf_counter()
    try:
        while True:
            try:
                frame = cam.read()
            except FrameDropped:
                continue  # one dropped frame - just retry

            # FPS: exponentially smoothed so the number is readable
            now = time.perf_counter()
            inst = 1.0 / max(now - prev, 1e-6)
            prev = now
            fps = inst if fps == 0.0 else config.FPS_SMOOTHING * fps + (1 - config.FPS_SMOOTHING) * inst

            processed = resize_frame(frame)  # resized copy; `frame` itself stays untouched

            # Phase 3: run YOLO on every Nth frame; in between, reuse the last result.
            if detector is not None and frame_count % config.DETECT_EVERY_N_FRAMES == 0:
                detections = detector.detect(processed)  # detect on the CLEAN frame (before drawing)
            frame_count += 1

            display = processed.copy()     # draw on a copy so `processed` stays clean
            draw_regions(display)          # vertical dividers + LEFT / CENTRE / RIGHT labels
            result = analyze(detections, display.shape[1], display.shape[0])  # Phase 4
            draw_objects(display, result.objects)
            draw_region_status(display, result)

            # Phase 5: one decision per frame (smoothed over time), plus a spoken announcement when due
            if detector is None:
                frame_ok, note = False, "Detection is off"
            else:
                frame_ok, note = check_frame_quality(processed)
            decision = engine.update(result.regions, frame_ok, note)
            draw_decision(display, decision)
            if decision.direction != last_direction:
                print(f"[decision] {decision.direction:9} conf={decision.confidence:.2f}  {decision.reason}")
                last_direction = decision.direction
            text = announcer.update(decision, result.regions)
            if text:
                print(f"[speak] {text}")
                speaker.say(text)

            speech_state = "OFF" if not speaker.available else ("MUTED" if speaker.muted else "ON")
            draw_overlay(display, fps, cam.resolution, args.camera, speech_state)
            cv2.imshow(config.WINDOW_NAME, display)

            key = cv2.waitKey(1) & 0xFF
            if key in config.QUIT_KEYS:
                break
            if key in (ord("m"), ord("M")):
                muted = speaker.toggle_mute()
                print(f"Speech {'muted' if muted else 'unmuted'}.")
            # Window closed with the X button
            if cv2.getWindowProperty(config.WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                break
    except CameraError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Interrupted.")
    finally:
        speaker.close()
        cam.release()
        cv2.destroyAllWindows()
        print("Camera released.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
