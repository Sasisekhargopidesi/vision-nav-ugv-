"""Webcam access. This module only talks to the camera; it knows nothing about detection."""
from __future__ import annotations

import cv2
import numpy as np

import config


class CameraError(RuntimeError):
    """Raised when the camera cannot be opened or stops delivering frames."""


def _backend_flag(name: str) -> int:
    """Map the config string to an OpenCV backend constant."""
    return {
        "DSHOW": cv2.CAP_DSHOW,
        "MSMF": cv2.CAP_MSMF,
        "ANY": cv2.CAP_ANY,
    }.get(name.upper(), cv2.CAP_ANY)


def list_cameras(max_index: int = config.CAMERA_SCAN_MAX_INDEX) -> list[dict]:
    """Probe camera indexes 0..max_index-1 and report which ones deliver a frame."""
    found: list[dict] = []
    for idx in range(max_index):
        cap = cv2.VideoCapture(idx, _backend_flag(config.CAMERA_BACKEND))
        if cap.isOpened():
            ok, frame = cap.read()
            if ok and frame is not None:
                h, w = frame.shape[:2]
                found.append({"index": idx, "width": w, "height": h})
        cap.release()
    return found


class Webcam:
    """Thin wrapper around cv2.VideoCapture with explicit error handling.

    Usable as a context manager so the camera is always released:
        with Webcam(index=0) as cam:
            frame = cam.read()
    """

    def __init__(
        self,
        index: int = config.CAMERA_INDEX,
        width: int = config.CAMERA_WIDTH,
        height: int = config.CAMERA_HEIGHT,
        backend: str = config.CAMERA_BACKEND,
    ) -> None:
        self.index = index
        self._requested_size = (width, height)
        self._backend = backend
        self._cap: cv2.VideoCapture | None = None
        self._failures = 0

    # ------------------------------------------------------------ lifecycle
    def open(self) -> "Webcam":
        cap = cv2.VideoCapture(self.index, _backend_flag(self._backend))
        if not cap.isOpened():
            cap.release()
            raise CameraError(
                f"Could not open camera index {self.index}. "
                "Check that the webcam is plugged in, not used by another app "
                "(Teams/Zoom/Camera app), and that Windows camera privacy allows "
                "desktop apps. Run `python main.py --list` to see working indexes."
            )
        # MJPG compression must be requested BEFORE the size, otherwise high resolutions
        # fall back to uncompressed video and USB bandwidth limits us to ~10 FPS.
        if config.CAMERA_FOURCC:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*config.CAMERA_FOURCC))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._requested_size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._requested_size[1])
        self._cap = cap

        # Discard the first few frames: many webcams return dark/blank images at start.
        for _ in range(config.CAMERA_WARMUP_FRAMES):
            cap.read()
        # Verify we really get a frame before declaring success.
        ok, _ = cap.read()
        if not ok:
            self.release()
            raise CameraError(
                f"Camera index {self.index} opened but returns no frames. "
                "Another application may be holding it."
            )
        return self

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def __enter__(self) -> "Webcam":
        return self.open()

    def __exit__(self, *exc) -> None:
        self.release()

    # ------------------------------------------------------------ properties
    @property
    def is_open(self) -> bool:
        return self._cap is not None and self._cap.isOpened()

    @property
    def resolution(self) -> tuple[int, int]:
        """Actual (width, height) delivered by the driver (may differ from the request)."""
        if self._cap is None:
            return (0, 0)
        return (
            int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        )

    # ------------------------------------------------------------ capture
    def read(self) -> np.ndarray:
        """Return the next BGR frame. Raises CameraError if the camera is gone."""
        if self._cap is None:
            raise CameraError("Camera is not open.")
        ok, frame = self._cap.read()
        if ok and frame is not None:
            self._failures = 0
            return frame
        # A single dropped frame is normal; a long streak means unplugged/stolen camera.
        self._failures += 1
        if self._failures >= config.CAMERA_MAX_READ_FAILURES:
            raise CameraError(
                f"Lost camera index {self.index}: {self._failures} consecutive failed reads "
                "(webcam disconnected or taken by another app)."
            )
        raise FrameDropped()


class FrameDropped(Exception):
    """One failed read; the caller should just try again."""
