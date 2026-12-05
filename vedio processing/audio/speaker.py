"""Text-to-speech on a background thread so speaking never blocks the video loop.

Uses the Windows SAPI voices via pywin32 (fully offline). The newest message wins: if a new message
arrives while an older one is still waiting, the older one is dropped.
"""
from __future__ import annotations

import queue
import threading

import config


class Speaker:
    def __init__(self, enabled: bool = config.SPEECH_ENABLED) -> None:
        self._enabled = enabled
        self._queue: queue.Queue[str | None] = queue.Queue(maxsize=1)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: str | None = None
        self.muted = False

    # ------------------------------------------------------------ lifecycle
    def start(self) -> bool:
        """Start the speech thread. Returns False (and keeps the app running) if speech is unavailable."""
        if not self._enabled:
            return False
        self._thread = threading.Thread(target=self._run, name="speaker", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=10)
        if self._error:
            print(f"WARNING: speech disabled - {self._error}")
            return False
        return True

    @property
    def available(self) -> bool:
        return self._enabled and self._thread is not None and self._error is None

    def close(self) -> None:
        self._stop.set()
        self._put(None)
        if self._thread is not None:
            self._thread.join(timeout=3)

    # ------------------------------------------------------------ public API
    def say(self, text: str) -> None:
        if self.available and not self.muted:
            self._put(text)

    def toggle_mute(self) -> bool:
        self.muted = not self.muted
        if self.muted:
            self._put("")  # replaces (drops) any message still waiting; empty text is never spoken
        return self.muted

    # ------------------------------------------------------------ internals
    def _put(self, item: str | None) -> None:
        """Queue holds only the latest item: replace whatever is waiting."""
        with self._lock:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                pass
            self._queue.put_nowait(item)

    def _run(self) -> None:
        # We talk to Windows SAPI directly. (pyttsx3 was tried first, but it spoke only the first
        # sentence and silently dropped every later one when reused on a worker thread.)
        try:
            import pythoncom  # imported here so the app still runs if pywin32 is missing
            import win32com.client
            # COM must be initialised on THIS thread, and the voice used only on this thread.
            pythoncom.CoInitialize()
            voice = win32com.client.Dispatch("SAPI.SpVoice")
            voice.Rate = max(-10, min(10, config.SPEECH_RATE))
            voice.Volume = int(max(0.0, min(1.0, config.SPEECH_VOLUME)) * 100)
            if config.SPEECH_VOICE_HINT:
                voices = voice.GetVoices()
                for i in range(voices.Count):
                    if config.SPEECH_VOICE_HINT.lower() in voices.Item(i).GetDescription().lower():
                        voice.Voice = voices.Item(i)
                        break
        except Exception as exc:  # missing package, no audio device, COM failure...
            self._error = f"{type(exc).__name__}: {exc}"
            self._ready.set()
            return
        self._ready.set()

        try:
            while not self._stop.is_set():
                try:
                    text = self._queue.get(timeout=0.2)
                except queue.Empty:
                    continue
                if text is None:
                    break
                if not text or self.muted:
                    continue
                try:
                    voice.Speak(text)  # blocks this thread until the sentence is finished
                except Exception as exc:
                    print(f"WARNING: speech error - {exc}")
        finally:
            pythoncom.CoUninitialize()
