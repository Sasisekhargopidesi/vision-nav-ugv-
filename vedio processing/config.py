"""Central configuration. Every tunable value lives here (no magic numbers elsewhere)."""

# ---------------------------------------------------------------- Camera
CAMERA_INDEX: int = 0          # Brio 100 USB webcam. NOTE: Windows can swap indexes when USB is replugged
                               # (currently 0 = Brio, 1 = laptop built-in cam). Check with `main.py --list`.
CAMERA_SCAN_MAX_INDEX: int = 4  # how many indexes to probe with --list
CAMERA_WIDTH: int = 640        # requested capture width  (driver may pick the nearest supported)
CAMERA_HEIGHT: int = 480       # requested capture height
CAMERA_FOURCC: str = "MJPG"    # compressed stream = higher FPS at 720p; "" to leave the driver default
CAMERA_BACKEND: str = "DSHOW"  # "DSHOW" (fast open on Windows), "MSMF", or "ANY"
CAMERA_WARMUP_FRAMES: int = 5  # frames discarded after opening (auto-exposure settles)
CAMERA_MAX_READ_FAILURES: int = 30  # consecutive failed reads before we treat the camera as disconnected

# ---------------------------------------------------------------- Window / UI
WINDOW_NAME: str = "Obstacle Detection"
QUIT_KEYS: tuple[int, ...] = (ord("q"), ord("Q"), 27)  # Q or ESC
FPS_SMOOTHING: float = 0.9     # exponential smoothing of the FPS number (higher = steadier)
OVERLAY_COLOR: tuple[int, int, int] = (0, 255, 0)  # BGR
OVERLAY_FONT_SCALE: float = 0.6

# ---------------------------------------------------------------- Regions (Phase 2)
PROCESS_WIDTH: int = 640        # frames are resized to this size before analysis/display (match camera aspect 4:3)
PROCESS_HEIGHT: int = 480
REGION_SPLITS: tuple[float, float] = (0.33, 0.67)  # x-fractions where LEFT|CENTRE|RIGHT divide
REGION_NAMES: tuple[str, str, str] = ("LEFT", "CENTRE", "RIGHT")

# ---------------------------------------------------------------- Detection (Phase 3)
MODEL_DIR: str = "models"          # model weights are stored here (relative to the project folder)
MODEL_NAME: str = "yolo11n.pt"     # nano = smallest/fastest. Alternative: "yolov8n.pt"
DETECT_CONF_THRESHOLD: float = 0.35  # ignore detections below this confidence (0..1)
DETECT_IOU_THRESHOLD: float = 0.5    # overlap threshold for removing duplicate boxes
DETECT_IMGSZ: int = 320            # YOLO input size; smaller = faster on CPU (try 320 / 416 / 640)
DETECT_MAX_OBJECTS: int = 30       # cap per frame
DETECT_EVERY_N_FRAMES: int = 1     # run YOLO on every Nth frame (2 = skip every other frame)

# ---------------------------------------------------------------- Obstacle analysis (Phase 4)
# Only these detected object types count as obstacles. Everything else is still drawn (grey)
# but never affects the region status. Names are the 80 COCO class names YOLO knows.
OBSTACLE_CLASSES: frozenset[str] = frozenset({
    "person", "bicycle", "car", "motorcycle", "bus", "truck", "bench",
    "chair", "couch", "bed", "dining table", "potted plant", "tv", "refrigerator",
    "suitcase", "backpack", "handbag", "bottle", "dog", "cat", "umbrella",
    "fire hydrant", "stop sign", "traffic light", "horse", "cow", "sheep",
})
OBSTACLE_MIN_CONFIDENCE: float = 0.40   # detections below this are ignored by the analysis
# Rough proximity from where the box BOTTOM sits in the image (flat floor + level camera assumed).
# Fractions of frame height measured from the top: 1.0 = bottom edge of the picture.
# A closer object standing on the floor has its bottom edge lower in the image. NOT a real distance.
OBSTACLE_NEAR_BOTTOM: float = 0.85      # box bottom at/below this -> "near" (can make a region BLOCKED)
OBSTACLE_MID_BOTTOM: float = 0.65       # box bottom at/below this -> "medium" (CAUTION at most); above = far, ignored
# Lateral overlap: share of the region's WIDTH that the box must cover.
REGION_MIN_COVERAGE: float = 0.15       # below this the object is ignored for that region (stops spill-over)
REGION_BLOCKED_COVERAGE: float = 0.35   # near object covering at least this much -> BLOCKED (else CAUTION)

# ---------------------------------------------------------------- Frame quality (Phase 5: "insufficient evidence")
FRAME_MIN_BRIGHTNESS: float = 30.0     # mean pixel value (0-255) below this -> too dark to trust
FRAME_MAX_BRIGHTNESS: float = 240.0    # above this -> overexposed
FRAME_MIN_CONTRAST: float = 8.0        # pixel std-dev below this -> blank / covered camera

# ---------------------------------------------------------------- Direction decision (Phase 5)
DECISION_MIN_CONFIDENCE: float = 0.50  # blocking evidence weaker than this -> UNCERTAIN instead of acting on it
DECISION_CLEAR_CONFIDENCE: float = 0.60  # confidence reported for FORWARD when nothing was detected
                                       # (no detection is NOT proof the path is clear - YOLO is blind to many things)
DECISION_AVOID_CAUTION_AHEAD: bool = True  # True: a CAUTION (medium-range obstacle) ahead also triggers steering
DECISION_SPACE_MARGIN: float = 0.10    # one side must have this much more free width to be preferred when both are clear
DECISION_TIE_PREFERENCE: str = "RIGHT"  # side chosen when both sides are equally clear and no previous side exists
# Anti-flicker. Going to STOP/UNCERTAIN is fast (safe); every other change must persist.
DECISION_STABLE_FRAMES: int = 6        # consecutive frames a new direction must win before we switch to it
DECISION_MIN_HOLD_SECONDS: float = 1.0  # minimum time between two non-STOP direction changes
DECISION_FAST_FRAMES: int = 2          # frames needed to switch to STOP / UNCERTAIN

# ---------------------------------------------------------------- Speech
SPEECH_ENABLED: bool = True
SPEECH_RATE: int = 1                   # Windows speech speed: -10 (slowest) .. 0 (normal) .. 10 (fastest)
SPEECH_VOLUME: float = 1.0             # 0.0 - 1.0
SPEECH_VOICE_HINT: str = ""            # part of a voice name, e.g. "Zira" or "Hazel"; "" = Windows default
SPEECH_MIN_INTERVAL: float = 2.0       # seconds between two different announcements (STOP bypasses this)
SPEECH_REPEAT_SECONDS: float = 8.0     # repeat an unchanged warning (not FORWARD) this often; 0 = never repeat
