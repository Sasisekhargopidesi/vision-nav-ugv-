"""Turns raw detections into measurements and a CLEAR / CAUTION / BLOCKED status per region.

Important limitation: a single webcam cannot measure distance. Proximity here is only a rough
visual heuristic: for an object standing on a flat floor and a level, forward-facing camera, the
closer the object, the LOWER its bottom edge appears in the image. It fails for objects that are
off the floor (laptop on a desk), on slopes/stairs, or when the camera is tilted.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

import config
from analysis.region_analyzer import region_bounds
from detection.object_detector import Detection

CLEAR = "CLEAR"
CAUTION = "CAUTION"
BLOCKED = "BLOCKED"
_RANK = {CLEAR: 0, CAUTION: 1, BLOCKED: 2}


@dataclass(frozen=True)
class AnalyzedObject:
    """One detection plus its geometry and whether it counts as an obstacle."""
    detection: Detection
    centre_x: int
    centre_y: int
    width: int
    height: int
    rel_x: float           # centre x as a 0..1 fraction of the frame width (0 = far left)
    rel_y: float           # centre y as a 0..1 fraction of the frame height (0 = top)
    area_fraction: float   # box area / frame area
    bottom_fraction: float # box bottom edge as a 0..1 fraction of frame height (1 = very low = near)
    region: str            # region containing the box centre
    is_obstacle: bool


@dataclass(frozen=True)
class RegionStatus:
    name: str
    status: str            # CLEAR / CAUTION / BLOCKED
    obstacle_count: int    # obstacles contributing CAUTION or BLOCKED to this region
    max_confidence: float  # highest confidence among them (0 if none)
    closest_label: str     # the obstacle that set the status ("" when CLEAR)
    free_fraction: float   # 0..1 share of the region's width not covered by ANY obstacle box (visual space)


@dataclass(frozen=True)
class AnalysisResult:
    objects: list[AnalyzedObject]
    regions: dict[str, RegionStatus]   # keyed by region name, in LEFT, CENTRE, RIGHT order


def is_obstacle(det: Detection) -> bool:
    """Classification step, kept separate from detection: is this object type a hazard?"""
    return det.label in config.OBSTACLE_CLASSES and det.confidence >= config.OBSTACLE_MIN_CONFIDENCE


def _severity_in_region(d: Detection, start: int, end: int, frame_height: int) -> str:
    """How much does this one obstacle affect the region spanning x in [start, end)?"""
    # 1) Lateral overlap: how much of the region's width does the box cover?
    overlap = min(d.x2, end) - max(d.x1, start)
    coverage = overlap / (end - start) if end > start else 0.0
    if coverage < config.REGION_MIN_COVERAGE:
        return CLEAR  # only a sliver reaches this region: ignore (prevents spill-over)

    # 2) Rough proximity from the bottom edge of the box.
    bottom = d.y2 / frame_height
    if bottom >= config.OBSTACLE_NEAR_BOTTOM:
        return BLOCKED if coverage >= config.REGION_BLOCKED_COVERAGE else CAUTION
    if bottom >= config.OBSTACLE_MID_BOTTOM:
        return CAUTION
    return CLEAR  # bottom edge high in the image -> looks far away


def analyze(detections: list[Detection], frame_width: int, frame_height: int) -> AnalysisResult:
    frame_area = float(frame_width * frame_height)

    # 1) Per-object geometry
    objects: list[AnalyzedObject] = []
    for d in detections:
        cx, cy = d.centre
        objects.append(AnalyzedObject(
            detection=d,
            centre_x=cx, centre_y=cy,
            width=d.width, height=d.height,
            rel_x=cx / frame_width, rel_y=cy / frame_height,
            area_fraction=(d.width * d.height) / frame_area,
            bottom_fraction=d.y2 / frame_height,
            region=d.region,
            is_obstacle=is_obstacle(d),
        ))
    obstacles = [o for o in objects if o.is_obstacle]

    # Columns covered by any obstacle box (near or far) - used for the "free visual space" figure.
    covered = np.zeros(frame_width, dtype=bool)
    for o in obstacles:
        covered[max(o.detection.x1, 0):min(o.detection.x2, frame_width)] = True

    # 2) Per-region status = the worst severity among all obstacles
    regions: dict[str, RegionStatus] = {}
    for name, (start, end) in region_bounds(frame_width).items():
        worst, closest = CLEAR, None
        count, max_conf = 0, 0.0
        for o in obstacles:
            sev = _severity_in_region(o.detection, start, end, frame_height)
            if sev == CLEAR:
                continue
            count += 1
            max_conf = max(max_conf, o.detection.confidence)
            # worse severity wins; on a tie, the object with the lower bottom edge (closer) wins
            if closest is None or (_RANK[sev], o.bottom_fraction) > (_RANK[worst], closest.bottom_fraction):
                worst, closest = sev, o
        regions[name] = RegionStatus(
            name=name, status=worst, obstacle_count=count, max_confidence=max_conf,
            closest_label=closest.detection.label if closest else "",
            free_fraction=1.0 - float(covered[start:end].mean()) if end > start else 0.0,
        )
    return AnalysisResult(objects=objects, regions=regions)
