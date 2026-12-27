"""Reference models of pedestrian_zone_detector.v and sensor_fusion.v."""

import math
from dataclasses import dataclass

NUM_BOXES = 8
IMAGE_CENTRE = 320
MARGIN_PX = 24
RADAR_CONF = 217
COAST_CONF = 128
CONFIRM_CONF = 153
MIN_BOX_CONF = 38
NEAR_MM = 3000
MAX_COLUMN_OFFSET = 2047

NONE, FUSED, RADAR_ONLY = 0, 1, 2


@dataclass(frozen=True)
class Rect:
    x_min: int
    x_max: int
    y_min: int
    y_max: int

    def contains(self, x, y):
        return self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max


def zone_flags(track, waiting, crossing):
    """Return (waiting, crossing, approaching) for a (valid, coasting, x, y, speed) track."""
    valid, _, x, y, speed = track
    if not valid:
        return 0, 0, 0
    reach_mm = min(-speed * 30, NEAR_MM) if speed < 0 else 0
    approaching = speed < 0 and x * x + y * y <= reach_mm * reach_mm
    return int(waiting.contains(x, y)), int(crossing.contains(x, y)), int(approaching)


def combine(a, b):
    return 255 - ((255 - a) * (255 - b) + 127) // 255


def image_column(x, y, focal_px, mirror):
    if y <= 0:
        return None
    offset = abs(x) * focal_px // y
    if offset > MAX_COLUMN_OFFSET:
        return None
    return IMAGE_CENTRE + (-offset if (x < 0) != bool(mirror) else offset)


def fuse(tracks, boxes, focal_px, mirror, night):
    """Return per-track (source, box, distance, speed, confidence) and a camera-only box mask."""
    used = [False] * NUM_BOXES
    results = []
    for valid, coasting, x, y, speed in tracks:
        if not valid:
            results.append((NONE, 0, 0, 0, 0))
            continue
        distance = math.isqrt(x * x + y * y)
        column = image_column(x, y, focal_px, mirror)
        radar_conf = COAST_CONF if coasting else RADAR_CONF

        best = None
        if column is not None:
            for i, (box_valid, left, right, conf) in enumerate(boxes):
                if (box_valid and not used[i] and conf >= MIN_BOX_CONF
                        and left - MARGIN_PX <= column <= right + MARGIN_PX):
                    key = (abs(2 * column - left - right), i)
                    best = min(best, key) if best else key

        if best:
            i = best[1]
            conf = combine(boxes[i][3], radar_conf)
            if conf >= CONFIRM_CONF:
                used[i] = True
                results.append((FUSED, i, distance, speed, conf))
                continue
        if night and not coasting and abs(x) <= y and distance <= NEAR_MM:
            results.append((RADAR_ONLY, 0, distance, speed, radar_conf))
        else:
            results.append((NONE, 0, 0, 0, 0))

    camera_only = sum(1 << i for i, (box_valid, _, _, conf) in enumerate(boxes)
                      if box_valid and not used[i] and conf >= CONFIRM_CONF)
    return results, camera_only
