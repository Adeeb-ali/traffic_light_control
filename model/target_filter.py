"""Reference model of radar_target_filter.v."""

from dataclasses import dataclass

NUM_TRACKS = 3
MAX_RANGE_MM = 6000
TAN_FOV_Q10 = 1773
GATE_MM = 600
MIN_SPEED_CMS = 16
MIN_AGE = 5
MIN_HITS = 3
MAX_HITS = 6
FROZEN_MAX = 11
LOST_MAX = 11


@dataclass
class Track:
    active: bool = False
    x: int = 0
    y: int = 0
    speed: int = 0
    age: int = 0
    hits: int = 0
    frozen: int = 0
    lost: int = 0

    @property
    def confirmed(self):
        return self.active and self.age >= MIN_AGE and self.hits >= MIN_HITS


def in_view(x, y):
    return 0 < y <= MAX_RANGE_MM and abs(x) * 1024 <= y * TAN_FOV_Q10


class TargetFilter:
    def __init__(self):
        self.tracks = [Track() for _ in range(NUM_TRACKS)]

    def step(self, measurements):
        """Process one frame of (valid, x, y, speed) and return (valid, coasting, x, y, speed)."""
        matched = [False] * NUM_TRACKS
        for valid, x, y, speed in measurements:
            if valid and in_view(x, y):
                self._assign(matched, x, y, speed)

        for track, hit in zip(self.tracks, matched):
            if track.active and not hit:
                track.lost += 1
                if track.lost >= LOST_MAX:
                    track.active = False

        return [(1, int(t.lost > 0), t.x, t.y, t.speed) if t.confirmed else (0, 0, 0, 0, 0)
                for t in self.tracks]

    def _assign(self, matched, x, y, speed):
        moving = abs(speed) >= MIN_SPEED_CMS
        candidates = []
        for i, t in enumerate(self.tracks):
            dx, dy = abs(x - t.x), abs(y - t.y)
            if t.active and not matched[i] and dx <= GATE_MM and dy <= GATE_MM:
                candidates.append((dx + dy, i))

        if candidates:
            distance, i = min(candidates)
            t = self.tracks[i]
            t.frozen = min(t.frozen + 1, FROZEN_MAX) if distance == 0 else 0
            t.age = min(t.age + 1, MIN_AGE)
            if t.frozen == FROZEN_MAX:
                t.hits = 0
            elif moving and distance * 4 >= abs(speed):
                t.hits = min(t.hits + 1, MAX_HITS)
            elif moving:
                t.hits = max(t.hits - 1, 0)
            t.x, t.y, t.speed, t.lost = x, y, speed, 0
        else:
            free = [i for i, t in enumerate(self.tracks) if not t.active]
            if not free:
                return
            i = free[0]
            self.tracks[i] = Track(True, x, y, speed, age=1)
        matched[i] = True
