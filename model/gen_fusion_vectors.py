"""Generate stimulus and expected results for the zone and fusion testbenches."""

import argparse
import random
from pathlib import Path

from capture import load_frames
from fusion import Rect, fuse, image_column, zone_flags
from target_filter import TargetFilter


def recorded_tracks():
    data = Path(__file__).resolve().parent.parent / "data" / "radar"
    for path in sorted(data.glob("*.bin")):
        model = TargetFilter()
        for frame in load_frames(path):
            yield model.step([(int(t.valid), t.x_mm, t.y_mm, t.speed_cms) for t in frame])


def random_track(rng):
    if rng.random() < 0.2:
        return 0, 0, 0, 0, 0
    if rng.random() < 0.05:
        return (1, rng.randint(0, 1), rng.randint(-32767, 32767), rng.randint(-32767, 32767),
                rng.randint(-32767, 32767))
    y = rng.randint(1, 6000)
    x = rng.choice([rng.randint(-2 * y, 2 * y), y, -y, y + 1])
    return 1, int(rng.random() < 0.2), x, y, rng.randint(-200, 200)


def random_boxes(rng, tracks, focal_px, mirror):
    boxes = []
    for _ in range(8):
        left = rng.randint(0, 639)
        right = rng.randint(left, 639)
        track = rng.choice(tracks)
        column = image_column(track[2], track[3], focal_px, mirror) if track[0] else None
        if column is not None and 0 <= column <= 639 and rng.random() < 0.6:
            if rng.random() < 0.3:
                left = min(639, column + rng.choice([23, 24, 25]))
                right = min(639, left + rng.randint(0, 100))
            else:
                left = max(0, column - rng.randint(0, 80))
                right = min(639, column + rng.randint(0, 80))
        conf = rng.choice([rng.randint(0, 255), 37, 38, 152, 153])
        boxes.append((int(rng.random() < 0.6), left, right, conf))
    return boxes


def zone_line(rng, tracks):
    def rect():
        x = sorted(rng.randint(-3000, 3000) for _ in range(2))
        y = sorted(rng.randint(0, 6000) for _ in range(2))
        track = rng.choice(tracks)
        if track[0] and rng.random() < 0.5:
            x[0] = track[2] + rng.choice([0, 1])
            y[1] = track[3] - rng.choice([0, 1])
        return Rect(*(max(-32768, min(32767, v)) for v in (*x, *y)))

    waiting, crossing = rect(), rect()
    stimulus = [v for r in (waiting, crossing) for v in (r.x_min, r.x_max, r.y_min, r.y_max)]
    stimulus += [v for t in tracks for v in (t[0], *t[2:])]
    return stimulus, [v for t in tracks for v in zone_flags(t, waiting, crossing)]


def fusion_line(rng, tracks):
    focal_px, mirror, night = rng.choice([457, 600, rng.randint(200, 1500)]), rng.randint(0, 1), rng.randint(0, 1)
    boxes = random_boxes(rng, tracks, focal_px, mirror)
    results, camera_only = fuse(tracks, boxes, focal_px, mirror, night)
    stimulus = [focal_px, mirror, night] + [v for t in tracks for v in t] + [v for b in boxes for v in b]
    return stimulus, [v for r in results for v in r] + [camera_only]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", choices=["zone", "fusion"], required=True)
    parser.add_argument("--count", type=int, required=True)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    rng = random.Random(args.seed)
    make_line = zone_line if args.kind == "zone" else fusion_line
    frames = list(recorded_tracks())
    frames += ([random_track(rng) for _ in range(3)] for _ in range(args.count))

    args.out.mkdir(parents=True, exist_ok=True)
    with open(args.out / "stimulus.txt", "w") as stimulus, \
            open(args.out / "expected.txt", "w") as expected:
        for tracks in frames:
            inputs, outputs = make_line(rng, tracks)
            stimulus.write(" ".join(map(str, inputs)) + "\n")
            expected.write(" ".join(map(str, outputs)) + "\n")


if __name__ == "__main__":
    main()
