"""Generate stimulus and expected results for tb_radar_target_filter."""

import argparse
import random
from pathlib import Path

from capture import load_frames
from target_filter import TargetFilter


def synthetic_frames(rng, count):
    objects = []
    for _ in range(count):
        if len(objects) < 3 and rng.random() < 0.08:
            objects.append({
                "x": rng.randint(-5000, 5000), "y": rng.randint(-200, 6500),
                "vx": rng.randint(-150, 150), "vy": rng.randint(-150, 150),
                "ghost": rng.random() < 0.3, "life": rng.randint(1, 80)})
        slots = []
        for obj in objects:
            obj["life"] -= 1
            if obj["ghost"]:
                speed = rng.choice([0, 0, 0, 8, -8])
            else:
                obj["x"] += obj["vx"] + rng.randint(-30, 30)
                obj["y"] += obj["vy"] + rng.randint(-30, 30)
                speed = max(-500, min(500, obj["vy"] + rng.randint(-20, 20)))
                if rng.random() < 0.1:
                    speed = rng.choice([-1, 1]) * rng.randint(16, 2000)
            if rng.random() < 0.03:
                obj["x"] += rng.choice([-900, -601, -600, 600, 601, 900])
            if rng.random() > 0.1:
                slots.append((1, obj["x"], obj["y"], speed))
        objects = [obj for obj in objects if obj["life"] > 0]
        if rng.random() < 0.02:
            slots = [(1, rng.randint(-32767, 32767), rng.randint(-32767, 32767),
                      rng.randint(-32767, 32767)) for _ in range(3)]
        slots += [(0, 0, 0, 0)] * (3 - len(slots))
        rng.shuffle(slots)
        yield slots


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, required=True)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--captures", type=Path, nargs="*", default=[])
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    frames = [[(int(t.valid), t.x_mm, t.y_mm, t.speed_cms) for t in frame]
              for path in args.captures for frame in load_frames(path)]
    frames += synthetic_frames(random.Random(args.seed), args.count)

    model = TargetFilter()
    args.out.mkdir(parents=True, exist_ok=True)
    with open(args.out / "stimulus.txt", "w") as stimulus, \
            open(args.out / "expected.txt", "w") as expected:
        for frame in frames:
            stimulus.write(" ".join(str(v) for slot in frame for v in slot) + "\n")
            expected.write(" ".join(str(v) for t in model.step(frame) for v in t) + "\n")


if __name__ == "__main__":
    main()
