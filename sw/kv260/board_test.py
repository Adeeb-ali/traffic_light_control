"""Hardware test: compare the FPGA with the Python model and check real-time behaviour."""

import random
import sys
import time
from pathlib import Path

import nightcross as nc
from capture import load_frames
from fusion import fuse
from ld2450 import build_frame, encode_target
from target_filter import TargetFilter

failures = 0


def check(name, ok, detail=""):
    global failures
    failures += not ok
    print(f"{'PASS' if ok else 'FAIL'} {name}: {detail}", flush=True)


def frame_bytes(frame):
    return build_frame([encode_target(t.x_mm, t.y_mm, t.speed_cms, t.resolution_mm)
                        if t.valid else bytes(8) for t in frame])


def wait_for(condition, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
    return condition()


class Feeder:
    """Keeps radar, camera and heartbeat alive while a test runs."""

    def __init__(self, dev):
        self.dev = dev
        self.person = None
        self.boxes = ()
        self.vehicles = ()
        self.radar = self.camera = self.arm = True
        self.next = {"radar": 0.0, "camera": 0.0, "arm": 0.0}
        self.flip = 0

    def due(self, name, period):
        now = time.monotonic()
        if now < self.next[name]:
            return False
        self.next[name] = now + period
        return True

    def step(self):
        if self.due("radar", 0.09) and self.radar:
            targets = []
            if self.person:
                x, y, speed = self.person
                self.flip ^= 1
                targets = [encode_target(x + self.flip, y, speed, 360)]
                if speed:
                    self.person = (x, y + round(speed * 0.9), speed)
            self.dev.relay(build_frame(targets))
        if self.due("camera", 0.033) and self.camera:
            self.dev.camera_frame(self.boxes, self.vehicles)
        if self.due("arm", 0.1) and self.arm:
            self.dev.heartbeat()

    def run(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.step()
            if condition(self.dev.status()):
                return True
            time.sleep(0.001)
        return False


def test_replay(dev, folder):
    rng = random.Random(1)
    model, frames, bad_tracks, bad_fusion, confirmed = TargetFilter(), 0, 0, 0, 0
    dev.configure(457)
    start_errors = dev.read(nc.ERRORS) >> 16
    for path in sorted(Path(folder).glob("*.bin")):
        for frame in load_frames(path):
            count = dev.read(nc.RADAR_FRAMES)
            dev.relay(frame_bytes(frame))
            if not wait_for(lambda: dev.read(nc.RADAR_FRAMES) != count, 0.1):
                check("replay", False, f"no response at frame {frames}")
                return
            expected = model.step([(int(t.valid), t.x_mm, t.y_mm, t.speed_cms) for t in frame])
            focal, mirror, night = rng.randint(200, 1500), rng.randint(0, 1), rng.randint(0, 1)
            boxes = []
            for _ in range(rng.randint(0, 8)):
                left = rng.randint(0, 639)
                boxes.append((left, rng.randint(left, 639), rng.randint(0, 255)))
            dev.configure(focal, mirror, night)
            time.sleep(0.00005)
            count = dev.read(nc.FUSION_COUNT)
            dev.camera_frame(boxes)
            wait_for(lambda: dev.read(nc.FUSION_COUNT) != count, 0.01)

            bad_tracks += dev.tracks() != [(v, x, y, s) for v, _, x, y, s in expected]
            slots = [(1, *b) for b in boxes] + [(0, 0, 0, 0)] * (8 - len(boxes))
            results, mask = fuse(expected, slots, focal, mirror, night)
            bad_fusion += dev.persons() != ([(s, b, d, c) for s, b, d, _, c in results], mask)
            confirmed += any(t[0] for t in expected)
            frames += 1
    errors = (dev.read(nc.ERRORS) >> 16) - start_errors
    check("recorded radar replay", frames > 0 and not bad_tracks and not errors,
          f"{frames} frames, {bad_tracks} wrong, {errors} radar errors, {confirmed} with a person")
    check("fusion against model", frames > 0 and not bad_fusion, f"{frames} runs, {bad_fusion} wrong")


def test_real_time(dev):
    feed = Feeder(dev)
    dev.configure(457)
    dev.set_zone(nc.WAITING, -1000, 1000, 1500, 2500)
    dev.set_zone(nc.CROSSING, -1000, 1000, 300, 1499)
    check("recovery", feed.run(lambda s: s.fault == 0, 6), str(dev.status()))
    feed.run(lambda s: s.lamps == "GREEN", 60)
    check("rests in green", feed.run(lambda s: s.lamps == "GREEN" and s.mode == 5, 3), dev.status().lamps)

    for bit, name in enumerate(("radar", "camera", "arm")):
        setattr(feed, name, False)
        start = time.monotonic()
        ok = feed.run(lambda s: s.fault == 1 << bit and s.mode == 6, 3)
        elapsed = time.monotonic() - start
        setattr(feed, name, True)
        back = feed.run(lambda s: s.fault == 0, 5)
        check(f"lost {name}", ok and back, f"fallback after {elapsed * 1000:.0f} ms, recovered={back}")

    feed.run(lambda s: s.lamps == "GREEN" and s.mode == 5, 60)
    feed.person, feed.boxes = (0, 3400, -80), ((280, 360, 77),)
    seen, last, start = [], "GREEN", time.monotonic()
    illegal = False

    def follow(status):
        nonlocal last, start, illegal
        illegal |= status.lamps.startswith("ILLEGAL")
        if feed.person and feed.person[1] < 2200:
            feed.person = (0, 2150, 0)
        if status.lamps == "WALK":
            feed.person, feed.boxes = None, ()
        if status.lamps != last:
            now = time.monotonic()
            seen.append((last, round(now - start, 2)))
            last, start = status.lamps, now
        return len(seen) > 1 and status.lamps == "GREEN"

    done = feed.run(follow, 70)
    order = [name for name, _ in seen]
    times = dict(seen[1:4])
    ok = (done and not illegal and order == ["GREEN", "YELLOW", "ALL_RED", "WALK", "CLEAR", "ALL_RED"]
          and abs(times["YELLOW"] - 3) < 0.05 and abs(times["ALL_RED"] - 1) < 0.05
          and times["WALK"] >= 6.95)
    check("walk cycle", ok, " ".join(f"{n}={t}s" for n, t in seen))


def main():
    dev = nc.NightCross()
    check("design ID", True, hex(dev.read(0)))
    test_replay(dev, sys.argv[1])
    test_real_time(dev)
    print(f"{'FAIL' if failures else 'PASS'} board test: {failures} failures")
    sys.exit(bool(failures))


if __name__ == "__main__":
    main()
