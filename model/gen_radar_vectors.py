"""Generate stimulus and expected results for the radar testbenches."""

import argparse
import random
import struct
from pathlib import Path

from ld2450 import FRAME_LEN, StreamParser, build_frame, encode_target

BYTE, LINE_ERROR, GAP = 0, 1, 2
PROBLEM_1 = bytes.fromhex("58820887 6E000000")


def random_frame(rng):
    targets = []
    for _ in range(3):
        if rng.random() < 0.25:
            targets.append(bytes(8))
        elif rng.random() < 0.1:
            targets.append(rng.randbytes(8))
        else:
            targets.append(encode_target(rng.randint(-6000, 6000), rng.randint(0, 6000),
                                         rng.randint(-500, 500), rng.randint(0, 1000)))
    return build_frame(targets)


def as_bytes(data):
    return [(BYTE, b) for b in data]


def scenario(rng):
    frame = random_frame(rng)
    kind = rng.choices(
        ["good", "bad_tail", "bad_header", "truncated", "line_error", "garbage", "false_start"],
        [70, 5, 5, 5, 5, 5, 5])[0]
    if kind == "bad_tail":
        pos = rng.choice([FRAME_LEN - 2, FRAME_LEN - 1])
        return as_bytes(frame[:pos] + bytes([frame[pos] ^ rng.randint(1, 255)]) + frame[pos + 1:])
    if kind == "bad_header":
        pos = rng.randrange(4)
        return as_bytes(frame[:pos] + bytes([frame[pos] ^ rng.randint(1, 255)]) + frame[pos + 1:])
    if kind == "truncated":
        return as_bytes(frame[:rng.randrange(1, FRAME_LEN)]) + [(GAP, 0)]
    if kind == "line_error":
        events = as_bytes(frame)
        pos = rng.randrange(FRAME_LEN)
        events[pos] = (LINE_ERROR, frame[pos])
        return events
    if kind == "garbage":
        return as_bytes(rng.randbytes(rng.randint(1, 40))) + [(GAP, 0)] + as_bytes(frame)
    if kind == "false_start":
        return as_bytes(frame[:rng.randint(1, 3)] + frame)
    return as_bytes(frame)


def load_capture(path):
    data = path.read_bytes()
    record = struct.Struct("<dH")
    pos, raw = 0, bytearray()
    while pos < len(data):
        _, length = record.unpack_from(data, pos)
        pos += record.size
        raw += data[pos:pos + length]
        pos += length
    return bytes(raw)


def write_selftest_roms(out, events, expected, errors):
    with open(out / "selftest_stimulus.mem", "w") as f:
        f.writelines(f"{kind << 8 | byte:03x}\n" for kind, byte in events)
    with open(out / "selftest_expected.mem", "w") as f:
        for frame in expected:
            word = sum(int(t.valid) << i for i, t in enumerate(frame))
            for field in ("resolution_mm", "speed_cms", "y_mm", "x_mm"):
                for target in reversed(frame):
                    word = word << 16 | getattr(target, field) & 0xFFFF
            f.write(f"{word:049x}\n")
    (out / "selftest_params.txt").write_text(f"{len(events)} {len(expected)} {errors}\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--count", type=int, help="number of random scenarios")
    source.add_argument("--capture", type=Path, help="recorded radar file to replay")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    if args.capture:
        events = as_bytes(load_capture(args.capture))
    else:
        rng = random.Random(args.seed)
        events = as_bytes(build_frame([PROBLEM_1]))
        for _ in range(args.count):
            events += scenario(rng)
        events += [(GAP, 0)] + as_bytes(random_frame(rng))

    model = StreamParser()
    expected = []
    for kind, byte in events:
        if kind == BYTE:
            frame = model.push(byte)
            if frame:
                expected.append(frame)
        else:
            model.abort()

    args.out.mkdir(parents=True, exist_ok=True)
    with open(args.out / "stimulus.txt", "w") as f:
        f.writelines(f"{kind} {byte:02x}\n" for kind, byte in events)
    with open(args.out / "expected.txt", "w") as f:
        for frame in expected:
            f.write(" ".join(f"{int(t.valid)} {t.x_mm} {t.y_mm} {t.speed_cms} {t.resolution_mm}"
                             for t in frame) + "\n")
    with open(args.out / "summary.txt", "w") as f:
        f.write(f"{model.frame_count} {model.error_count}\n")
    write_selftest_roms(args.out, events, expected, model.error_count)


if __name__ == "__main__":
    main()
