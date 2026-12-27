"""Measure webcam frame rate and brightness, and save one frame."""

import argparse
import time

import cv2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", type=int, default=0)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    cam = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cam.set(cv2.CAP_PROP_FPS, 30)

    for _ in range(30):
        cam.read()

    times, failed, frame = [], 0, None
    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        ok, image = cam.read()
        if ok:
            frame = image
            times.append(time.monotonic())
        else:
            failed += 1
    cam.release()

    if len(times) < 2:
        raise SystemExit("no frames received")
    gaps = [b - a for a, b in zip(times, times[1:])]
    cv2.imwrite(args.out, frame)
    print(f"{frame.shape[1]}x{frame.shape[0]} fps={len(gaps) / sum(gaps):.1f} "
          f"max_gap_ms={1000 * max(gaps):.0f} failed={failed} brightness={frame.mean():.0f}")


if __name__ == "__main__":
    main()
