"""Record raw LD2450 bytes with arrival times."""

import argparse
import struct
import time

import serial

RECORD = struct.Struct("<dH")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=256000)
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    total = 0
    with serial.Serial(args.port, args.baud, timeout=0.02) as port, open(args.out, "wb") as out:
        port.reset_input_buffer()
        start = time.monotonic()
        while (now := time.monotonic() - start) < args.seconds:
            chunk = port.read(max(1, min(port.in_waiting, 4096)))
            if chunk:
                out.write(RECORD.pack(now, len(chunk)) + chunk)
                total += len(chunk)
    print(f"{total} bytes in {args.seconds:.0f} s")


if __name__ == "__main__":
    main()
