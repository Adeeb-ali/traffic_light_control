"""Reference decoder for the HLK-LD2450 radar serial protocol."""

import struct
from dataclasses import dataclass
from typing import List, Optional, Tuple

HEADER = bytes.fromhex("AAFF0300")
TAIL = bytes.fromhex("55CC")
NUM_TARGETS = 3
TARGET_LEN = 8
FRAME_LEN = len(HEADER) + NUM_TARGETS * TARGET_LEN + len(TAIL)


@dataclass(frozen=True)
class Target:
    valid: bool
    x_mm: int
    y_mm: int
    speed_cms: int
    resolution_mm: int


Frame = Tuple[Target, ...]


def decode_signed(raw: int) -> int:
    magnitude = raw & 0x7FFF
    return magnitude if raw & 0x8000 else -magnitude


def encode_signed(value: int) -> int:
    if abs(value) > 0x7FFF:
        raise ValueError(f"value out of range: {value}")
    return value | 0x8000 if value >= 0 else -value


def decode_target(raw: bytes) -> Target:
    x, y, speed, resolution = struct.unpack("<4H", raw)
    return Target(any(raw), decode_signed(x), decode_signed(y),
                  decode_signed(speed), resolution)


def encode_target(x_mm: int, y_mm: int, speed_cms: int, resolution_mm: int) -> bytes:
    return struct.pack("<4H", encode_signed(x_mm), encode_signed(y_mm),
                       encode_signed(speed_cms), resolution_mm)


def build_frame(targets: List[bytes]) -> bytes:
    if len(targets) > NUM_TARGETS:
        raise ValueError("too many targets")
    payload = b"".join(targets).ljust(NUM_TARGETS * TARGET_LEN, b"\x00")
    return HEADER + payload + TAIL


class StreamParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self.frame_count = 0
        self.error_count = 0

    def abort(self) -> None:
        """Drop a partial frame after a line error or an inter-byte timeout."""
        if len(self._buf) >= len(HEADER):
            self.error_count += 1
        self._buf.clear()

    def push(self, byte: int) -> Optional[Frame]:
        pos = len(self._buf)
        tail_pos = pos - (FRAME_LEN - len(TAIL))
        if pos < len(HEADER):
            ok = byte == HEADER[pos]
        elif tail_pos >= 0:
            ok = byte == TAIL[tail_pos]
        else:
            ok = True

        if not ok:
            self.abort()
            if byte == HEADER[0]:
                self._buf.append(byte)
            return None

        self._buf.append(byte)
        if len(self._buf) < FRAME_LEN:
            return None

        payload = bytes(self._buf[len(HEADER):-len(TAIL)])
        self._buf.clear()
        self.frame_count += 1
        return tuple(decode_target(payload[i:i + TARGET_LEN])
                     for i in range(0, len(payload), TARGET_LEN))
