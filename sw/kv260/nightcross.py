"""User-space driver for the NightCross FPGA design (needs root for /dev/mem)."""

import ctypes
import mmap
import os
from dataclasses import dataclass

BASE = 0xA0000000
SIZE = 0x1000
DESIGN_ID = 0x4E430001
FIFO_DEPTH = 512

CONTROL, CONFIG, WAITING, CROSSING = 0x04, 0x08, 0x0C, 0x14
CAMERA_FLAGS, VALID, BOX, VEHICLE = 0x1C, 0x20, 0x40, 0x60
RADAR_RELAY, STATUS, ERRORS, RADAR_FRAMES = 0x80, 0x84, 0x88, 0x8C
PERSONS, CONFIDENCE, TRACK_POS, TRACK_SPEED, FUSION_COUNT = 0x90, 0x94, 0x98, 0xA4, 0xB0

LAMPS = {0b001001: "GREEN", 0b010001: "YELLOW", 0b100001: "ALL_RED",
         0b100100: "WALK", 0b100010: "CLEAR", 0: "DARK"}
MODES = {1: "pedestrian priority", 2: "normal", 3: "heavy traffic", 4: "night",
         5: "no demand", 6: "fallback"}


@dataclass(frozen=True)
class Status:
    lamps: str
    phase: int
    mode: int
    pending: bool
    fault: int
    level: int
    vehicles: int
    queue: int
    tracks: int


def signed16(value):
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def pair(low, high):
    return (low & 0xFFFF) | (high & 0xFFFF) << 16


class NightCross:
    def __init__(self):
        if not any(name.startswith("nightcross@") for _, dirs, _ in os.walk("/proc/device-tree/axi")
                   for name in dirs):
            raise RuntimeError("nightcross_kv260 is not loaded")
        fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        try:
            self._map = mmap.mmap(fd, SIZE, offset=BASE)
        finally:
            os.close(fd)
        self._regs = (ctypes.c_uint32 * (SIZE // 4)).from_buffer(self._map)
        if self.read(0) != DESIGN_ID:
            raise RuntimeError(f"unexpected design ID {self.read(0):#x}")

    def read(self, offset):
        return self._regs[offset // 4]

    def write(self, offset, value):
        self._regs[offset // 4] = value & 0xFFFFFFFF

    def configure(self, focal_px, mirror=False, night=False, relay=True):
        self.write(CONFIG, focal_px | mirror << 16 | night << 17 | relay << 18)

    def set_zone(self, offset, x_min, x_max, y_min, y_max):
        self.write(offset, pair(x_min, x_max))
        self.write(offset + 4, pair(y_min, y_max))

    def heartbeat(self):
        self.write(CONTROL, 2)

    def reset_fault(self):
        self.write(CONTROL, 4)

    def camera_frame(self, boxes=(), vehicles=(), request=False, on_crossing=False):
        """Apply one camera frame: boxes (left, right, conf), vehicles (distance mm, speed mm/s)."""
        for i, (left, right, conf) in enumerate(boxes):
            self.write(BOX + 4 * i, left | right << 11 | conf << 24)
        for i, (distance, speed) in enumerate(vehicles):
            self.write(VEHICLE + 4 * i, pair(distance, speed))
        self.write(VALID, (1 << len(boxes)) - 1 | ((1 << len(vehicles)) - 1) << 8)
        self.write(CAMERA_FLAGS, int(request) | int(on_crossing) << 1)
        self.write(CONTROL, 1)

    def relay(self, data):
        """Send radar bytes to the FPGA; return how many were accepted."""
        room = FIFO_DEPTH - self.read(RADAR_RELAY)
        for byte in data[:room]:
            self.write(RADAR_RELAY, byte)
        return min(room, len(data))

    def status(self):
        s = self.read(STATUS)
        return Status(LAMPS.get(s & 0x3F, f"ILLEGAL {s & 0x3F:06b}"), s >> 6 & 7, s >> 9 & 7,
                      bool(s >> 12 & 1), s >> 13 & 15, s >> 17 & 3, s >> 19 & 15, s >> 23 & 15,
                      s >> 27 & 7)

    def tracks(self):
        """Return (valid, x, y, speed) for each track."""
        valid = self.read(STATUS) >> 27 & 7
        result = []
        for i in range(3):
            pos, speed = self.read(TRACK_POS + 4 * i), self.read(TRACK_SPEED + 4 * i)
            result.append((valid >> i & 1, signed16(pos), signed16(pos >> 16), signed16(speed)))
        return result

    def persons(self):
        """Return (source, box, distance, confidence) for each track and the camera-only mask."""
        word, conf = self.read(PERSONS), self.read(CONFIDENCE)
        persons = [(word >> 2 * i & 3, word >> 6 + 3 * i & 7,
                    self.read(TRACK_SPEED + 4 * i) >> 16, conf >> 8 * i & 0xFF) for i in range(3)]
        return persons, word >> 15 & 0xFF
