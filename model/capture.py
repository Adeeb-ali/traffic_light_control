"""Reader for files written by sw/tools/capture_radar.py."""

import struct

from ld2450 import StreamParser

RECORD = struct.Struct("<dH")


def load_bytes(path):
    data = path.read_bytes()
    pos, raw = 0, bytearray()
    while pos < len(data):
        _, length = RECORD.unpack_from(data, pos)
        pos += RECORD.size
        raw += data[pos:pos + length]
        pos += length
    return bytes(raw)


def load_frames(path):
    parser = StreamParser()
    return [frame for frame in map(parser.push, load_bytes(path)) if frame]
