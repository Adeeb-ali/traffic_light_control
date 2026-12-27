import unittest

from ld2450 import (StreamParser, build_frame, decode_signed, encode_signed,
                    encode_target)


def feed(parser, data):
    return [f for f in map(parser.push, data) if f]


class Ld2450Test(unittest.TestCase):
    def test_design_doc_problem_1(self):
        frame = build_frame([bytes.fromhex("588208876E000000")])
        self.assertEqual(len(frame), 30)
        (targets,) = feed(StreamParser(), frame)
        self.assertEqual((targets[0].x_mm, targets[0].y_mm, targets[0].speed_cms),
                         (600, 1800, -110))
        self.assertEqual([t.valid for t in targets], [True, False, False])

    def test_signed_round_trip(self):
        for value in range(-0x7FFF, 0x8000):
            self.assertEqual(decode_signed(encode_signed(value)), value)

    def test_bad_tail_is_counted_and_dropped(self):
        parser = StreamParser()
        frame = build_frame([encode_target(1, 2, 3, 4)])
        self.assertEqual(feed(parser, frame[:-1] + b"\x00"), [])
        self.assertEqual(parser.error_count, 1)
        self.assertEqual(len(feed(parser, frame)), 1)

    def test_resync_on_repeated_header_byte(self):
        parser = StreamParser()
        self.assertEqual(len(feed(parser, b"\xAA" + build_frame([]))), 1)
        self.assertEqual(parser.error_count, 0)

    def test_abort_recovers_next_frame(self):
        parser = StreamParser()
        frame = build_frame([encode_target(-5, 10, 20, 360)])
        feed(parser, frame[:12])
        parser.abort()
        self.assertEqual(len(feed(parser, frame)), 1)
        self.assertEqual(parser.error_count, 1)


if __name__ == "__main__":
    unittest.main()
