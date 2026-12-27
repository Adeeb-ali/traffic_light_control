import unittest
from pathlib import Path

from capture import load_frames
from target_filter import LOST_MAX, MIN_AGE, TargetFilter, in_view

DATA = Path(__file__).resolve().parent.parent / "data" / "radar"
EMPTY = (0, 0, 0, 0)


def run(frames):
    model = TargetFilter()
    return [model.step(frame) for frame in frames]


def walker(n, x=0, start=4000):
    return [(1, x, start - 100 * i, -100) for i in range(n)]


class TargetFilterTest(unittest.TestCase):
    def test_walking_person_is_confirmed_after_five_frames(self):
        out = run([[p, EMPTY, EMPTY] for p in walker(10)])
        self.assertEqual([o[0][0] for o in out], [0] * (MIN_AGE - 1) + [1] * (11 - MIN_AGE))

    def test_still_target_is_never_confirmed(self):
        out = run([[(1, -416, 3090, 0), EMPTY, EMPTY]] * 200)
        self.assertFalse(any(t[0] for o in out for t in o))

    def test_person_who_stops_is_kept_while_position_varies(self):
        still = [[(1, i % 2, 3000, 0), EMPTY, EMPTY] for i in range(200)]
        out = run([[p, EMPTY, EMPTY] for p in walker(11)] + still)
        self.assertEqual(out[-1][0][0], 1)

    def test_frozen_track_is_dropped(self):
        out = run([[p, EMPTY, EMPTY] for p in walker(11)] + [[(1, 0, 3000, 0), EMPTY, EMPTY]] * 20)
        self.assertEqual(out[-1][0][0], 0)

    def test_lost_target_coasts_then_expires(self):
        out = run([[p, EMPTY, EMPTY] for p in walker(10)] + [[EMPTY] * 3] * LOST_MAX)
        self.assertEqual([o[0][:2] for o in out[10:]], [(1, 1)] * (LOST_MAX - 1) + [(0, 0)])

    def test_identity_survives_slot_swap(self):
        a, b = walker(20, x=-1000), walker(20, x=1000)
        out = run([[p, q, EMPTY] if i % 2 else [q, p, EMPTY] for i, (p, q) in enumerate(zip(a, b))])
        self.assertEqual({o[0][2] for o in out[MIN_AGE:]}, {1000})
        self.assertEqual({o[1][2] for o in out[MIN_AGE:]}, {-1000})

    def test_field_of_view(self):
        self.assertTrue(in_view(1731, 1000))
        self.assertFalse(in_view(1732, 1000))
        self.assertFalse(in_view(0, 0))
        self.assertFalse(in_view(0, 6001))

    def test_speed_without_displacement_is_rejected(self):
        out = run([[(1, 320 + i % 2, 242, -239), EMPTY, EMPTY] for i in range(200)])
        self.assertFalse(any(t[0] for o in out for t in o))

    def confirmed_frames(self, name):
        frames = load_frames(DATA / name)
        out = run([[(int(t.valid), t.x_mm, t.y_mm, t.speed_cms) for t in f] for f in frames])
        return frames, [(i, t) for i, o in enumerate(out) for t in o if t[0]]

    def test_recorded_near_clutter_is_confirmed_only_while_it_moves(self):
        _, confirmed = self.confirmed_frames("ld2450_near_clutter.bin")
        self.assertTrue(confirmed)
        self.assertTrue(all(120 <= i <= 155 for i, _ in confirmed))

    def test_recorded_ghost_is_rejected(self):
        _, confirmed = self.confirmed_frames("ld2450_person_and_ghost.bin")
        self.assertTrue(confirmed)
        self.assertFalse([t for _, t in confirmed if t[3] > 1000])

    def test_recorded_moving_person_is_kept(self):
        frames, confirmed = self.confirmed_frames("ld2450_desk.bin")
        self.assertGreater(len(confirmed), len(frames) * 3 // 4)


if __name__ == "__main__":
    unittest.main()
