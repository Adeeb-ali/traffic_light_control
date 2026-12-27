import unittest

from fusion import (FUSED, NONE, RADAR_ONLY, Rect, combine, fuse, image_column,
                    zone_flags)

EMPTY = (0, 0, 0, 0, 0)
NO_BOX = (0, 0, 0, 0)
PERSON = (1, 0, 600, 1800, -110)


def run(track, boxes, night=0):
    results, camera_only = fuse([track, EMPTY, EMPTY], boxes + [NO_BOX] * (8 - len(boxes)),
                                457, 0, night)
    return results[0], camera_only


class FusionTest(unittest.TestCase):
    def test_design_doc_problems_2_to_5(self):
        self.assertEqual(image_column(600, 1800, 457, 0), 472)
        self.assertEqual(image_column(600, 1800, 457, 1), 168)
        self.assertAlmostEqual(combine(77, 217) / 255, 0.895, delta=0.005)
        result, camera_only = run(PERSON, [(1, 440, 500, 77)])
        self.assertEqual(result, (FUSED, 0, 1897, -110, 228))
        self.assertEqual(camera_only, 0)

    def test_match_window_edges(self):
        self.assertEqual(run(PERSON, [(1, 496, 600, 200)])[0][0], FUSED)
        self.assertEqual(run(PERSON, [(1, 497, 600, 200)]), ((NONE, 0, 0, 0, 0), 1))

    def test_nearest_box_wins(self):
        self.assertEqual(run(PERSON, [(1, 380, 480, 200), (1, 450, 500, 200)])[0][1], 1)

    def test_radar_only_needs_night_and_near_zone(self):
        self.assertEqual(run(PERSON, [])[0][0], NONE)
        self.assertEqual(run(PERSON, [], night=1)[0][0], RADAR_ONLY)
        self.assertEqual(run((1, 0, 0, 3001, -110), [], night=1)[0][0], NONE)
        self.assertEqual(run((1, 0, 1801, 1800, -110), [], night=1)[0][0], NONE)
        self.assertEqual(run((1, 1, 600, 1800, -110), [], night=1)[0][0], NONE)

    def test_camera_only_needs_high_confidence(self):
        self.assertEqual(run(EMPTY, [(1, 10, 50, 153), (1, 60, 90, 152)])[1], 0b01)

    def test_noise_box_cannot_confirm(self):
        self.assertEqual(run(PERSON, [(1, 440, 500, 37)])[0][0], NONE)

    def test_zones_and_problem_6(self):
        waiting, crossing = Rect(-1000, 1000, 1500, 2000), Rect(-1000, 1000, 300, 1499)
        self.assertEqual(zone_flags(PERSON, waiting, crossing), (1, 0, 1))
        self.assertEqual(zone_flags((1, 0, 0, 1499, 50), waiting, crossing), (0, 1, 0))
        self.assertEqual(zone_flags((1, 0, 0, 1500, -50), waiting, crossing), (1, 0, 1))
        self.assertEqual(zone_flags((1, 0, 0, 1501, -50), waiting, crossing), (1, 0, 0))
        self.assertEqual(zone_flags((1, 0, 0, 3001, -500), waiting, crossing), (0, 0, 0))


if __name__ == "__main__":
    unittest.main()
