"""Webcam-free tests for the obstacle analyzer. Run from the project folder:
    .\\.venv\\Scripts\\python.exe -m unittest tests.test_obstacle_analyzer -v
"""
import unittest

from analysis.obstacle_analyzer import BLOCKED, CAUTION, CLEAR, analyze
from analysis.region_analyzer import region_of_x
from detection.object_detector import Detection

W, H = 640, 480  # regions: LEFT 0-211, CENTRE 211-428, RIGHT 428-640
# Proximity zones from the box bottom (y2): >=408 near, 312-408 medium, <312 far


def det(label: str, x1: int, y1: int, x2: int, y2: int, conf: float = 0.9) -> Detection:
    return Detection(label, conf, x1, y1, x2, y2, region_of_x((x1 + x2) // 2, W))


def status(result) -> tuple[str, str, str]:
    r = result.regions
    return r["LEFT"].status, r["CENTRE"].status, r["RIGHT"].status


class ObstacleAnalyzerTests(unittest.TestCase):
    # ---- test plan cases
    def test_no_objects_all_clear(self):
        self.assertEqual(status(analyze([], W, H)), (CLEAR, CLEAR, CLEAR))

    def test_one_near_object_in_front_blocks_centre_only(self):
        res = analyze([det("person", 215, 40, 425, 470)], W, H)
        self.assertEqual(status(res), (CLEAR, BLOCKED, CLEAR))

    def test_obstacle_on_left(self):
        res = analyze([det("person", 5, 40, 205, 470)], W, H)
        self.assertEqual(status(res), (BLOCKED, CLEAR, CLEAR))

    def test_obstacle_on_right(self):
        res = analyze([det("person", 432, 40, 636, 470)], W, H)
        self.assertEqual(status(res), (CLEAR, CLEAR, BLOCKED))

    def test_obstacles_on_both_sides(self):
        res = analyze([det("person", 5, 40, 205, 470), det("person", 432, 40, 636, 470)], W, H)
        self.assertEqual(status(res), (BLOCKED, CLEAR, BLOCKED))

    def test_all_regions_blocked(self):
        res = analyze([det("bus", 0, 20, 640, 470)], W, H)
        self.assertEqual(status(res), (BLOCKED, BLOCKED, BLOCKED))

    def test_low_confidence_object_is_ignored(self):
        res = analyze([det("person", 215, 40, 425, 470, conf=0.20)], W, H)
        self.assertEqual(status(res), (CLEAR, CLEAR, CLEAR))
        self.assertFalse(res.objects[0].is_obstacle)

    # ---- distance / spill-over fixes
    def test_far_object_is_clear_even_if_large(self):
        # big box but bottom edge high in the image -> looks far away
        res = analyze([det("person", 215, 20, 425, 250)], W, H)
        self.assertEqual(status(res), (CLEAR, CLEAR, CLEAR))

    def test_medium_distance_object_gives_caution(self):
        # bottom edge at y=370 (77% down) -> medium
        res = analyze([det("chair", 260, 200, 370, 370)], W, H)
        self.assertEqual(res.regions["CENTRE"].status, CAUTION)

    def test_near_object_is_blocked_far_object_is_not(self):
        near = analyze([det("person", 215, 100, 425, 470)], W, H)
        far = analyze([det("person", 215, 100, 425, 250)], W, H)
        self.assertEqual(near.regions["CENTRE"].status, BLOCKED)
        self.assertEqual(far.regions["CENTRE"].status, CLEAR)

    def test_approaching_object_gives_caution_on_sides_not_blocked(self):
        # wide near box centred in the frame: covers ~29% of LEFT and RIGHT widths
        res = analyze([det("person", 150, 40, 490, 475)], W, H)
        self.assertEqual(status(res), (CAUTION, BLOCKED, CAUTION))

    def test_sliver_overlap_is_ignored(self):
        # box reaches only 19 px into CENTRE (<15% of its width)
        res = analyze([det("person", 100, 40, 230, 470)], W, H)
        self.assertEqual(status(res), (BLOCKED, CLEAR, CLEAR))

    def test_box_spanning_two_regions_blocks_both(self):
        res = analyze([det("person", 100, 40, 330, 470)], W, H)
        self.assertEqual(status(res), (BLOCKED, BLOCKED, CLEAR))

    def test_worst_obstacle_wins_and_is_named(self):
        res = analyze([det("chair", 260, 200, 370, 370), det("person", 215, 100, 425, 470)], W, H)
        self.assertEqual(res.regions["CENTRE"].status, BLOCKED)
        self.assertEqual(res.regions["CENTRE"].closest_label, "person")
        self.assertEqual(res.regions["CENTRE"].obstacle_count, 2)

    def test_non_obstacle_class_is_ignored_but_still_reported(self):
        res = analyze([det("cell phone", 215, 40, 425, 470)], W, H)
        self.assertEqual(status(res), (CLEAR, CLEAR, CLEAR))
        self.assertEqual(len(res.objects), 1)

    def test_object_geometry(self):
        o = analyze([det("person", 100, 100, 200, 300)], W, H).objects[0]
        self.assertEqual((o.centre_x, o.centre_y, o.width, o.height), (150, 200, 100, 200))
        self.assertAlmostEqual(o.rel_x, 150 / W)
        self.assertAlmostEqual(o.area_fraction, 100 * 200 / (W * H))
        self.assertAlmostEqual(o.bottom_fraction, 300 / H)
        self.assertEqual(o.region, "LEFT")


if __name__ == "__main__":
    unittest.main()
