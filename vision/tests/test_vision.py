import unittest

import numpy as np

from geometry import RGBDAlignment, nearest_capsule
from hand_tracker import Hand, landmark_depths
from stream import result_record


class VisionTests(unittest.TestCase):
    def test_alignment_keeps_nearest_depth_and_preserves_holes(self):
        alignment = RGBDAlignment({
            "size": [640, 480],
            "rgb_K": np.eye(3),
            "rgb_distortion": [0, 0, 0, 0],
            "depth_pixel_to_ray": np.diag([0.1, 0.1, 1]),
            "T_rgb_depth_m": np.eye(4),
        })
        depth = np.zeros((480, 640), dtype=np.uint16)
        depth[0, :2] = [900, 700]
        _, aligned = alignment.apply(np.zeros((480, 640, 3), dtype=np.uint8), depth)
        self.assertEqual(aligned[0, 0], 700)
        self.assertEqual(np.count_nonzero(aligned), 1)

    def test_dark_depth_pixels_have_no_guessed_distance(self):
        depth = np.zeros((480, 640), dtype=np.uint16)
        depths_m = landmark_depths(depth, np.repeat([[100, 100]], 21, axis=0))
        self.assertTrue(np.isnan(depths_m).all())

    def test_result_distinguishes_missing_hand_depth_and_camera(self):
        blank = result_record(0, "astra_rgb_optical", (100, 200))
        self.assertEqual((blank["status"], blank["hand_detected"]), ("no_hand", False))
        self.assertEqual(blank["timestamp_monotonic_ns"], 200)
        empty = np.empty((0, 3))
        hand = Hand(np.empty((21, 2)), empty, empty, np.array([], dtype=int))
        missing = result_record(1, "astra_rgb_optical", (101, 201), [hand])
        self.assertEqual((missing["status"], missing["hand_detected"]), ("depth_unavailable", True))
        error = result_record(2, "astra_rgb_optical", (102, 202), camera_error=True)
        self.assertEqual((error["status"], error["hand_detected"]), ("camera_error", None))
        self.assertIsNone(error["distance_m"])

    def test_point_and_capsule_distances_use_metres(self):
        points = np.array([[0.2, 0.2, 0.7], [0.6, 0.2, 0.7]])
        hand = Hand(np.empty((21, 2)), points, points, np.array([0, 8]))
        result = result_record(0, "astra_rgb_optical", (100, 200), [hand], [0.1, 0.2, 0.7])
        self.assertEqual(result["status"], "ok")
        self.assertEqual(result["landmarks"][1]["id"], 8)
        self.assertAlmostEqual(result["distance_m"], 0.1)
        distance, index, link, _ = nearest_capsule(
            points, [("link", [0, 0.2, 0.7], [0, 0.2, 0.8], 0.025)],
        )
        self.assertAlmostEqual(distance, 0.175)
        self.assertEqual((index, link), (0, "link"))


if __name__ == "__main__":
    unittest.main()
