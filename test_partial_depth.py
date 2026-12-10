import itertools
from types import SimpleNamespace as NS
import unittest

import numpy as np

from hand_distance import ArmEnvelope


class PartialDepthTests(unittest.TestCase):
    def setUp(self):
        self.arm = ArmEnvelope.__new__(ArmEnvelope)
        corners = np.array(list(itertools.product((-.04,.04), repeat=3)))
        self.arm.boxes = [("link0",0,corners.min(axis=0),corners.max(axis=0),corners)]
        self.arm.data = NS(geom_xmat=np.eye(3).reshape(1,9),geom_xpos=np.array([[0.,0.,1.]]))
        self.k = np.array([[500.,0.,320.],[0.,500.,240.],[0.,0.,1.]])

    def hand(self, pixels, depths, missing=()):
        valid = [i for i in range(5) if i not in missing]
        points = np.c_[pixels,np.ones(5)] @ np.linalg.inv(self.k).T * depths[:,None]
        return NS(valid_indices=valid,landmarks_px=pixels,points_base_m=points[valid])

    def test_missing_tip_in_front_of_arm_requires_pause(self):
        pixels = np.tile([545.,240.],(5,1))
        pixels[1] = [320.,240.]
        hand = self.hand(pixels,np.ones(5),[1])
        d,_,partial = self.arm.hand_distance([hand],np.eye(4),self.k)
        self.assertTrue(partial)
        self.assertEqual(d,0)

    def test_side_separation_is_a_lower_bound_over_possible_missing_depths(self):
        rng = np.random.default_rng(19)
        for _ in range(20):
            pixels = rng.uniform([490,170],[550,285],size=(5,2))
            depths = rng.uniform(.6,1.7,size=5)
            partial = self.hand(pixels,depths,[1,3])
            d,_,is_bound = self.arm.hand_distance([partial],np.eye(4),self.k)
            self.assertTrue(is_bound)
            self.assertGreater(d,.1)
            for tip_depth in (.5,1.,2.8):
                depths[[1,3]] = tip_depth
                complete = self.hand(pixels,depths)
                measured,_,_ = self.arm.hand_distance([complete],np.eye(4),self.k)
                self.assertLessEqual(d,measured+1e-9)
                near = self.hand(np.tile([320.,240.],(5,1)),np.ones(5))
                self.assertEqual(self.arm.hand_distance([partial,near],np.eye(4),self.k)[0],0)

    def test_sparse_or_out_of_image_cannot_release_motion(self):
        pixels = np.tile([500.,240.],(5,1))
        with self.assertRaises(ValueError):
            self.arm.hand_distance([self.hand(pixels,np.ones(5),range(5))],np.eye(4),self.k)
        pixels[4,0]=660
        with self.assertRaises(ValueError):
            self.arm.hand_distance([self.hand(pixels,np.ones(5),[4])],np.eye(4),self.k)

    def test_fingertip_only_uses_five_depth_windows_and_ignores_knuckles(self):
        from pathlib import Path
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parent / "vision"))
        from hand_tracker import FINGERTIP_IDS, HandTracker
        pixels = np.tile([320., 240.], (21,1))
        depth = np.zeros((480,640), dtype=np.uint16)
        for i, k in enumerate(FINGERTIP_IDS):
            x, y = 450+i*20, 230
            pixels[k] = [x,y]
            depth[y-2:y+3,x-2:x+3] = 950+i*10
        hands = HandTracker.attach_depth([pixels], depth, self.k, np.eye(4), fingertips_only=True)
        self.assertEqual(list(hands[0].valid_indices), list(range(5)))
        self.assertEqual(hands[0].landmarks_px.shape, (5,2))
        np.testing.assert_allclose(hands[0].points_cam_m[:,2], np.arange(.95,1.,.01)[:5])
        self.assertGreater(self.arm.hand_distance(hands,np.eye(4),self.k)[0], .1)
        depth[228:233,448:453] = 0
        depth[230,450] = 700
        partial = HandTracker.attach_depth([pixels], depth, self.k, np.eye(4), fingertips_only=True)
        self.assertEqual(list(partial[0].valid_indices), [1,2,3,4])
        self.assertTrue(self.arm.hand_distance(partial,np.eye(4),self.k)[2])
