"""Offline regressions for latest-frame capture, hand ROI geometry and distance profiles."""
import threading
import time
import unittest
from collections import deque
from unittest.mock import Mock, patch

import cv2
import numpy as np

from camera_supervisor import CameraSupervisor, pair_issue, read_pair
from geometry import RGBDAlignment
from hand_tracker import HandTracker
from proximity import DistancePolicy, WorkspaceGate
from evaluator import zone
from hand_distance import ArmEnvelope
from pathlib import Path


def calibration():
    k = np.array([[560., 0, 320.], [0, 560., 240.], [0, 0, 1.]])
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(np.array([.01, -.015, .005]))[0]
    transform[:3, 3] = [.027, -.002, .003]
    return dict(size=[640, 480], rgb_K=k, depth_pixel_to_ray=np.linalg.inv(k),
                T_rgb_depth_m=transform, rgb_distortion=[0.]*5)


class VisionPipelineTests(unittest.TestCase):
    def test_rgb_does_not_wait_for_an_unfinished_depth_read(self):
        cap = Mock()
        cap.read.return_value = True, np.zeros((480, 640, 3), np.uint8)
        cap.get.return_value = 0
        pool = Mock()
        pending = pool.submit.return_value
        pending.done.return_value = False
        frame, state = read_pair(cap, None, None, pool, None)
        self.assertIsNone(frame[2])
        self.assertTrue(frame[3])
        pending.result.assert_not_called()
        self.assertFalse(pair_issue(0.049, 0.))
        self.assertTrue(pair_issue(0.050, 0.))
        depth = np.ones((480, 640), np.uint16)
        pending.done.return_value = True
        pending.result.return_value = time.monotonic(), depth, 1
        frame, state = read_pair(cap, None, None, pool, state)
        self.assertIs(frame[2], depth)
        self.assertFalse(frame[3])

    def test_no_hand_bypasses_alignment_and_shutdown_wakes_analyzer(self):
        cam = CameraSupervisor.__new__(CameraSupervisor)
        cam.lock = threading.Lock()
        cam.frame_ready = threading.Condition(cam.lock)
        cam.preview_ready = threading.Condition()
        cam.stop = threading.Event()
        cam.poses = deque()
        cam.raw = cam.bridge = None
        cam.align = Mock()
        cam.align.rectify_color.side_effect = lambda color: color
        cam.compare_team = cam.terminal_diagnostics = False
        cam.num_hands = 1
        cam.preflight = WorkspaceGate()
        cam.ui = Mock(metrics=None)
        analyzed = threading.Event()
        cam.ui.mark.side_effect = lambda **kw: analyzed.set()
        color = np.random.default_rng(2).integers(0, 255, (480,640,3), dtype=np.uint8)
        with patch("camera_supervisor.HandTracker") as ctor:
            ctor.return_value.__enter__.return_value.detect_pixels.return_value = []
            worker = threading.Thread(target=cam.analyze, daemon=True)
            worker.start()
            try:
                stamp = time.monotonic()
                with cam.frame_ready:
                    cam.raw = stamp, color, np.full((480,640), 800, np.uint16), "", stamp, stamp
                    cam.frame_ready.notify()
                self.assertTrue(analyzed.wait(2))
            finally:
                cam.shutdown()
                worker.join(2)
        self.assertFalse(worker.is_alive())
        ctor.assert_called_once_with(num_hands=1)
        cam.align.align_hands.assert_not_called()

    def test_roi_matches_full_projection_at_two_overlapping_depth_edges(self):
        align = RGBDAlignment(calibration())
        depth = np.full((480, 640), 1321, np.uint16)
        depth[70:270, 50:320] = 741
        depth[:, 257:263] = 0
        hands = [np.array([[230, 130], [284, 207]]), np.array([[273, 191], [330, 290]])]
        full = align.align_depth(depth)
        roi = align.align_hands(depth, hands)
        mask = np.zeros_like(depth, bool)
        for (x0, y0), (x1, y1) in hands:
            mask[y0-24:y1+25, x0-24:x1+25] = True
        np.testing.assert_array_equal(roi[mask], full[mask])
        self.assertFalse(roi[~mask].any())

    def test_palm_adds_the_requested_five_rgb_landmarks(self):
        k = calibration()["rgb_K"]
        pixels = np.c_[310. + np.arange(21), 220. + np.arange(21)]
        depth = np.full((480,640), 851, np.uint16)
        hands = HandTracker.attach_depth([pixels], depth, k, np.eye(4), fingertips_only=True, include_palm=True)
        np.testing.assert_array_equal(hands[0].landmarks_px, pixels[[4,8,12,16,20,0,5,9,13,17]])
        self.assertEqual(len(hands[0].valid_indices), 10)

    def test_base_link_is_excluded_and_the_upper_arm_is_selectable(self):
        arm = ArmEnvelope(Path(__file__).parent / "models/mujoco/omx/scene.xml")
        arm.update([2048]*6)
        self.assertEqual({b[0] for b in arm.arm_boxes}, {f"link{i}" for i in range(1,8)})
        self.assertEqual({b[0] for b in arm.gripper_boxes}, {"link5","link6","link7"})
        _, geom, lo, hi, _ = next(b for b in arm.arm_boxes if b[0] == "link2")
        center = (lo + hi)/2 @ arm.data.geom_xmat[geom].reshape(3,3).T + arm.data.geom_xpos[geom]
        self.assertAlmostEqual(arm.nearest(center[None], margin_m=0., boxes=arm.arm_boxes)[0], 0.)
        self.assertGreater(arm.nearest(center[None], margin_m=0., boxes=arm.gripper_boxes)[0], .05)

    def test_wide_preset_is_consistent_in_gate_and_offline_report(self):
        policy = DistancePolicy("wide", .5, "arm")
        gate = WorkspaceGate(policy)
        for t, cm, expected in [(1., 25, .75), (1.1, 18, .5), (1.2, 10, .25), (1.3, 5, 0.)]:
            gate.observation(t, "hand", {"gripper": cm/100}, "", t)
            self.assertEqual(gate.view(t)["speed"], expected)
            name = "near" if expected == 0 else f"slow{int(expected*100)}"
            self.assertEqual(zone(dict(kind="hand", d=cm*10), policy), name)
        for t in (1.4, 1.65, 1.95):
            gate.observation(t, "clear", None, "", t)
        self.assertEqual(gate.view(1.95)["speed"], 1.)
        self.assertEqual(gate.view(1.95)["distance_scope"], "로봇팔")
