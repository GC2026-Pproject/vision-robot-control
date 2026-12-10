from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from camera_supervisor import pose_at_frame
from hand_distance import ArmEnvelope, TIP_MARGIN_M
from proximity import WorkspaceGate


class GripperZonesTests(unittest.TestCase):
    def observe(self, gate, stamp, gripper, kind="hand"):
        samples = dict(gripper=gripper, measured=gripper + TIP_MARGIN_M, gripper_link="집게 오른쪽")
        gate.observation(stamp, kind, samples, "", stamp)
        return gate.view(stamp)

    def test_gripper_only_approach_edges(self):
        for gripper, expected in [(.201, 1.), (.20, .75), (.1001, .75), (.10, .5),
                                  (.0501, .5), (.05, .25), (.0101, .25), (.01, 0.), (.0099, 0.)]:
            with self.subTest(gripper=gripper):
                state = self.observe(WorkspaceGate(), 1., gripper)
                self.assertEqual(state["speed"], expected)
                self.assertEqual(state["distance"], gripper)

    def test_legacy_arm_readings_do_not_override_the_gripper(self):
        for arm in [0., .099, .199, None]:
            for gripper, speed in [(.07, .5), (.035, .25), (.008, 0.)]:
                with self.subTest(arm=arm, gripper=gripper):
                    gate = WorkspaceGate()
                    gate.observation(1., "hand", dict(gripper=gripper, arm=arm), "", 1.)
                    self.assertEqual(gate.view(1.)["speed"], speed)

    def test_retreat_requires_sustained_clearance(self):
        gate = WorkspaceGate()
        self.assertEqual(self.observe(gate, 1., .008)["speed"], 0)
        self.assertEqual(self.observe(gate, 1.1, .02)["speed"], 0)
        self.assertEqual(self.observe(gate, 1.37, .02)["speed"], .25)
        self.assertEqual(self.observe(gate, 1.48, .065)["speed"], .25)
        self.assertEqual(self.observe(gate, 1.75, .065)["speed"], .5)

    def test_partial_depth_respects_both_the_distance_and_the_cap(self):
        for meters, expected in [(0.21,.5), (.11,.5), (.08,.5), (.045,.25), (.01,0.)]:
            gate = WorkspaceGate()
            self.assertEqual(self.observe(gate, 1., meters, "hand_bound")["speed"], expected)

    def test_missing_depth_expiry_and_absence(self):
        gate = WorkspaceGate()
        state = self.observe(gate, 1., .3, kind="hand_bound")
        self.assertTrue(state["distance_bound"])
        self.assertIsNone(state["gripper_measured"])
        self.assertEqual(state["speed"], .5)
        gate.observation(1.1, "hand", {"arm": .30}, "", 1.1)
        self.assertEqual(gate.view(1.1)["speed"], 0.)
        self.observe(gate, 1.2, .008)
        for i in range(31):
            stamp = (13+i)/10
            gate.observation(stamp, "clear", None, "", stamp)
            self.assertEqual(gate.view(stamp)["speed"], 0. if i < 30 else 1.)
        state = gate.view(5.)
        self.assertEqual(state["speed"], 0.)
        self.assertIsNone(state["gripper_measured"])

    def test_fixed_hand_and_board_moving_gripper(self):
        scene = Path(__file__).parent / "models/mujoco/omx/scene.xml"
        arm = ArmEnvelope(scene)
        ticks = [2048]*6
        arm.update(ticks)
        _, geom, lo, hi, _ = next(b for b in arm.gripper_boxes if b[0] == "link6")
        tip = (lo+hi)/2 @ arm.data.geom_xmat[geom].reshape(3,3).T + arm.data.geom_xpos[geom]
        camera = np.eye(4)
        camera[:3, 3] = [.18, .05, -.75]
        k = np.array([[570.,0.,320.],[0.,570.,240.],[0.,0.,1.]])
        xyz = tip-camera[:3, 3]
        u, v, z = k @ xyz
        pixel = np.array([u/z, v/z])
        measured_point = np.linalg.solve(k, [*pixel, 1.])*z + camera[:3, 3]
        hand = SimpleNamespace(valid_indices=range(5), landmarks_px=np.tile(pixel,(5,1)),
                               points_base_m=np.tile(measured_point,(5,1)))
        near, partial = arm.gripper_distance([hand], camera, k)
        self.assertFalse(partial)
        self.assertLess(near["measured"], 1e-6)
        self.assertEqual(near["gripper"], 0.)
        ticks[0] += 1024
        arm.update(ticks)
        far, _ = arm.gripper_distance([hand], camera, k)
        self.assertGreater(far["measured"], .20)
        self.assertAlmostEqual(far["gripper"], far["measured"]-TIP_MARGIN_M)
        jaw_ids = [b[1] for b in arm.gripper_boxes if b[0] in ("link6","link7")]
        old = arm.data.geom_xmat[jaw_ids].copy()
        ticks[-1] += 240
        arm.update(ticks)
        for previous, current in zip(old, arm.data.geom_xmat[jaw_ids]):
            self.assertFalse(np.allclose(previous, current))

    def test_fingertips_at_the_base_do_not_stop_a_distant_gripper(self):
        scene = Path(__file__).parent / "models/mujoco/omx/scene.xml"
        arm = ArmEnvelope(scene)
        arm.update([2048]*6)
        _, geom, lo, hi, _ = next(b for b in arm.boxes if b[0] == "link0")
        tip = (lo+hi)/2 @ arm.data.geom_xmat[geom].reshape(3,3).T + arm.data.geom_xpos[geom]
        hand = SimpleNamespace(valid_indices=range(5), landmarks_px=np.tile([320,240], (5,1)),
                               points_base_m=np.tile(tip, (5,1)))
        self.assertEqual(arm.nearest(hand.points_base_m)[0], 0.)
        distances, partial = arm.gripper_distance([hand], np.eye(4), np.eye(3))
        self.assertFalse(partial)
        self.assertGreater(distances["gripper"], .05)
        gate = WorkspaceGate()
        gate.observation(1., "hand", distances, "", 1.)
        from proximity import distance_scale
        self.assertEqual(gate.view(1.)["speed"], distance_scale(distances["gripper"]*1000))

    def test_frame_time_interpolation(self):
        samples = [(2.02,[2060]*6), (1.98,[2040]*6)]
        np.testing.assert_allclose(pose_at_frame(samples, 2.), [2050]*6)
        self.assertIsNone(pose_at_frame(samples, 2.1))
        self.assertIsNone(pose_at_frame([(1.98,[4094]*6),(2.02,[1]*6)], 2.))
        self.assertEqual(pose_at_frame(samples, 2.05), samples[0][1])


if __name__ == "__main__":
    unittest.main()
