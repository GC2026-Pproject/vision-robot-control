"""Exercise the ACT loop with simulated GPU and ROS endpoints."""
import math
import sys
import time
import unittest
from unittest.mock import Mock, patch

from supervised_act import dispatch, follow_act, home_path


class HomePathTests(unittest.TestCase):
    def test_home_has_exact_endpoint_and_bounded_speed_for_short_and_long_travel(self):
        start = [2048]*6
        self.assertEqual(home_path(start,start,20), [])
        for delta in (1,31,1423,-1423):
            target = [2048+delta,2050,2048,2048,2048,2048]
            rows = home_path(start,target,20)
            self.assertEqual(rows[-1],radians(target))
            before = radians(start)
            for row in rows:
                self.assertLessEqual(max(abs(math.degrees(x-y))*20 for x,y in zip(row,before)),10.000001)
                before = row
            if abs(delta)==1423:
                self.assertEqual(len(rows),259)


def radians(ticks):
    return [(value - 2048) * math.tau / 4096 for value in ticks]


class TransferTests(unittest.TestCase):
    def setUp(self):
        self.start = [2039, 901, 3045, 3057, 2057, 2029]
        self.path = [radians([self.start[0] + i / 8, *self.start[1:]]) for i in range(100)]
        self.limits = [(0, 4095), (830, 3129), (0, 3140), (0, 4095), (0, 4095), (0, 4095)]
        self.bridge = Mock()
        self.bridge.state = dict(ticks=self.start, held=self.start, speed=1.0, epoch=0)

    def test_live_loop_sends_original_actions_without_contact_prediction(self):
        cam = Mock()
        cam.failed.is_set.return_value = self.bridge.dead.is_set.return_value = False
        cam.observation.side_effect = lambda seq: ({"seq": seq}, time.monotonic())
        predict = Mock(return_value=dict(seq=1, actions_rad=self.path))
        cycle = Mock()
        cycle.placed_at_home.return_value = True
        with patch.dict(sys.modules, box_cycle=Mock(BoxCycle=Mock(return_value=cycle)),
                        live_act=Mock(predict=predict)), patch("run_act.verify_path") as geometry:
            follow_act(cam, self.bridge, self.bridge.ui, self.limits, None, .05)
        geometry.assert_not_called()
        self.bridge.send.assert_called_once()
        sent = self.bridge.send.call_args.args[0]
        self.assertIs(sent["actions"], self.path)
        self.assertEqual(sent["interval"], .05)

    def test_hand_hold_and_changed_vision_epoch_withhold_the_batch(self):
        for speed, epoch in [(0., 0), (.5, 1)]:
            with self.subTest(speed=speed, epoch=epoch):
                self.bridge.state.update(speed=speed, epoch=epoch)
                dispatch(self.bridge, self.limits, self.path, "ACT", .05, prediction_epoch=0)
                self.bridge.send.assert_not_called()

    def test_return_shoulder_is_bounded_without_dropping_or_editing_predictions(self):
        path = [row.copy() for row in self.path]
        path[85][1] = -1.8788584470748901
        original = [row.copy() for row in path]
        dispatch(self.bridge, self.limits, path, "ACT", .05, prediction_epoch=0)
        sent = self.bridge.send.call_args.args[0]
        expected = [row.copy() for row in original]
        expected[85][1] = (830 - 2048) * (math.tau / 4096)
        self.assertEqual(sent["actions"], expected)
        self.assertEqual(sent["interval"], .05)
        self.assertEqual(path, original)
        note = self.bridge.ui.mark.call_args.kwargs["path_note"]
        self.assertIn("ID 12 823.2→830틱", note)

    def test_each_joint_uses_its_own_reported_lower_and_upper_bounds(self):
        limits = [(100+j,3500-j) for j in range(6)]
        path = [radians([0]*6), radians([4095]*6), self.path[-1]]
        dispatch(self.bridge, limits, path, "ACT", .05, prediction_epoch=0)
        sent = self.bridge.send.call_args.args[0]["actions"]
        self.assertEqual(sent, [radians([lo for lo,_ in limits]), radians([hi for _,hi in limits]), path[-1]])

    def test_bridge_sends_the_corrected_shoulder_and_subsequent_return_targets(self):
        from test_supervised import load_bridge
        node = load_bridge()()
        node.limits = self.limits
        node.sample = lambda: {}
        node.torque = node.prepare_speed_control = lambda: None
        node.vision_speed = lambda **kwargs: 1.
        node.scale_ready = True
        node.wait = lambda future, timeout: future
        node.action = Mock()
        node.action.send_goal_async.return_value.result.return_value.accepted = True
        node.confirm_waypoint = Mock()
        self.bridge.send.side_effect = node.play
        self.path[85][1] = -1.8788584470748901
        dispatch(self.bridge, self.limits, self.path, "ACT", .05, prediction_epoch=0)
        waypoints = [point.positions for call in node.action.send_goal_async.call_args_list
                     for point in call.args[0].trajectory.points]
        self.assertEqual(node.cursor, 100)
        self.assertEqual(len(waypoints), 100)
        self.assertEqual(waypoints[85][1], (830-2048) * (math.tau/4096))
        self.assertEqual(waypoints[86:], self.path[86:])

    def test_bounded_targets_are_withheld_on_hand_stop_or_epoch_change(self):
        self.path[-1][1] = -1.8788584470748901
        for speed, epoch in [(0.,0), (.5,1)]:
            self.bridge.state.update(speed=speed, epoch=epoch)
            dispatch(self.bridge, self.limits, self.path, "ACT", .05, prediction_epoch=0)
        self.bridge.send.assert_not_called()

    def test_whole_batch_rejects_nonfinite_and_non_single_turn_targets(self):
        for value in [float("nan"), float("inf"), -math.tau, math.tau]:
            with self.subTest(value=value):
                path = [row.copy() for row in self.path]
                path[-1][1] = value
                with self.assertRaisesRegex(ValueError, "ID 12"):
                    dispatch(self.bridge, self.limits, path, "ACT", .05, prediction_epoch=0)
                self.bridge.send.assert_not_called()

    def test_home_outside_motor_limits_is_still_rejected(self):
        self.path[-1][1] = radians([829])[0]
        with self.assertRaisesRegex(ValueError, "ID 12"):
            dispatch(self.bridge, self.limits, self.path, "시작 자세", .05)
        self.bridge.send.assert_not_called()

    def test_start_pose_path_uses_motor_limits_without_contact_prediction(self):
        with patch("run_act.verify_path") as geometry:
            dispatch(self.bridge, self.limits, self.path, "시작 자세", .05)
        geometry.assert_not_called()
        self.assertIs(self.bridge.send.call_args.args[0]["actions"], self.path)
