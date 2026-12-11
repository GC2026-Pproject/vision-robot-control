"""Offline tests: synthetic vision, actual motion scheduler with a fake ROS action server."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import urllib.request

from dashboard import Dashboard
from proximity import DistancePolicy, Gate, MAX_AGE, WorkspaceGate

ROOT = Path(__file__).resolve().parent


class GateTests(unittest.TestCase):
    def setUp(self):
        # Exercise the generic state machine with an independent threshold fixture.
        self.g = Gate(zones=(.10, .20, .12, .22))
        self.t = 0
        self.clear(52)

    def send(self, kind, d=None):
        self.t = round(self.t+.1, 3)
        self.g.observation(self.t, kind, d, "집게", self.t)
        return self.g.view(self.t)

    def clear(self, n):
        for _ in range(n):
            state = self.send("clear")
        return state

    def test_boundaries(self):
        for d, speed in ((.25,1),(.20,1),(.19999,.5),(.10,.5),(.09999,0)):
            self.assertEqual(self.send("hand",d)["speed"], speed)
        self.assertEqual(self.send("hand", .42)["speed"], 0)
        for _ in range(7):
            self.send("hand", .42)
        self.assertEqual(self.g.view(self.t)["speed"], 1)

    def test_partial_depth_requires_separation_and_never_allows_full_speed(self):
        for bound, speed in ((.25,.5),(.1,.5),(.09999,0),(0,0),(.1,0)):
            state = self.send("hand_bound",bound)
            self.assertEqual(state["speed"],speed)
            self.assertTrue(state["distance_bound"])
        self.assertFalse(self.send("hand",.25)["distance_bound"])

    def test_recovery_uses_current_distance_after_depth_loss_or_close_stop(self):
        for distance, expected in ((.15,.5),(.08,0),(.15,0),(.15,0),(.15,0),(.15,.5),(.24,.5)):
            self.assertEqual(self.send("hand",distance)["speed"], expected)
        self.send("hand", .15)
        loss = self.send("invalid")
        self.assertEqual(loss["speed"], 0)
        self.assertIsNone(loss["distance"])
        recovered = self.send("hand", .15)
        self.assertEqual(recovered["mode"], "SLOW")
        self.assertEqual(recovered["epoch"], loss["epoch"])
        self.assertIsNone(recovered["remaining"])

    def test_stale_frame_cannot_release_stop_but_next_fresh_hand_can(self):
        self.send("hand", .15)
        self.t += MAX_AGE + .1
        expired = self.g.view(self.t)
        self.assertEqual(expired["speed"], 0)
        self.g.observation(self.t-.6, "hand", .24, "집게", self.t)
        self.assertEqual(self.g.view(self.t)["speed"], 0)
        self.assertEqual(self.send("hand", .08)["speed"], 0)
        self.assertEqual(self.send("hand", .10)["mode"], "STOP")

    def test_one_rgb_only_clear_withholds_commands_until_next_rgbd(self):
        previous = self.g.view(self.t)
        wait = self.send("rgb_clear_unsynced")
        self.assertEqual((wait["mode"], wait["speed"], wait["epoch"]), ("SYNC_WAIT", 0, previous["epoch"]))
        self.assertAlmostEqual(wait["age"], .1)
        self.assertEqual(self.send("clear")["mode"], "RUN")
        self.send("rgb_clear_unsynced")
        self.assertEqual(self.send("hand", .15)["speed"], .5)
        self.assertEqual(self.send("rgb_clear_unsynced")["mode"], "UNKNOWN")
        self.assertEqual(self.send("hand", .08)["speed"], 0)
        self.assertEqual(self.send("rgb_clear_unsynced")["speed"], 0)
        self.assertEqual(self.send("clear")["remaining"], 3)

    def test_rgb_only_absence_cannot_refresh_watchdog_or_mask_close_hand(self):
        self.send("rgb_clear_unsynced")
        self.assertEqual(self.g.view(self.t+MAX_AGE-.09)["mode"], "UNKNOWN")
        self.clear(34)
        epoch = self.send("rgb_clear_unsynced")["epoch"]
        self.assertEqual(self.send("hand", .08)["epoch"], epoch+1)
        self.clear(34)
        self.send("rgb_clear_unsynced")
        self.assertEqual(self.send("rgb_clear_unsynced")["mode"], "UNKNOWN")
        self.assertEqual(self.send("clear")["mode"], "REACQUIRE")
        self.assertEqual(self.send("clear")["mode"], "RUN")

    def test_gap_between_fresh_decisions_invalidates_outstanding_motion(self):
        previous = self.send("hand", .15)
        self.t += MAX_AGE
        current = self.send("hand", .15)
        self.assertEqual(current["mode"], "SLOW")
        self.assertEqual(current["epoch"], previous["epoch"] + 1)

    def test_requires_three_seconds_of_consecutive_absence(self):
        self.send("hand",.05)
        self.assertEqual(self.clear(30)["mode"],"WAIT")
        rediscovered = self.send("hand",.16)
        self.assertEqual(rediscovered["last_reset"], "손 재검출")
        self.assertEqual(rediscovered["speed"], 0)
        for _ in range(3):
            self.send("hand",.16)
        self.assertEqual(self.g.view(self.t)["speed"], .5)
        self.send("hand",.05)
        self.assertEqual(self.clear(1)["remaining"],3)
        self.assertEqual(self.clear(29)["speed"],0)
        self.assertEqual(self.clear(1)["mode"],"RUN")

    def test_sensor_fault_and_stale(self):
        self.assertEqual(self.send("invalid")["speed"],0)
        self.assertEqual(self.clear(1)["mode"], "REACQUIRE")
        stale = self.g.view(self.t+MAX_AGE+.01)
        self.assertEqual(stale["last_reset"], "최신 비전 입력 없음")
        self.t += 2
        self.assertEqual(self.clear(1)["mode"], "REACQUIRE")
        self.assertEqual(self.clear(1)["speed"], 1)
        self.g.observation(self.t-1, "clear", None,"", self.t)
        self.assertEqual(self.g.view(self.t)["mode"],"UNKNOWN")

    def test_two_clear_frames_must_be_consecutive_and_hand_loss_keeps_three_seconds(self):
        self.send("invalid")
        self.assertEqual(self.clear(1)["speed"], 0)
        self.send("invalid")
        self.assertEqual(self.clear(1)["speed"], 0)
        self.assertEqual(self.clear(1)["speed"], 1)
        self.send("unmeasured_hand")
        self.assertEqual(self.clear(1)["remaining"], 3)
        self.assertEqual(self.clear(29)["speed"], 0)
        self.assertEqual(self.clear(1)["speed"], 1)

    def test_depth_loss_restarts_countdown_and_preserves_reason(self):
        self.send("hand",.06)
        self.clear(29)
        self.t += .1
        self.g.observation(self.t, "invalid", None, "손 관절의 깊이 누락", self.t)
        self.assertEqual(self.g.view(self.t)["speed"], 0)
        state = self.clear(1)
        self.assertEqual(state["remaining"], 3)
        self.assertEqual(state["last_reset"], "손 관절의 깊이 누락")
        self.assertEqual(self.clear(30)["mode"], "RUN")
        self.assertEqual(self.send("hand", .173)["speed"], .5)

    def test_jitter_at_thresholds_and_single_missed_hand(self):
        self.send("hand", .198)
        for distance in [.201, .195, .213, .208, .219]:
            self.assertEqual(self.send("hand", distance)["mode"], "SLOW")
        self.assertEqual(self.clear(1)["mode"], "SLOW")
        self.assertEqual(self.send("hand", .195)["speed"], .5)
        self.assertEqual(self.send("hand", .099)["speed"], 0)
        for distance in [.10, .117, .121, .115, .122, .121, .122]:
            self.assertEqual(self.send("hand", distance)["mode"], "STOP")
        self.assertEqual(self.send("hand", .125)["mode"], "SLOW")
        for _ in range(3):
            self.assertEqual(self.send("hand", .221)["speed"], .5)
        self.assertEqual(self.send("hand", .221)["speed"], 1)
        self.send("hand", .15)
        self.assertEqual(self.clear(3)["speed"], .5)
        self.assertEqual(self.clear(1)["speed"], 1)

    def test_no_hand_only_cannot_be_replayed(self):
        for _ in range(60):
            self.g.observation(self.t, "clear",None,"",self.t)
        self.assertEqual(self.g.view(self.t)["speed"], 0)
        self.assertEqual(self.send("hand", float("nan"))["speed"],0)


class Duration:
    def __init__(self,seconds):
        self.seconds = seconds
    def to_msg(self):
        return self.seconds


def check(ok,msg):
    if not ok:
        raise RuntimeError(msg)


def load_bridge():
    scope = dict(__name__="test_bridge", Follower=object, require=check, Gate=Gate, WorkspaceGate=WorkspaceGate, DistancePolicy=DistancePolicy,
                 IDS=list(range(11,17)), UNIT=math.tau/4096, math=math, NAMES=list("abcdef"),
                 JointTrajectoryPoint=lambda **kw:NS(**kw), Duration=Duration,
                 FollowJointTrajectory=NS(Goal=lambda:NS(trajectory=NS(points=[]))))
    exec(compile((ROOT/"guard_bridge.py").read_text(encoding="utf-8"),"guard_bridge","exec"),scope)
    return scope["GuardedFollower"]


class MotionTests(unittest.TestCase):
    def test_wait_for_clearance_then_send_one_continuous_trajectory(self):
        node = load_bridge()()
        node.limits = [(0,4095)]*6
        node.torque = node.prepare_speed_control = lambda: None
        node.sample = lambda: {}
        node.scale_ready = True
        node.requested_scale = node.initial_scale = 1.
        speeds = iter([0., 0., .5])
        node.vision_speed = lambda **_: next(speeds)
        submitted = []
        def send(goal):
            submitted.append(goal.trajectory.points)
            return NS(done=lambda: True, result=lambda: NS(accepted=True))
        node.action = NS(send_goal_async=send)
        node.wait = lambda future, _: future
        node.confirm_waypoint = lambda handle: None
        node.play(dict(actions=[[i*.125]*6 for i in range(1,10)], interval=.05, phase="ACT"))
        self.assertEqual(len(submitted), 1)
        points = submitted[0]
        self.assertEqual([p.positions[0] for p in points], [i*.125 for i in range(1,10)])
        self.assertEqual(points[0].velocities, [0.]*6)
        self.assertEqual(points[-1].velocities, [0.]*6)
        self.assertAlmostEqual(points[4].velocities[0], .125/.05)
        times = [0.] + [p.time_from_start for p in points]
        gaps = [b-a for a,b in zip(times,times[1:])]
        self.assertTrue(all(gap > 0 for gap in gaps))
        self.assertGreater(gaps[0], gaps[4])
        self.assertGreater(gaps[-1], gaps[4])
        self.assertEqual(node.cursor,9)

    def test_ramp_up_then_immediate_stop_even_without_feedback_ack(self):
        from unittest.mock import patch
        node = load_bridge()()
        node.latest = {"held": NS(header=NS(stamp=NS(sec=0, nanosec=0)), speed_scaling_factor=0.)}
        node.scale_stamp, node.scale_sent_at = 1, 0.
        node.requested_scale, node.scale_ready = 0., True
        def publish(factor):
            node.requested_scale, node.scale_ready = factor, False
            node.scale_sent_at = now
        node.publish_scale = publish
        for now, target, expected in [(0.,1.,0.), (.225,1.,.5), (.45,1.,1.), (.451,.25,.25), (.452,0.,0.)]:
            with patch("time.monotonic", return_value=now):
                node.sync_scale(target)
            self.assertAlmostEqual(node.requested_scale, expected)
            node.scale_ready = now < .45

    def test_ui_serves_demo_state(self):
        ui=Dashboard(0)
        try:
            url=f"http://127.0.0.1:{ui.server.server_port}"
            with urllib.request.urlopen(url) as res:
                self.assertIn("작업 모니터",res.read().decode())
            with urllib.request.urlopen(url+"/state") as res:
                self.assertEqual(json.load(res)["speed"],0)
        finally:
            ui.close()


if __name__ == "__main__":
    unittest.main()

