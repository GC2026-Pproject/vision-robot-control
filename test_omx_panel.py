"""Operator controls tested on loopback with simulated workers, without Docker or robot devices."""
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from omx_panel import Operator, make_server
from supervised_act import connect_follower, move_to_training_start


class HomeTests(unittest.TestCase):
    def test_running_driver_is_attach_only_even_if_hand_is_visible(self):
        module = Mock(NAME="follower")
        cam = Mock()
        with patch.dict(sys.modules, run_follower_act=module), \
             patch("supervised_act.subprocess.check_output", return_value="follower\n"):
            self.assertTrue(connect_follower(cam, Mock(), ["docker"], "/dev/follower", False, Mock()))
        module.driver.assert_called_once_with(["docker"], Path("/dev/follower"), stop=False, reuse_only=True)
        cam.ready.assert_not_called()

    def test_cold_activation_waits_and_rechecks_vision_at_driver_start(self):
        module = Mock(NAME="follower")
        cam, stage = Mock(), Mock()
        cam.ready.side_effect = [False, True]
        cam.failed.is_set.return_value = False
        cam.lock = threading.Lock()
        cam.preflight.view.return_value = {"reason": "시작 전 손 검출", "remaining": None}
        with patch.dict(sys.modules, run_follower_act=module), \
             patch("supervised_act.subprocess.check_output", return_value=""):
            self.assertTrue(connect_follower(cam, Mock(), ["docker"], "/dev/follower", False, stage))
        self.assertIn("손 검출", stage.call_args_list[0].args[0])
        module.driver.assert_called_once_with(["docker"], Path("/dev/follower"), stop=False, activation_check=cam.ready)

    def test_home_uses_supervised_waypoints_and_skips_an_existing_goal(self):
        target = [2039, 901, 3045, 3057, 2057, 2029]
        initial = target.copy()
        initial[1] += 20
        bridge = Mock()
        bridge.result.return_value = {"held": initial, "ticks": initial}
        with patch.dict(sys.modules, run_act=Mock(TRAINING_START=target),
                        run_follower_act=Mock(DATASET_FPS=20)), \
             patch("supervised_act.next_observation") as observe, patch("supervised_act.dispatch") as dispatch:
            move_to_training_start(None, bridge, ["limits"])
            observe.assert_called_once()
            bridge.send.assert_called_once_with({"op": "state"})
            _, limits, path, phase, interval = dispatch.call_args.args
            self.assertEqual((limits, phase, interval), (["limits"], "시작 자세", .05))
            self.assertEqual([round(2048 + angle * 4096 / math.tau) for angle in path[-1]], target)
            dispatch.reset_mock()
            bridge.result.return_value = {"held": target, "ticks": initial}
            self.assertEqual(move_to_training_start(None, bridge, limits)["ticks"], initial)
            dispatch.assert_not_called()


@unittest.skipUnless(os.name == "posix", "Ubuntu worker file descriptors")
class OperatorTests(unittest.TestCase):
    def test_failure_reason_survives_worker_exit_and_monitor_restart(self):
        operator = Operator([])
        reader, writer = os.pipe()
        os.set_blocking(reader, False)
        operator.mode = operator.desired = "live"
        operator.proc, operator.fd = Mock(), reader
        operator.proc.poll.return_value = None
        with os.fdopen(writer, "wb", buffering=0) as stream:
            stream.write(b'62345\n{"sta')
            operator.tick()
            self.assertEqual(operator.port, 62345)
            stream.write('ge":"GPU 연결"}\n'.encode())
            operator.tick()
            self.assertEqual(operator.snapshot()["stage"], "GPU 연결")
            stream.write('{"error":"GPU 인증 실패"}\n'.encode())
        operator.proc.poll.return_value = 1
        operator.tick()
        self.assertEqual(operator.desired, "monitor")
        self.assertEqual(operator.snapshot()["error"], "ACT · GPU 인증 실패")
        with patch("omx_panel.subprocess.Popen", return_value=Mock()) as launcher:
            operator.tick()
            self.assertIn("--monitor", launcher.call_args.args[0])
            self.assertEqual(operator.snapshot()["error"], "ACT · GPU 인증 실패")
        operator.close_fd()

    def test_can_cancel_a_handoff_while_previous_monitor_is_releasing_camera(self):
        operator = Operator([])
        operator.mode, operator.port, operator.proc = "monitor", 62345, Mock()
        operator.proc.poll.return_value = None
        self.assertTrue(operator.request("home", operator.ticket))
        operator.tick()
        self.assertIn("종료 대기", operator.snapshot()["stage"])
        self.assertTrue(operator.request("stop", operator.ticket))
        operator.proc.poll.return_value = 130
        operator.tick()
        self.assertEqual(operator.desired, "monitor")

    def test_real_process_handoff_and_http(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "supervised_act.py").write_text(
                "import os, sys, time\n"
                "from pathlib import Path\n"
                "mode = sys.argv[1][2:]\n"
                "with open(Path(__file__).with_name('visits'),'a') as f: print(mode,file=f)\n"
                "with os.fdopen(int(sys.argv[sys.argv.index('--panel-fd')+1]), 'w') as fd: print(62345,file=fd)\n"
                "if mode in ('home','launch'): sys.exit(0)\n"
                "try: time.sleep(60)\n"
                "except KeyboardInterrupt: pass\n", encoding="utf-8")
            operator = Operator([])
            server = make_server(operator, 0)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            base = "http://127.0.0.1:" + str(server.server_port)

            def wait_for(predicate):
                until = time.monotonic() + 5
                while time.monotonic() < until:
                    operator.tick()
                    if predicate():
                        return
                    time.sleep(.015)
                self.fail(str(operator.snapshot()))

            def post(command, ticket, origin=base):
                request = Request(base + "/command/" + command, method="POST", data=b"",
                                  headers={"Origin": origin, "X-OMX-Ticket": ticket})
                try:
                    with urlopen(request, timeout=2) as response:
                        return response.status
                except HTTPError as exc:
                    with exc:
                        return exc.code

            try:
                with patch("omx_panel.ROOT", root):
                    wait_for(lambda: "home" in operator.snapshot()["actions"])
                    with urlopen(base + "/state", timeout=2) as r:
                        ticket = json.load(r)["ticket"]
                    self.assertEqual(post("live", ticket, "http://other.invalid"), 403)
                    self.assertEqual(post("live", ""), 409)
                    self.assertEqual(post("launch", ticket), 202)
                    self.assertEqual(post("live", ticket), 409)
                    wait_for(lambda: operator.snapshot()["message"] == "팔로워 드라이버 연결 완료" and operator.port)
                    self.assertEqual(post("home", operator.snapshot()["ticket"]), 202)
                    wait_for(lambda: operator.snapshot()["message"] == "시작 자세 명령 완료" and operator.port)
                    self.assertEqual(post("live", operator.snapshot()["ticket"]), 202)
                    wait_for(lambda: operator.mode == "live" and operator.port)
                    self.assertEqual(post("stop", operator.snapshot()["ticket"]), 202)
                    wait_for(lambda: "live" in operator.snapshot()["actions"])
                    self.assertEqual((root / "visits").read_text().splitlines(),
                                     ["monitor", "launch", "monitor", "home", "monitor", "live", "monitor"])
            finally:
                operator.shutdown()
                server.shutdown()
                server.server_close()
