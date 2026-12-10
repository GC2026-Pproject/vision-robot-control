from pathlib import Path
import json
import os
import tempfile
import unittest
from unittest.mock import Mock, patch

from act_metrics import ActRun
from metrics_report import aggregate, close_episodes, read, summarize
from supervised_act import record_act
import supervised_act


class MetricsTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)

    def trial(self, outcome="completed"):
        run = ActRun(self.base)
        run.add("events", .0, "home_start")
        run.add("events", .1, "act_start")
        for index in range(61):
            t=index*.05
            q=[2048+3*min(index,19),2048,2048,2048,2048,2048]
            factor=1 if index<6 else .25 if index<19 else 0
            run.add("robot", t,t+.004, "RUN" if factor==1 else ("SLOW" if factor else "STOP"),
                    "",factor,factor,"ACT 추종",1,0,100,*q)
        for index in range(24):
            t=.15+index*.1
            d=260. if index==0 else (35. if t<.8 else 8.)
            run.add("vision",t,t+.02,"hand",d,d+16.,"손목",5)
        run.add("commands",.31,.25,"ACT 추종",1)
        run.add("commands",.88,0.,"ACT 추종",1)
        if outcome=="completed":
            run.add("events",2.5,"complete_verified")
        run.add("events",2.5,"act_end")
        summary=run.finish(outcome)
        return run,summary

    def test_motion_distance_latency_and_reference(self):
        run,s=self.trial()
        self.assertEqual((s["observed_close_entries"],s["stop_commands"],s["slowdown_commands"]),(1,1,1))
        self.assertEqual(s["to_command_ms_n"],1)
        self.assertAlmostEqual(s["to_command_ms_median"],30.)
        self.assertGreaterEqual(s["to_still_ms_median"],s["to_command_ms_median"])
        self.assertGreater(s["normal_tcp_mm_s"],0)
        self.assertGreater(s["slow_tcp_mm_s"],0)
        self.assertIsNone(s["stop_request_miss_rate"])
        self.assertNotIn("distance_mae_mm", s)
        self.assertTrue(s["success"])
        self.assertAlmostEqual(s["act_duration_s"],2.4)
        self.assertEqual(read(run.folder,"stops")[0]["estimated_clearance_at_still_mm"],"24.0")
        (run.folder/"reference.csv").write_text(
            "label,start_s,end_s,distance_mm\ndistance,0.15,,225\nstop_trial,.20,.24,\n"
            "stop_trial,.8,1.1,\nno_hand,.7,1.7,\n",encoding="utf-8")
        labeled=summarize(run.folder)
        self.assertNotIn("distance_mae_mm", labeled)
        self.assertEqual(labeled["stop_request_miss_rate"],.5)
        self.assertAlmostEqual(labeled["zero_commands_per_10min"],600)
        self.assertEqual(len(read(run.folder,"summary")),1)

    def test_unknown_at_entry_and_interrupted_trials(self):
        frames=[dict(t=t,kind=k,d=d) for t,k,d in
                [(0,"hand",7.5),(.1,"clear",None),(.5,"hand",7.5),(.6,"invalid",None),(.7,"hand",7.5)]]
        self.assertEqual(list(close_episodes(frames)),[])
        self.trial()
        run,s=self.trial("interrupted")
        self.assertFalse(s["success"])
        started=ActRun(self.base)
        pre=started.finish("error")
        self.assertFalse(pre["act_started"])
        self.assertIsNone(pre["act_duration_s"])
        totals=aggregate(self.base)
        self.assertEqual(totals["act_attempts"],2)
        self.assertEqual(totals["verified_success_rate"],.5)

    def test_interrupt_closes_recording_and_notifies_panel(self):
        class UI:
            metrics=None
        messages=[]
        ui=UI()
        with patch.dict(os.environ, OMX_V2_METRICS_DIR=str(self.base)), self.assertRaises(KeyboardInterrupt):
            with record_act(ui,lambda k,v:messages.append(v)):
                ui.metrics.marker("act_start")
                raise KeyboardInterrupt()
        self.assertEqual(json.loads((ui.metrics.folder/"run.json").read_text())["status"],"interrupted")
        self.assertTrue((ui.metrics.folder/"summary.csv").is_file())
        self.assertIn(str(ui.metrics.folder),messages[-1])

    def test_panel_worker_only_starts_a_recorder_in_live_mode(self):
        def fake_work(args, ui, stage):
            if args.live:
                ui.metrics.marker("act_start")
                ui.metrics.marker("complete_verified")
                ui.metrics.marker("act_end")
        ui=Mock(metrics=None)
        ui.server.server_port=12345
        for mode,expected in [("--monitor",0),("--live",1)]:
            read_fd,write_fd=os.pipe()
            try:
                with patch.dict(os.environ, OMX_V2_METRICS_DIR=str(self.base)), \
                     patch("sys.argv",["supervised_act.py",mode,"--panel-fd",str(write_fd)]), \
                     patch("supervised_act.Dashboard",return_value=ui), patch("supervised_act.work",fake_work):
                    supervised_act.main()
                notifications=os.read(read_fd,8192).decode()
            finally:
                os.close(read_fd)
            self.assertEqual(len(list(self.base.glob("*/summary.csv"))),expected)
            self.assertEqual('"metrics"' in notifications, bool(expected))

if __name__=="__main__":
    unittest.main()
