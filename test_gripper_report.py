"""Check the live gripper message at the controller/recording boundary without hardware."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from act_metrics import ActRun
from core_results import report
from evaluator import zone
from metrics_report import read, summarize
from proximity import WorkspaceGate


class GripperReportTests(unittest.TestCase):
    def test_live_gripper_message_and_offline_report_use_same_zone(self):
        with TemporaryDirectory() as tmp:
            run = ActRun(Path(tmp))
            run.add("events",0,"act_start")
            gate = WorkspaceGate()
            for i,(clearance,ratio,expected) in enumerate([
                (.20,.75,"slow75"), (.10,.5,"slow50"), (.05,.25,"slow25"), (.01,0,"near")
            ],1):
                t=i*.1
                message=dict(gripper=clearance,measured=clearance+.016,gripper_link="집게 왼쪽")
                gate.observation(t,"hand",message,"집게 왼쪽",t)
                self.assertEqual(gate.view(t)["speed"],ratio)
                self.assertEqual(zone(dict(kind="hand",d=clearance*1000), graded=True),expected)
                run.vision(run.origin+t,run.origin+t+.02,"hand",message,"집게 왼쪽",{"counts":[5]},1)
            run.vision(run.origin+.5,run.origin+.52,"hand_bound",dict(gripper=.002,measured=None),
                       "집게 왼쪽",{"counts":[4]},1)
            run.add("events",.7,"act_end")
            summary=run.finish("interrupted")
            frames=read(run.folder,"vision")
            self.assertAlmostEqual(float(frames[3]["measured_mm"]),26.)
            self.assertAlmostEqual(float(frames[3]["clearance_mm"]),10.)
            self.assertEqual(frames[4]["measured_mm"],"")
            self.assertEqual(summary["observed_close_entries"],1)
            groups={r["항목"] for r in report(summary)}
            self.assertTrue({"감속 1","감속 2","감속 3","1 cm 정지","정지 시간"} <= groups)
            self.assertFalse({"20 cm 감속","10 cm 정지"} & groups)
            self.assertIn("엔코더 정지 확인 시간",(run.folder/"result.html").read_text(encoding="utf8"))

    def test_other_version_cannot_be_rescored_as_gripper(self):
        with TemporaryDirectory() as tmp:
            folder=Path(tmp)
            (folder/"run.json").write_text(json.dumps({"version":"1차 개선"}),encoding="utf8")
            with self.assertRaisesRegex(ValueError,"2차 개선"):
                summarize(folder)

if __name__=="__main__":
    unittest.main()

