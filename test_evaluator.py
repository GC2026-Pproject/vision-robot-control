import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from act_metrics import ActRun
from evaluator import annotate, evaluate, opportunities, responses
from metrics_report import read, summarize
from site_settings import CALIBRATIONS, defaults


def frame(t, kind="clear", d=None, hands=0):
    return dict(t=t,kind=kind,d=d,raw=d,hands=hands,decision=t+.03)


def state(t, scale=1, q=0):
    return dict(t=t,act=True,active=True,scale=scale,q=[q]*6)


class EvaluationTests(unittest.TestCase):
    def test_worker_confusion_depth_loss_and_unreadable(self):
        fs=[frame(0,hands=1),frame(.1),frame(.2),frame(.3,"unmeasured_hand",hands=1),
            frame(.4,hands=None),frame(.5,hands=1)]
        labels=[dict(label=k,start_s=a,end_s=b) for k,a,b in
                (("worker_absent",0,.2),("worker_present",.2,.6))]
        s,rows=annotate(fs,labels)
        self.assertEqual([s["worker_"+k] for k in ("tp","tn","fp","fn","unavailable")],[2,1,1,1,1])
        self.assertAlmostEqual(s["worker_f1"],2/3)
        self.assertAlmostEqual(rows[1]["detector_onset_ms"],130.)
        self.assertIsNone(annotate(fs,[])[0]["worker_recall"])
        with self.assertRaises(ValueError):
            annotate(fs,labels+[dict(label="worker_absent",start_s=.45,end_s=.5)])

    def test_slowdown_then_stop_then_clear_resume(self):
        fs=[frame(0),frame(.1,"hand",45,1),frame(.2,"hand",35,1),frame(.3,"hand",8,1)]
        fs.extend(frame(i/10) for i in range(4,42))
        robot=[state(i/20,1 if i<3 else .5 if i<7 else 0 if i<70 else 1,max(0,i-70)) for i in range(84)]
        s,_,events=evaluate(fs,robot,[],0,4.2)
        self.assertEqual([r["event"] for r in events],["slowdown","clear_resume"])
        self.assertAlmostEqual(events[0]["onset_to_applied_ms"],50)
        self.assertAlmostEqual(events[1]["onset_to_applied_ms"],3100)
        self.assertAlmostEqual(events[1]["eligible_to_motion_ms"],250)
        self.assertEqual(s["clear_resume_applied_rate"],1)
        self.assertEqual(s["clear_resume_movement_confirmed"],1)
        self.assertIsNone(s["worker_precision"])

    def test_three_grades_match_their_own_controller_feedback(self):
        fs = [frame(0), frame(.1, "hand", 200, 1), frame(.2, "hand", 100, 1),
              frame(.3, "hand", 50, 1), frame(.4, "hand", 10, 1)]
        feedback = [state(0), state(.11, .75), state(.21, .5), state(.31, .25), state(.41, 0)]
        scores, _, events = evaluate(fs, feedback, [], 0, .5, graded=True)
        self.assertEqual([r["event"] for r in events], ["slow75", "slow50", "slow25"])
        for r in events:
            self.assertAlmostEqual(scores[r["event"]+"_onset_to_applied_ms_p95"], 10.)
        feedback[2] = state(.21, .75)
        scores, _, _ = evaluate(fs, feedback, [], 0, .5, graded=True)
        self.assertIsNone(scores["slow50_onset_to_applied_ms_p95"])

    def test_gaps_retreat_early_and_no_response(self):
        fs=[frame(0,"hand",8,1)]+[frame(i/10,"hand",35,1) for i in range(1,30)]
        states=[state(i/20,0 if i<10 else .5) for i in range(60)]
        row=list(responses(fs,states,3))[0]
        self.assertEqual((row["event"],row["status"]),("retreat_resume","applied"))
        self.assertEqual(list(responses(fs,[state(i/20,0) for i in range(60)],3))[0]["status"],"no_response_within_2s")
        early,_,_=evaluate(fs,[state(i/20,0 if i<4 else .5) for i in range(60)],[],0,3)
        self.assertEqual(early["retreat_resume_applied_rate"],0.)
        self.assertEqual(early["retreat_resume_early"],1)
        self.assertEqual(list(opportunities(fs[:1]+fs[5:],3)),[])
        self.assertEqual(list(responses(fs,states[:3]+states[14:],3))[0]["status"],"feedback_gap")

    def test_reports_without_camera_or_mujoco_and_observer_labels(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=ActRun(Path(tmp))
            run.add("events",0,"act_start")
            run.vision(run.origin+.1,run.origin+.14,"clear",None,"",{"counts":[]},0)
            run.vision(run.origin+.2,run.origin+.24,"unmeasured_hand",None,"",{"counts":[]},1)
            run.add("events",1,"act_end")
            run.finish("interrupted")
            self.assertTrue((run.folder/"evaluation.csv").is_file())
            self.assertEqual(len(read(run.folder,"vision")),2)
            (run.folder/"observer.csv").write_text("label,start_s,end_s\nworker_absent,0,.2\nworker_present,.2,.8\n")
            # Timestamps from monotonic subtraction are slightly inexact; keep boundary between readings.
            (run.folder/"observer.csv").write_text("label,start_s,end_s\nworker_absent,0,.15\nworker_present,.15,.8\n")
            result=summarize(run.folder)
            self.assertEqual(result["worker_accuracy"],1)
            self.assertEqual(result["rgb_hand_frames"],1)
            self.assertTrue(any(r["지표"]=="손 검출 재현율" and float(r["값"])==100 for r in read(run.folder,"evaluation")))

    def test_team_install_without_hand_act_v1(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict("os.environ",{},clear=True):
            parent=Path(tmp)
            root=parent/"hand-act-eval"; root.mkdir()
            old=parent/"hand-act"; folder=old/"calibration"; folder.mkdir(parents=True)
            for n in CALIBRATIONS: (folder/n).write_text("{}")
            (old/"live_act.py").write_text("FOLLOWER=Path('/dev/example')\nCHECKPOINT='/srv/model'\n")
            (old/"supervised_act.py").write_text("p.add_argument('--server',default='example')\n")
            self.assertEqual(defaults(root),("/dev/example","example","/srv/model",folder))

if __name__=="__main__":
    unittest.main()

