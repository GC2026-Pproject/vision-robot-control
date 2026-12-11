"""Generate gripper-proximity ACT reports from saved telemetry. No robot or GPU connection."""
from proximity import DistancePolicy, BANDS, LEGACY_POLICY, POLICY, stop_distance
import argparse
from bisect import bisect_left, bisect_right
import csv
import json
import math
from pathlib import Path
from statistics import median

from act_metrics import ROOT, save_json
from evaluator import evaluate, LABEL_FIELDS, RESPONSE_FIELDS, ratio, report_rows

GAP = .25  # largest interval eligible for interpolating timing, speed or a stable hold


def read(folder, table):
    with (folder/(table+".csv")).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def write(folder, table, fields, rows):
    path = folder/(table+".csv")
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    tmp.replace(path)


def number(s):
    return None if s in (None, "") else float(s)


def nearest(rows, times, t, tolerance):
    i = bisect_left(times,t)
    candidates = rows[max(0,i-1):i+1]
    if candidates:
        best = min(candidates, key=lambda r:abs(r["t"]-t))
        if abs(best["t"]-t) <= tolerance:
            return best


def motion_rows(rows, start, end):
    if not rows:
        return [], {}
    from hand_distance import ArmEnvelope
    arm = ArmEnvelope(ROOT/"models/mujoco/omx/scene.xml")
    motion = []
    totals = {scale: [0.,0.] for scale in (1., .75, .5, .25)}
    for row in rows:
        t = float(row["t_s"])
        if motion and t <= motion[-1]["t"]:
            continue  # repeated ROS joint sample
        q = tuple(int(row[f"id{i}"]) for i in range(11,17))
        arm.update(q)
        xyz = tuple(float(v)*1000 for v in arm.data.body("end_effector_link").xpos)
        scale = number(row["controller_scale"])
        active = row["active"] == "1" and row["phase"] == "ACT 추종"
        speed = None
        if motion:
            pre = motion[-1]
            dt = t-pre["t"]
            if dt <= GAP:
                length = math.dist(xyz,pre["xyz"])
                speed = length/dt
                if (start is not None and start<=pre["t"]<t<=end and active and pre["active"]
                        and scale in totals and pre["scale"] == scale):
                    totals[scale][0] += length
                    totals[scale][1] += dt
        motion.append(dict(t=t,q=q,xyz=xyz,speed=speed,scale=scale,active=active,act_phase=row["phase"]=="ACT 추종"))
    return motion, totals


def close_episodes(vision, graded=False):
    """An entry requires a valid preceding outside frame; end on loss, exit, or a gap."""
    previous = None
    entry = None
    for frame in vision:
        valid = frame["kind"] == "hand" and frame["d"] is not None
        close = valid and stop_distance(frame["d"], graded)
        gap = previous is None or frame["t"]-previous["t"] > GAP
        if entry is not None and (not close or gap):
            yield entry, min(previous["t"]+GAP, frame["t"])
            entry = None
        if close and not gap and entry is None and (previous["kind"] == "clear" or
                (previous["kind"]=="hand" and previous["d"] is not None and not stop_distance(previous["d"], graded))):
            entry = frame["t"]
        previous = frame
    if entry is not None:
        yield entry, previous["t"]+GAP


def stop_rows(vision, commands, motion, end, graded=False):
    times = [m["t"] for m in motion]
    vt = [v["t"] for v in vision]
    ct = [c[0] for c in commands]
    for start, finish in close_episodes(vision, graded):
        finish = min(finish,end)
        result = dict(entry_s=start, command_s=None, encoder_still_s=None, to_command_ms=None,
                      to_still_ms=None, estimated_clearance_at_still_mm=None, status="no_new_zero_command")
        ci = bisect_left(ct,start)
        cmd = next((c[0] for c in commands[ci:bisect_left(ct,finish)] if c[1]==0 and c[2]),None)
        i = bisect_right(times,start)-1
        if i<0 or start-times[i]>GAP or not motion[i]["active"] or not motion[i]["scale"]:
            result["status"]="already_held_idle_or_no_feedback"
        elif cmd is not None:
            result.update(command_s=cmd, to_command_ms=1000*(cmd-start),status="stillness_unconfirmed")
            if motion[i]["speed"] is None or motion[i]["speed"]<=5:
                result["status"]="pre_entry_translation_unconfirmed"
            else:
                hold = []
                for j in range(i+1,bisect_left(times,finish)):
                    m = motion[j]
                    if times[j]-times[j-1] > GAP:
                        result["status"]="feedback_gap"
                        break
                    if m["t"] < cmd or m["scale"] != 0 or not m["act_phase"]:
                        hold = []
                        continue
                    hold.append(m)
                    while hold and any(max(q)-min(q)>2 for q in zip(*(r["q"] for r in hold))):
                        hold.pop(0)
                    if len(hold)>=3 and m["t"]-hold[0]["t"]>=.20:
                        still=hold[0]["t"]
                        f=nearest(vision,vt,still,.1)
                        result.update(encoder_still_s=still,to_still_ms=(still-start)*1000,status="encoder_estimate",
                                      estimated_clearance_at_still_mm=f["raw"] if f and f["kind"]=="hand" else None)
                        break
        yield result


def reference_scores(folder, commands, robot, start, end):
    """Optional, independently labeled timestamps in the run's t_s timebase."""
    out=dict(labeled_stop_trials=0, stop_request_misses=0, stop_request_miss_rate=None,
             labeled_no_hand_s=0., zero_commands_without_hand=0, zero_commands_per_10min=None)
    if not (folder/"reference.csv").is_file() or start is None:
        return out
    rt=[float(r["received_s"]) for r in robot]
    last_end={}
    for r in read(folder,"reference"):
        label=r["label"]
        if label in ("worker_present", "worker_absent", "distance"):
            continue
        a=float(r["start_s"])
        if label not in ("stop_trial","no_hand"):
            raise ValueError("Unknown reference label: "+label)
        b=float(r["end_s"])
        if not (start<=a<b<=end) or a<last_end.get(label,-math.inf):
            raise ValueError("Overlapping or out-of-task reference interval")
        last_end[label]=b
        i=bisect_right(rt,a)-1
        seg=robot[max(0,i):bisect_right(rt,b)]
        if i<0 or not seg or number(seg[0]["controller_scale"]) is None or b-float(seg[-1]["received_s"])>GAP or a-rt[i]>GAP or any(
                float(y["received_s"])-float(x["received_s"])>GAP for x,y in zip(seg,seg[1:])):
            continue
        zeros=sum(a<=t<b and scale==0 for t,scale,_ in commands)
        if label=="no_hand":
            out["labeled_no_hand_s"]+=b-a
            out["zero_commands_without_hand"]+=zeros
        else:
            out["labeled_stop_trials"]+=1
            already_zero=number(seg[0]["controller_scale"])==0
            out["stop_request_misses"]+=int(not zeros and not already_zero)
    if out["labeled_no_hand_s"]:
        out["zero_commands_per_10min"]=600*out["zero_commands_without_hand"]/out["labeled_no_hand_s"]
    if out["labeled_stop_trials"]:
        out["stop_request_miss_rate"]=out["stop_request_misses"]/out["labeled_stop_trials"]
    return out


from core_results import FIELDS as CORE_FIELDS, VERSION, core_measures, publish, report as core_report


def summarize(folder, on_ready=None):
    folder=Path(folder)
    run=json.loads((folder/"run.json").read_text(encoding="utf-8"))
    if run.get("policy") not in (POLICY, LEGACY_POLICY):
        raise ValueError("2차 개선 그리퍼 회차만 집계할 수 있습니다.")
    graded = DistancePolicy.from_run(run) if run["policy"] == POLICY else False
    if run["status"] == "recording":
        raise ValueError("기록이 끝나지 않았습니다. 작업 종료 후 집계하세요.")
    marks={r["event"]:float(r["t_s"]) for r in read(folder,"events")}
    start=marks.get("act_start")
    end=marks.get("act_end",run.get("end_s",start or 0))
    robot=read(folder,"robot")
    vision=[dict(t=float(r["t_s"]),kind=r["kind"],d=number(r["clearance_mm"]),raw=number(r["measured_mm"]),
                 hands=number(r.get("rgb_hands")), decision=float(r["decision_s"]))
            for r in read(folder,"vision") if start is not None and start<=float(r["t_s"])<=end]
    commands=[]; last=None
    for r in read(folder,"commands"):
        scale=float(r["scale"])
        if scale!=last and start is not None and start<=float(r["t_s"])<=end:
            commands.append((float(r["t_s"]),scale,r["active"]=="1" and r["phase"]=="ACT 추종"))
        last=scale
    motion, totals=motion_rows(robot,start,end)
    trajectory=[dict(t_s=m["t"],x_mm=m["xyz"][0],y_mm=m["xyz"][1],z_mm=m["xyz"][2],
                     tcp_mm_s=m["speed"],controller_scale=m["scale"],active_act=int(m["active"])) for m in motion]
    write(folder,"motion",("t_s","x_mm","y_mm","z_mm","tcp_mm_s","controller_scale","active_act"),trajectory)
    stops=list(stop_rows(vision,commands,motion,end,graded))
    write(folder,"stops",("entry_s","command_s","encoder_still_s","to_command_ms","to_still_ms",
                          "estimated_clearance_at_still_mm","status"),stops)
    result=dict(policy=run["policy"],run_id=folder.name,status=run["status"],act_started=start is not None,
                success="complete_verified" in marks,act_duration_s=None if start is None else end-start,
                preparation_and_act_s=None if "home_start" not in marks else end-marks["home_start"],
                recording_dropped=run["dropped_rows"], vision_samples=len(vision), observed_close_entries=len(stops),
                slowdown_commands=sum(0 < s < 1 and active for _,s,active in commands),
                stop_commands=sum(s==0 and active for _,s,active in commands))
    speed_names = [(1., "normal")]
    result.update({key: run[key] for key in ("distance_preset", "clear_seconds", "link_scope", "hand_points", "num_hands") if key in run})
    if graded:
        speed_names.extend((scale, f"slow{round(scale*100)}") for _, scale, _ in BANDS if scale)
    else:
        speed_names.append((.5, "slow"))
    for scale, name in speed_names:
        length,seconds=totals.get(scale,(0,0))
        result[name+"_tcp_mm_s"]=length/seconds if seconds else None
        result[name+"_motion_sample_s"]=seconds
    if graded:
        seconds = sum(v[1] for k, v in totals.items() if k < 1)
        length = sum(v[0] for k, v in totals.items() if k < 1)
        result.update(slow_motion_sample_s=seconds, slow_tcp_mm_s=length/seconds if seconds else None)
    slow,normal=result["slow_tcp_mm_s"],result["normal_tcp_mm_s"]
    result["observed_speed_ratio_pct"]=100*slow/normal if normal and slow is not None else None
    for field in ("to_command_ms","to_still_ms"):
        vals=[s[field] for s in stops if s[field] is not None]
        result[field+"_n"]=len(vals)
        result[field+"_median"]=median(vals) if vals else None
        result[field+"_max"]=max(vals) if vals else None
    result.update(reference_scores(folder,commands,robot,start,end))
    instances=[dict(t=float(r["received_s"]), scale=number(r["controller_scale"]), act=r["phase"]=="ACT 추종",
                    mode=r.get("mode"),reason=r.get("reason"),active=r["active"]=="1",q=tuple(int(r[f"id{i}"]) for i in range(11,17))) for r in robot
               if start is not None and start<=float(r["received_s"])<=end]
    labels=read(folder,"reference") if (folder/"reference.csv").is_file() else []
    if (folder/"observer.csv").is_file():
        labels.extend(dict(r,end_s=r["end_s"] or end) for r in read(folder,"observer"))
    # Clip externally observed intervals to ACT operation rather than scoring startup/reset.
    labels=[dict(r,start_s=max(float(r["start_s"]),start),end_s=min(float(r["end_s"]),end))
            for r in labels if r["label"] in ("worker_present","worker_absent") and start is not None
            and float(r["end_s"])>start and float(r["start_s"])<end]
    scores, labeled, transitions=evaluate(vision,instances,labels,start,end,graded)
    from protective_stop_metrics import protective_holds, summarize_holds, evaluation_rows, FIELDS
    holds=list(protective_holds(vision,robot,commands,motion,end,graded))
    write(folder,"protective_holds",FIELDS,holds)
    result.update(summarize_holds(holds))
    result.update(scores)
    from timing_evidence import summarize_time
    evidence = summarize_time(result, vision, motion, labeled, stops, transitions, start, end, GAP)
    write(folder,"measurement_evidence",("metric","reason","count"),evidence)
    write(folder,"worker_labels",LABEL_FIELDS,labeled)
    write(folder,"transitions",RESPONSE_FIELDS,transitions)
    core_measures(result, motion, transitions, start, end, GAP)
    rows = list(core_report(result))
    write(folder,"evaluation",CORE_FIELDS,rows)
    publish(folder,run.get("run_name") or folder.name,rows,run.get("dropped_rows",0))
    save_json(folder/"summary.json", result)
    write(folder,"summary",tuple(result),[result])
    if on_ready:
        on_ready(folder)
    try:
        from evaluation_plot import render_run
        render_run(folder)
    except Exception as exc:
        import sys
        print(f"CSV 저장 완료 · 그래프 생성 실패 · {folder} · {exc}", file=sys.stderr, flush=True)
    return result


def aggregate(root):
    from run_names import sync_runs
    labels = {item.folder.name: item for item in sync_runs(root)}
    rows=[]
    for f in sorted(root.glob("*/summary.json")):
        source_run = f.with_name("run.json")
        if not source_run.is_file() or json.loads(source_run.read_text(encoding="utf-8-sig")).get("policy") not in (POLICY, LEGACY_POLICY):
            continue
        label_files = (f.parent/"reference.csv", f.parent/"observer.csv")
        cached = json.loads(f.read_text(encoding="utf-8"))
        old_distance_report = "distance_mae_mm" in cached
        full_log = all((f.parent / name).is_file() for name in ("run.json", "robot.csv", "events.csv", "vision.csv", "commands.csv"))
        if not full_log and old_distance_report:
            for name in ("distance_mae_mm", "distance_reference_n", "distance_max_error_mm"):
                cached.pop(name, None)
        if (full_log and (old_distance_report or cached.get("core_version") != VERSION or not (f.parent/"result.html").is_file())) or any(path.exists() and path.stat().st_mtime_ns > f.stat().st_mtime_ns for path in label_files):
            rows.append(summarize(f.parent))
        else:
            rows.append(cached)
        item = labels.get(f.parent.name)
        if item:
            rows[-1] = dict(회차=item.title, **{k:v for k,v in rows[-1].items() if k != "회차"})
    rows.sort(key=lambda row: row.get("회차", row.get("run_id", "")))
    if not rows:
        raise ValueError("집계할 완료 기록이 없습니다.")
    combined = []
    for item in rows:
        rec={"회차":item.get("회차") or item["run_id"],"저장 폴더":item["run_id"],"거리 정책":item.get("distance_preset",item.get("policy")),
             "거리 프리셋":item.get("distance_preset", "standard"), "링크 범위":item.get("link_scope", "gripper"),
             "손 측정점":item.get("hand_points", "tips"), "미검출 재개 초":item.get("clear_seconds", 3.)}
        if item.get("core_version")==VERSION:
            for metric in core_report(item):
                name=metric["지표"] + (" ("+metric["단위"]+")" if metric["단위"] else "")
                rec[name]=metric["값"]
        else:
            rec["집계 상태"]="원본 부족 · 필수 지표 재산출 불가"
        combined.append(rec)
    write(root,"runs",tuple(dict.fromkeys(k for row in combined for k in row)),combined)
    attempts=[r for r in rows if r["act_started"]]
    successes=sum(r["success"] for r in attempts)
    counts=dict(finalized_runs=len(rows),act_attempts=len(attempts),verified_successes=successes,
                verified_success_rate=successes/len(attempts) if attempts else None,
                folders_without_summary=sum(not f.with_name("summary.json").exists() for f in root.glob("*/run.json")))
    counts["worker_scored_runs"]=sum(bool(r.get("worker_tp",0)+r.get("worker_tn",0)+r.get("worker_fp",0)+r.get("worker_fn",0)) for r in attempts)
    tp,tn,fp,fn=(sum(r.get("worker_"+k,0) for r in attempts) for k in ("tp","tn","fp","fn"))
    counts.update(worker_tp=tp,worker_tn=tn,worker_fp=fp,worker_fn=fn, worker_precision=ratio(tp,tp+fp),
                  worker_recall=ratio(tp,tp+fn),worker_f1=ratio(2*tp,2*tp+fp+fn),worker_accuracy=ratio(tp+tn,tp+tn+fp+fn))
    for category in ("slowdown","slow25","slow50","slow75","clear_resume","retreat_resume"):
        applied=sum(r.get(category+"_applied",0) for r in attempts)
        assessed=sum(r.get(category+"_assessed",0) for r in attempts)
        counts.update({category+"_applied":applied, category+"_assessed":assessed,category+"_applied_rate":ratio(applied,assessed)})
    save_json(root/"totals.json",counts)
    return counts


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--all",action="store_true")
    args=parser.parse_args()
    if args.all:
        aggregate(args.folder)
        print(f"회차별 필수 지표 · {args.folder/'runs.csv'}")
    else:
        summarize(args.folder)
        print(f"회차 결과 · {args.folder/'result.html'}")
        print(f"필수 지표 CSV · {args.folder/'evaluation.csv'}")
