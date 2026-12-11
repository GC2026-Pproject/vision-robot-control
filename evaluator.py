"""Offline evaluation using the gripper policy recorded for each run. All times are host seconds."""
from proximity import DistancePolicy, BANDS, POLICY, STOP_MM, SLOW_MM, distance_scale
from bisect import bisect_left, bisect_right
from math import ceil
from statistics import median

from proximity import CLEAR_SECONDS, RELEASE_SECONDS, STOP_EXIT_M

MAX_GAP = .25
RESPONSE_WINDOW = 2.0


def ratio(numerator, denominator):
    return numerator / denominator if denominator else None


def p95(values):
    return sorted(values)[ceil(.95 * len(values)) - 1] if values else None


SLOW_TARGETS = {"slow" + str(round(scale*100)): scale for _, scale, _ in BANDS if scale}


def zone(frame, graded=False):
    if frame["kind"] == "clear":
        return "far"
    if frame["kind"] != "hand" or frame["d"] is None:
        return "unknown"
    if graded:
        scale = distance_scale(frame["d"], getattr(graded, "bands", BANDS))
        if scale in (0., 1.):
            return "near" if scale == 0 else "far"
        return f"slow{round(scale*100)}"
    return "near" if frame["d"] < STOP_MM else "slow" if frame["d"] < SLOW_MM else "far"


def annotate(frames, labels):
    """Compare independent interval labels with raw RGB hand detections per processed frame."""
    intervals = sorted((float(r["start_s"]), float(r["end_s"]), r["label"]) for r in labels
                       if r["label"] in ("worker_present", "worker_absent"))
    tally = dict(tp=0, tn=0, fp=0, fn=0, unavailable=0)
    onsets = []
    runs = []
    times = [v["t"] for v in frames]
    previous_end = None
    for a,b,label in intervals:
        if not a < b or (previous_end is not None and a < previous_end):
            raise ValueError("작업자 정답 구간은 시작 < 끝이어야 하고 서로 겹칠 수 없습니다.")
        previous_end = b
        present = label == "worker_present"
        subset = frames[bisect_left(times,a):bisect_left(times,b)]
        counts = dict.fromkeys(tally, 0)
        for v in subset:
            seen = v["hands"]
            if seen is None:
                key = "unavailable"
            elif present:
                key = "tp" if seen else "fn"
            else:
                key = "fp" if seen else "tn"
            counts[key] += 1
            tally[key] += 1
        # Only a directly observed, labeled absent -> present transition is a timed entry.
        prior_idx = bisect_left(times,a)-1
        adjacent_absence = bool(runs and runs[-1]["label"]=="worker_absent" and abs(runs[-1]["end_s"]-a)<1e-6)
        first = None
        why = "바로 앞에 연속된 작업자 없음 라벨이 없음"
        if present and adjacent_absence:
            if prior_idx < 0 or frames[prior_idx]["hands"] is None:
                why = "직전 RGB 검출 상태가 없음"
            elif frames[prior_idx]["hands"]:
                why = "버튼 입력 직전 프레임에서 이미 손 검출"
            else:
                why = "표시 구간에서 새 손 검출 없음"
        if present and adjacent_absence and prior_idx>=0 and frames[prior_idx]["hands"]==0:
            last_t = frames[prior_idx]["t"]
            for v in subset:
                if v["t"]-last_t>MAX_GAP or v["hands"] is None:
                    why = "검출 전에 프레임 간격 250ms 초과 또는 RGB 판독 불가"
                    break
                last_t=v["t"]
                if v["hands"]:
                    first=(v["decision"]-a)*1000
                    onsets.append(first)
                    break
        runs.append(dict(label=label,start_s=a,end_s=b,detector_onset_ms=first,onset_reason=("새 손 검출 확인" if first is not None else why) if present else "",**counts))
    tp,fp,fn,tn = (tally[k] for k in ("tp","fp","fn","tn"))
    return dict(**{"worker_"+k:v for k,v in tally.items()}, worker_precision=ratio(tp,tp+fp),
                worker_recall=ratio(tp,tp+fn), worker_f1=ratio(2*tp,2*tp+fp+fn),
                worker_accuracy=ratio(tp+tn,tp+fp+fn+tn), recognition_onset_n=len(onsets),
                recognition_onset_ms_median=median(onsets) if onsets else None), runs


def release_type(v, graded=False):
    if v["kind"]=="clear":
        return "clear_resume"
    if v["kind"] in ("hand","hand_bound") and v["d"] is not None and v["d"]>=getattr(graded, "release_mm", 1000*STOP_EXIT_M):
        return "retreat_resume"
    return None


def opportunities(frames, end, graded=False):
    """Only confirmed distance frames enter a trial. A lost frame breaks the evidence chain."""
    armed = False
    index = 0
    while index < len(frames):
        frame = frames[index]
        current = zone(frame, graded)
        previous = frames[index-1] if index else None
        continuous = previous is not None and frame["t"]-previous["t"]<=MAX_GAP
        # A genuine near observation remains evidence while a continuous sequence
        # of bounded hand frames is arriving. These bounds cannot establish a new near entry.
        bounded_hand = frame["kind"]=="hand_bound" and frame["d"] is not None
        if not continuous or (current=="unknown" and not bounded_hand):
            armed=False
        if current=="near":
            armed=True
        releasable = release_type(frame, graded) if armed else None
        prior = zone(previous, graded) if continuous else "unknown"
        prior_scale = 1. if prior == "far" else SLOW_TARGETS.get(prior, 0.)
        if graded and current in SLOW_TARGETS and prior_scale > SLOW_TARGETS[current] and not armed:
            event, dwell = current, 0.
            matches = lambda f: zone(f, graded) == current
        elif current=="slow" and continuous and prior=="far" and not armed:
            event, dwell = "slowdown",0.
            matches = lambda f: zone(f)=="slow"
        elif releasable:
            event = releasable
            dwell = getattr(graded, "clear_seconds", CLEAR_SECONDS) if event=="clear_resume" else RELEASE_SECONDS
            matches = lambda f: release_type(f, graded)==event
        else:
            index+=1
            continue
        j=index+1
        while j<len(frames) and frames[j]["t"]-frames[j-1]["t"]<=MAX_GAP and matches(frames[j]):
            j+=1
        eligible = next((f["t"] for f in frames[index:j] if f["t"]-frame["t"]+1e-9>=dwell),None)
        if eligible is not None:
            # End is exclusive at the first conflicting frame, or at the observed coverage boundary.
            boundary=min(end,frames[j-1]["t"]+MAX_GAP,frames[j]["t"] if j<len(frames) else end)
            yield event,frame["t"],eligible,boundary
            if releasable:
                armed=False
        index=j


def responses(frames, robot, end, graded=False):
    times=[r["t"] for r in robot]
    from resume_evidence import confirmed_clear
    primary = list(opportunities(frames,end,graded))
    extra = list(confirmed_clear(frames,robot,end,primary,graded))
    recovered = {r[1] for r in extra}
    for event, onset, eligible, boundary in sorted([*primary,*extra],key=lambda row:row[1]):
        row=dict(event=event,onset_s=onset,eligible_s=eligible,status="no_baseline",
                 applied_s=None,onset_to_applied_ms=None,eligible_to_applied_ms=None,
                 encoder_motion_s=None,eligible_to_motion_ms=None)
        i=bisect_right(times,onset)-1
        if i<0 or onset-times[i]>MAX_GAP:
            yield row
            continue
        before=robot[i]
        baseline=before["scale"]
        if not before["act"] or baseline is None:
            row["status"]="no_act_feedback"
            yield row
            continue
        target = .5 if event == "slowdown" else SLOW_TARGETS.get(event)
        if (target is not None and baseline <= target) or (target is None and baseline != 0.):
            row["status"]="already_changed_or_not_held"
            yield row
            continue
        limit=min(boundary,eligible+RESPONSE_WINDOW)
        previous=before
        row["status"]="censored"
        for r in robot[i+1:bisect_left(times,limit)]:
            if r["t"]-previous["t"]>MAX_GAP or r["scale"] is None or not r["act"]:
                row["status"]="feedback_gap" if row["applied_s"] is None else "applied_motion_unconfirmed"
                break
            previous=r
            matches = r["scale"]==target if target is not None else r["scale"]>0
            if row["applied_s"] is None:
                if not matches:
                    continue
                if r["t"]+1e-9<eligible:
                    row["status"]="changed_before_eligible"
                    break
                if event=="clear_resume" and onset in recovered and (r.get("mode")!="RUN" or r.get("reason")!="손 미검출"):
                    row["status"]="different_resume_reason"
                    break
                row.update(status="applied",applied_s=r["t"],onset_to_applied_ms=(r["t"]-onset)*1000,
                           eligible_to_applied_ms=(r["t"]-eligible)*1000)
                if target is not None:
                    break
                origin=r["q"]
            elif not matches:
                break
            elif r["active"] and max(abs(a-b) for a,b in zip(origin,r["q"]))>2:
                row.update(encoder_motion_s=r["t"],eligible_to_motion_ms=(r["t"]-eligible)*1000)
                break
        else:
            if row["applied_s"] is None and limit>=eligible+RESPONSE_WINDOW and limit-previous["t"]<=MAX_GAP:
                row["status"]="no_response_within_2s"
        yield row


RESPONSE_FIELDS = ("event","onset_s","eligible_s","status","applied_s","onset_to_applied_ms",
                   "eligible_to_applied_ms","encoder_motion_s","eligible_to_motion_ms")
LABEL_FIELDS = ("label","start_s","end_s","detector_onset_ms","onset_reason","tp","tn","fp","fn","unavailable")


def evaluate(frames, robot, labels, start, end, graded=False):
    scores, labeled = annotate(frames,labels)
    latency=[1000*(f["decision"]-f["t"]) for f in frames if 0<=f["decision"]-f["t"]]
    samples=[f for f in frames if f["hands"] is not None]
    scores.update(rgb_scored_frames=len(samples), rgb_hand_frames=sum(bool(f["hands"]) for f in samples),
                  valid_zone_frames=sum(zone(f,graded)!="unknown" for f in frames),
                  processed_fps=ratio(len(frames),end-start) if start is not None else None,
                  vision_latency_ms_p95=p95(latency))
    transitions=list(responses(frames,robot,end,graded))
    for event in (*(SLOW_TARGETS if graded else ("slowdown",)), "clear_resume", "retreat_resume"):
        rows=[r for r in transitions if r["event"]==event]
        passed=[r for r in rows if r["applied_s"] is not None]
        early=sum(r["status"]=="changed_before_eligible" for r in rows)
        assessed=len(passed)+early+sum(r["status"]=="no_response_within_2s" for r in rows)
        times=[r["onset_to_applied_ms"] for r in passed]
        motion=[r["eligible_to_motion_ms"] for r in passed if r["eligible_to_motion_ms"] is not None]
        scores.update({event+"_opportunities":len(rows),event+"_early":early,event+"_assessed":assessed,event+"_applied":len(passed),
                       event+"_applied_rate":ratio(len(passed),assessed),event+"_onset_to_applied_ms_p95":p95(times),
                       event+"_movement_confirmed":len(motion),event+"_eligible_to_motion_ms_p95":p95(motion)})
    return scores,labeled,transitions


def report_rows(s):
    stop_label = f"{DistancePolicy.from_run(s).stop_mm/10:g}cm 정지"
    def metric(group, name, value, unit, denominator=None):
        if isinstance(value,float):
            value=round(value,4)
        return dict(zip(("항목","지표","값","단위","표본·분모"),(group,name,value,unit,denominator)))
    def pct(value):
        return 100*value if value is not None else None
    tp,tn,fp,fn=(s["worker_"+k] for k in ("tp","tn","fp","fn"))
    labeled=tp+tn+fp+fn
    for key,name,n in (("precision","정밀도",tp+fp),("recall","재현율",tp+fn),
                       ("f1","F1",labeled),("accuracy","정확도",labeled)):
        yield metric("작업자 인식 · 손 검출 기준",name,pct(s["worker_"+key]),"%",n)
    yield metric("작업자 인식","라벨 구간 판독 불가 RGB 프레임",s["worker_unavailable"],"프레임",labeled+s["worker_unavailable"])
    yield metric("ACT 시간","정지 적용 시간 (제어기 0%)",s.get("stop_scale_s"),"초",s.get("stop_scale_intervals"))
    yield metric("ACT 시간","그 외 시간",s.get("other_interval_s"),"초")
    yield metric("실시간 인식","비전 판정 간격 중앙값",s.get("processed_interval_median_ms"),"ms",s.get("processed_interval_count"))
    yield metric("실시간 인식","처리 프레임률",s["processed_fps"],"fps",s["vision_samples"])
    yield metric("실시간 인식","프레임 읽기 시작 → 거리 판정 P95",s["vision_latency_ms_p95"],"ms",s["vision_samples"])
    yield metric("실시간 인식","관찰자가 표시한 등장 → 손 검출 판정 중앙값",s["recognition_onset_ms_median"],"ms",s["recognition_onset_n"])
    yield metric("속도 제어","정상 구간 TCP 평균 속도",s["normal_tcp_mm_s"],"mm/s",s["normal_motion_sample_s"])
    yield metric("속도 제어","감속 구간 TCP 평균 속도",s["slow_tcp_mm_s"],"mm/s",s["slow_motion_sample_s"])
    yield metric("속도 제어","감속/정상 실측 속도비",s["observed_speed_ratio_pct"],"%")
    slow_events = [(f"slow{round(scale*100)}", name) for _, scale, name in BANDS if scale] if s.get("policy") == POLICY else [("slowdown","5cm 감속")]
    for key,name in [*slow_events, ("clear_resume","손 이탈 후 자동 재개"), ("retreat_resume","거리 확보 후 자동 재개")]:
        yield metric(name,"속도 피드백 확인율",pct(s[key+"_applied_rate"]),"%",s[key+"_assessed"])
        yield metric(name,"진입·이탈 관측 → 속도 반영 P95",s[key+"_onset_to_applied_ms_p95"],"ms",s[key+"_applied"])
        if key.endswith("_resume"):
            yield metric(name,"재개 조건 충족 전 속도 상승 관측",s[key+"_early"],"회",s[key+"_opportunities"])
            yield metric(name,"재개 조건 충족 → 엔코더 움직임 P95",s[key+"_eligible_to_motion_ms_p95"],"ms",s[key+"_movement_confirmed"])
    yield metric(stop_label,"진입 관측 → 0% 명령 중앙값",s["to_command_ms_median"],"ms",s["to_command_ms_n"])
    yield metric(stop_label,"진입 관측 → 엔코더 정지 중앙값",s["to_still_ms_median"],"ms",s["to_still_ms_n"])
    yield metric(stop_label,"독립 라벨 기준 정지 요청 누락률",pct(s["stop_request_miss_rate"]),"%",s["labeled_stop_trials"])
    yield metric("반복 작업","O 배치·복귀 성공",int(s["success"]) if s["act_started"] else None,"0/1")
    yield metric("반복 작업","ACT 수행 시간",s["act_duration_s"],"초")

