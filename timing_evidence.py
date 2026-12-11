"""Summarize only measured intervals; retain reasons when a latency has no sample."""
from proximity import DistancePolicy, stop_distance, POLICY
from collections import Counter
from statistics import median


def summarize_time(result, vision, motion, labels, stops, transitions, start, end, gap):
    total = None if start is None else end-start
    graded = DistancePolicy.from_run(result) if result.get("policy") == POLICY else False
    stop_seconds = 0.
    stop_intervals = 0
    for a,b in zip(motion, motion[1:]):
        dt = b["t"]-a["t"]
        if (total is not None and start<=a["t"]<b["t"]<=end and dt<=gap
                and a["act_phase"] and b["act_phase"] and a["scale"]==b["scale"]==0):
            stop_seconds += dt
            stop_intervals += 1
    covered = result["normal_motion_sample_s"] + result["slow_motion_sample_s"] + stop_seconds
    result.update(stop_scale_s=stop_seconds if total is not None else None,
                  stop_scale_intervals=stop_intervals,
                  other_interval_s=max(0.,total-covered) if total is not None else None)
    intervals = [1000*(b["decision"]-a["decision"]) for a,b in zip(vision,vision[1:])
                 if b["decision"]>a["decision"]]
    result.update(processed_interval_median_ms=median(intervals) if intervals else None,
                  processed_interval_count=len(intervals))
    rows=[]
    def add(metric, counts):
        if not counts:
            rows.append(dict(metric=metric, reason="대상 사건 없음", count=0))
        for reason,count in sorted(counts.items()):
            rows.append(dict(metric=metric, reason=reason, count=count))
    add("작업자 등장 → 손 검출",Counter(r["onset_reason"] for r in labels if r["label"]=="worker_present"))
    stop_names={"already_held_idle_or_no_feedback":"진입 직전 추종 중 이동 피드백 없음 또는 이미 정지",
                "no_new_zero_command":"진입 구간에서 새 0% 명령 미확인","stillness_unconfirmed":"0% 명령 후 엔코더 안정 미확인",
                "pre_entry_translation_unconfirmed":"진입 전 TCP 이동 미확인","feedback_gap":"엔코더 피드백 공백",
                "encoder_estimate":"엔코더 정지 확인"}
    stop_counts = Counter(stop_names.get(r["status"],r["status"]) for r in stops)
    if not stop_counts:
        near_count = sum(f["kind"]=="hand" and f["d"] is not None and stop_distance(f["d"], graded) for f in vision)
        stop_counts[f"정지 구간 완전 관측 {near_count}프레임, 바깥에서 안쪽으로 진입한 시점 미확인"]=0
    add(f"{getattr(graded, 'stop_mm', 10)/10:g} cm 진입 → 엔코더 정지",stop_counts)
    names={"different_resume_reason":"양의 속도 피드백에서 손 미검출 재개 사유 미확인","no_baseline":"손 이탈 직전 피드백 없음","no_act_feedback":"ACT 피드백 없음",
           "already_changed_or_not_held":"이탈 시점에 제어기 0% 미확인","censored":"관찰 구간이 응답 확인 전에 끝남",
           "feedback_gap":"피드백 공백","applied_motion_unconfirmed":"속도 반영 확인, 엔코더 움직임 미확인",
           "changed_before_eligible":"재개 조건 충족 전 속도 상승","applied":"재개 속도 반영 확인",
           "no_response_within_2s":"재개 가능 시점부터 2초 안에 속도 반영 없음"}
    clear=Counter(names.get(r["status"],r["status"]) for r in transitions if r["event"]=="clear_resume")
    if not clear:
        near=any(f["kind"]=="hand" and f["d"] is not None and stop_distance(f["d"], graded) for f in vision)
        clear["정지 구간 완전 관측 없음" if not near else "정지 후 연속 손 미검출 재개 조건을 확인할 구간 없음"]=0
    add("손 이탈 → 재개 속도 반영",clear)
    return rows

