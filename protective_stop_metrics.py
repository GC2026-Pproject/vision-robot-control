"""Offline corroboration of a partial-depth preventive stop, separate from true-distance latency."""
from proximity import stop_distance
from bisect import bisect_left, bisect_right
from statistics import median

from evaluator import MAX_GAP


FIELDS = ("frame_s","decision_s","zero_command_s","zero_feedback_s","first_full_near_s",
          "full_near_frames","encoder_still_s","next_positive_command_s","capture_to_command_ms",
          "command_to_still_ms","capture_to_still_ms","zero_command_hold_s")


def encoder_still(samples, command, limit, times):
    """Use valid adjacent active joint samples, all six axes within 2 ticks for 0.20 s."""
    hold=[]
    for i in range(bisect_left(times,command),bisect_left(times,limit)):
        m=samples[i]
        if i and times[i]-times[i-1]>MAX_GAP:
            return None
        if not m["active"] or m["scale"]!=0:
            hold=[]
            continue
        hold.append(m)
        while hold and any(max(axis)-min(axis)>2 for axis in zip(*(r["q"] for r in hold))):
            hold.pop(0)
        if len(hold)>=3 and m["t"]-hold[0]["t"]>=.20:
            return hold[0]["t"]
    return None


def protective_holds(vision, robot, commands, motion, end, graded=False):
    frames=sorted(vision,key=lambda f:f["decision"])
    decisions=[f["decision"] for f in frames]
    feedback=sorted(robot,key=lambda r:float(r["received_s"]))
    received=[float(r["received_s"]) for r in feedback]
    mt=[m["t"] for m in motion]
    for k,(on,scale,active) in enumerate(commands):
        if scale!=0 or not active:
            continue
        after=commands[k+1] if k+1<len(commands) else None
        limit=after[0] if after else end
        j=bisect_right(decisions,on)-1
        if j<0 or on-decisions[j]>MAX_GAP:
            continue
        frame=frames[j]
        if frame["kind"]!="hand_bound" or frame["d"] is None or not stop_distance(frame["d"], graded):
            continue
        # Trace a consecutive group of low bounds back to its first frame.
        while j and frames[j-1]["kind"]=="hand_bound" and frames[j-1]["d"] is not None and stop_distance(frames[j-1]["d"], graded) and frames[j]["t"]-frames[j-1]["t"]<=MAX_GAP:
            j-=1
        first=frames[j]
        before=frames[j-1] if j else None
        known_entry=(before is not None and 0<first["t"]-before["t"]<=MAX_GAP and
                     (before["kind"]=="clear" or (before["kind"] in ("hand","hand_bound") and before["d"] is not None and not stop_distance(before["d"], graded))))
        i=bisect_right(received,first["decision"])-1
        if i<0 or first["decision"]-received[i]>MAX_GAP:
            continue
        prev=feedback[i]
        if prev["phase"]!="ACT 추종" or not prev["controller_scale"] or float(prev["controller_scale"])<=0:
            continue
        fb=next((r for r in feedback[bisect_left(received,on):bisect_left(received,min(limit,on+MAX_GAP))]
                 if r["phase"]=="ACT 추종" and r["mode"]=="STOP" and r["controller_scale"] and float(r["controller_scale"])==0 and "깊이 일부 누락" in r["reason"]),None)
        if fb is None:
            continue
        inside=[f for f in frames[bisect_left(decisions,on):bisect_left(decisions,limit)] if f["kind"]=="hand" and f["d"] is not None and stop_distance(f["d"], graded)]
        pre=bisect_right(mt,first["t"])-1
        moving=(pre>=0 and first["t"]-mt[pre]<=MAX_GAP and motion[pre]["active"] and
                motion[pre]["speed"] is not None and motion[pre]["speed"]>5)
        still=encoder_still(motion,on,limit,mt) if moving else None
        positive=after[0] if after and after[1]>0 and after[2] else None
        yield dict(frame_s=first["t"],decision_s=first["decision"],zero_command_s=on,
                   zero_feedback_s=float(fb["received_s"]),first_full_near_s=inside[0]["t"] if inside else None,
                   full_near_frames=len(inside),encoder_still_s=still,next_positive_command_s=positive,
                   capture_to_command_ms=(on-first["t"])*1000 if known_entry else None,
                   command_to_still_ms=(still-on)*1000 if still is not None else None,
                   capture_to_still_ms=(still-first["t"])*1000 if known_entry and still is not None else None,
                   zero_command_hold_s=positive-on if positive is not None else None)


def summarize_holds(holds):
    result={"partial_depth_stops":len(holds),"partial_stops_confirmed_near":sum(r["full_near_frames"]>0 for r in holds)}
    for key in ("capture_to_command_ms","command_to_still_ms","capture_to_still_ms","zero_command_hold_s"):
        values=[r[key] for r in holds if r[key] is not None]
        result["partial_stop_"+key+"_median"]=median(values) if values else None
        result["partial_stop_"+key+"_n"]=len(values)
    return result


def evaluation_rows(result):
    group="깊이 일부 누락에 따른 예방 정지"
    def row(name,value,unit,n):
        return dict(zip(("항목","지표","값","단위","표본·분모"),(group,name,value,unit,n)))
    yield row("제어기 정지 확인",result["partial_depth_stops"],"회",result["stop_commands"])
    yield row("정지 유지 중 완전 관측에서 정지 거리 확인",result["partial_stops_confirmed_near"],"회",result["partial_depth_stops"])
    for key,name,unit in (("capture_to_command_ms","하한 프레임 읽기 시작 → 0% 명령 중앙값","ms"),
                          ("command_to_still_ms","0% 명령 → 엔코더 안정 구간 시작 중앙값","ms"),
                          ("capture_to_still_ms","하한 프레임 읽기 시작 → 엔코더 안정 구간 시작 중앙값","ms"),
                          ("zero_command_hold_s","0% 명령 → 다음 양의 속도 명령 중앙값","초")):
        yield row(name,result["partial_stop_"+key+"_median"],unit,result["partial_stop_"+key+"_n"])

