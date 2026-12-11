"""Recover uninterrupted 0%-hold evidence across gaps preceding the clear period."""
from proximity import stop_distance
from bisect import bisect_right
from evaluator import MAX_GAP, CLEAR_SECONDS


def confirmed_clear(frames, robot, end, existing, graded=False):
    near = None
    i = 0
    times = [r["t"] for r in robot]
    recorded = [r[1] for r in existing if r[0] == "clear_resume"]
    while i < len(frames):
        f = frames[i]
        if f["kind"] != "clear":
            if f["kind"] == "hand" and f["d"] is not None and stop_distance(f["d"], graded):
                near = f
            i += 1
            continue
        j = i+1
        while j < len(frames) and frames[j]["kind"]=="clear" and 0 < frames[j]["t"]-frames[j-1]["t"] <= MAX_GAP:
            j += 1
        start = f["t"]
        limit = min(end, frames[j-1]["t"]+MAX_GAP, frames[j]["t"] if j<len(frames) else end)
        eligible = next((v["t"] for v in frames[i:j] if v["t"]-start+1e-9 >= getattr(graded, "clear_seconds", CLEAR_SECONDS)),None)
        # A timer restart inside a pre-existing clear period is not a new disappearance.
        if (near is not None and i and frames[i-1]["kind"] in ("hand","hand_bound","unmeasured_hand")
                and eligible is not None and not any(start<=t<limit for t in recorded)):
            a = bisect_right(times,near["decision"])-1
            k = bisect_right(times,f["decision"])-1
            # Confirm actual WAIT entry in response to this clear period. Reject a stale prior wait,
            # positive scale, missing feedback, or interruption of ACT during the evidence bridge.
            wait = next((m for m in range(max(0,k),bisect_right(times,min(f["decision"]+MAX_GAP,limit)))
                         if robot[m].get("mode")=="WAIT" and robot[m].get("reason")=="연속 손 미검출 확인 중"),None)
            if a>=0 and wait is not None and f["decision"]>=start>=near["decision"]:
                held = robot[a:wait+1]
                if (held and near["decision"]-times[a]<=MAX_GAP
                        and times[wait]>=f["decision"] and wait>0 and robot[wait-1].get("mode")!="WAIT"
                        and all(r["scale"]==0 and r["act"] for r in held)
                        and all(0<y["t"]-x["t"]<=MAX_GAP for x,y in zip(held,held[1:]))):
                    yield "clear_resume",start,eligible,limit
        near=None
        i=j

