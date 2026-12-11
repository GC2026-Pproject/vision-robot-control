"""Per-trial results. Only measured samples in the ACT observation window contribute."""
from collections import deque
from html import escape
from pathlib import Path
from proximity import DistancePolicy, BANDS, POLICY
import json
import math
import os
import tempfile

FIELDS = ("항목", "지표", "값", "단위", "표본·분모", "판독")
VERSION = 1


def stationary(motion, start, end, gap):
    """Union of stable six-encoder windows during verified controller holds."""
    low = [deque() for _ in range(6)]
    high = [deque() for _ in range(6)]
    left = 0
    previous = None
    covered_to = -math.inf
    seconds = 0.
    blocks = 0
    feedback_pairs = 0
    for i, m in enumerate(motion):
        t = m["t"]
        valid = start is not None and start <= t <= end and m["act_phase"] and m["scale"] is not None
        joined = valid and previous is not None and 0 < t-previous["t"] <= gap
        if joined:
            feedback_pairs += 1
        if not joined or m["scale"] != 0 or previous["scale"] != 0:
            left = i
            for queue in (*low, *high):
                queue.clear()
        previous = m if valid else None
        if not valid or m["scale"] != 0:
            continue
        for k, v in enumerate(m["q"]):
            while low[k] and low[k][-1][1] >= v:
                low[k].pop()
            while high[k] and high[k][-1][1] <= v:
                high[k].pop()
            low[k].append((i,v))
            high[k].append((i,v))
        while any(hi[0][1]-lo[0][1] > 2 for hi,lo in zip(high,low)):
            for queue in (*low,*high):
                if queue[0][0] == left:
                    queue.popleft()
            left += 1
        a = motion[left]["t"]
        if i-left >= 2 and t-a >= .20-1e-9:
            if a > covered_to:
                blocks += 1
            seconds += t-max(a,covered_to)
            covered_to = t
    return seconds, blocks, feedback_pairs


def core_measures(s, motion, transitions, start, end, gap):
    from evaluator import p95
    held, blocks, pairs = stationary(motion, start, end, gap)
    clear = [r for r in transitions if r["event"]=="clear_resume"]
    resume = [1000*(r["encoder_motion_s"]-r["onset_s"]) for r in clear if r["encoder_motion_s"] is not None]
    s.update(core_version=VERSION, encoder_hold_s=held if pairs else None, encoder_hold_blocks=blocks,
             act_feedback_pairs=pairs, clear_motion_from_loss_ms_p95=p95(resume),
             clear_motion_confirmed_n=len(resume))


def report(s):
    policy = DistancePolicy.from_run(s)
    def row(group, name, value, unit, sample, status=""):
        return dict(zip(FIELDS,(group,name,round(value,4) if isinstance(value,float) else value,unit,sample,status)))
    def pct(x):
        return None if x is None else 100*x
    tp,fn,tn,fp = (s.get("worker_"+k,0) for k in ("tp","fn","tn","fp"))
    yield row("작업", "O 배치·복귀", ("완료 확인" if s.get("success") else "완료 미확인") if s.get("act_started") else "시작 전 종료","","","")
    yield row("작업","ACT 수행 시간",s.get("act_duration_s"),"초","","시작 자세 준비 시간 제외")
    n=s.get("vision_samples",0)
    yield row("실시간 인식","처리 프레임률",s.get("processed_fps") if s.get("act_started") else None,"fps",f"{n}프레임","ACT 전체 시간 기준")
    yield row("작업자 인식","손 검출 재현율",pct(s.get("worker_recall")),"%",f"손 있음 {tp+fn}프레임","독립 라벨 1 기준" if tp+fn else "손 있음 라벨의 유효 프레임 없음")
    both = tp+fn>0 and tn+fp>0
    yield row("작업자 인식","손 검출 F1",pct(s.get("worker_f1")) if both else None,"%",f"있음 {tp+fn} · 없음 {tn+fp}프레임","독립 라벨 0·1 기준" if both else "두 라벨 모두 유효 프레임 필요")
    speed_names = [("normal", "정상"), ("slow", "감속")]
    if s.get("policy") == POLICY:
        speed_names.extend((f"slow{round(scale*100)}", label) for _, scale, label in BANDS if scale)
    for key,label in speed_names:
        seconds=s.get(key+"_motion_sample_s",0)
        yield row("속도 제어",label+" 구간 TCP 평균 속도",s.get(key+"_tcp_mm_s"),"mm/s",f"{seconds:.2f}초","엔코더로 계산한 이동거리 ÷ 측정 시간" if seconds else "해당 속도의 연속 추종 표본 없음")
    ratio=s.get("observed_speed_ratio_pct")
    yield row("속도 제어","감속 / 정상 실측 속도비",ratio,"%","","두 구간 평균 속도의 비" if ratio is not None else "두 구간의 속도 필요")
    if s.get("policy") == POLICY:
        for mm, scale, label in policy.bands:
            if scale == 0:
                continue
            prefix = f"slow{round(scale*100)}"
            n = s.get(prefix+"_applied", 0)
            yield row(label, f"{label} ({mm//10} cm) 진입 → {scale:.0%} 피드백 P95",
                      s.get(prefix+"_onset_to_applied_ms_p95"), "ms", f"{n}건",
                      "해당 제어기 비율 적용 확인" if n else "새 감속 전환 확인 없음")
    else:
        slows=s.get("slowdown_applied",0)
        yield row("5 cm 감속","진입 → 감속 피드백 P95",s.get("slowdown_onset_to_applied_ms_p95"),"ms",f"{slows}건","제어기 50% 적용 피드백" if slows else "새 감속 전환 확인 없음")
    pairs=s.get("act_feedback_pairs",0)
    inter=s.get("stop_scale_intervals",0)
    yield row("정지 시간","제어기 0% 적용 시간",s.get("stop_scale_s") if pairs else None,"초",f"연속 표본쌍 {inter}개","0% 피드백이 연속된 시간 합계" if pairs else "ACT 피드백 없음")
    blocks=s.get("encoder_hold_blocks",0)
    hold=s.get("encoder_hold_s")
    yield row("정지 시간","엔코더 정지 확인 시간",hold,"초",f"{blocks}구간","0% 중 6축이 0.20초 이상 안정된 시간" if pairs else "ACT 피드백 없음")
    stops=s.get("observed_close_entries",0)
    ok=s.get("to_still_ms_n",0)
    why=f"{policy.stop_mm/10:g} cm 진입 시점 미확인" if not stops else ("진입 후 엔코더 정지 미확인" if not ok else "유효 진입부터 엔코더 정지까지")
    yield row(f"{policy.stop_mm/10:g} cm 정지","엔코더 정지 확인 / 진입 관측",f"{ok}/{stops}","건","",why)
    yield row(f"{policy.stop_mm/10:g} cm 정지","진입 → 엔코더 정지 중앙값",s.get("to_still_ms_median"),"ms",f"{ok}건",why)
    seen=s.get("clear_resume_opportunities",0)
    resumed=s.get("clear_motion_confirmed_n",0)
    why="연속 손 미검출 재개 조건 관측 없음" if not seen else ("엔코더 재이동 미확인" if not resumed else "손 이탈부터 재이동까지 · 대기 시간 포함")
    yield row("자동 재개","엔코더 재이동 확인 / 이탈 조건 관측",f"{resumed}/{seen}","건","",why)
    yield row("자동 재개","손 이탈 → 엔코더 재이동 P95",s.get("clear_motion_from_loss_ms_p95"),"ms",f"{resumed}건",why)


def publish(folder, title, rows, lost):
    cells=[]
    for row in rows:
        values=[row[k] for k in FIELDS]
        value=values[2]
        show="측정 불가" if value is None else (f"{value:.2f}" if isinstance(value,float) else str(value))
        unit=values[3] if value is not None else ""
        cells.append("<tr><td>"+escape(values[0])+"</td><th scope='row'>"+escape(values[1])+"</th><td class='value'>"+escape((show+" "+unit).strip())+"</td><td>"+escape(str(values[4]))+"</td><td>"+escape(values[5])+"</td></tr>")
    title=escape(str(title))
    page="""<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>ACT 회차 결과</title><style>*{box-sizing:border-box}body{margin:0;background:#f2f5f3;color:#192d29;font:15px/1.5 system-ui,sans-serif}main{max-width:1080px;margin:auto;padding:18px 22px 26px}h1{font-size:1.4rem;margin:0 0 12px}.wrap{overflow:auto;background:white;border:1px solid #ccd9d2;border-radius:8px}table{border-collapse:collapse;width:100%}td,th{padding:8px 12px;border-bottom:1px solid #e2e9e6;text-align:left}thead th{background:#e3ede8;font-size:.86rem}td:first-child{white-space:nowrap;color:#406557}.value{color:#104e3a;white-space:nowrap;font-weight:700;font-variant-numeric:tabular-nums}td:nth-child(4),td:last-child{font-size:.88rem}tbody th{font-weight:550}tr:last-child td,tr:last-child th{border-bottom:0}p{color:#435c52;font-size:.9rem}@media(max-width:680px){main{padding:10px}td,th{padding:6px}table{min-width:650px}}</style><main><h1>"""+title+""" · 평가 결과</h1>"""
    if lost:
        page+=f"<p>기록 중 {int(lost)}행 누락. 표시값은 저장된 표본 기준입니다.</p>"
    page+="<div class='wrap'><table><thead><tr>"+"".join("<th>"+n+"</th>" for n in ("항목","지표","결과","표본","측정 기준"))+"</tr></thead><tbody>"+"".join(cells)+"</tbody></table></div><p>엔코더 정지 확인 시간은 0% 적용 시간에 포함됩니다. 피드백 공백은 정지 시간에서 제외합니다.</p></main></html>"
    with tempfile.NamedTemporaryFile("w",encoding="utf8",dir=folder,delete=False) as f:
        f.write(page)
    os.replace(f.name,folder/"result.html")


def latest(root):
    candidates=[]
    for file in root.glob("*/result.html"):
        if file.is_symlink() or file.parent.is_symlink():
            continue
        try:
            stamp=json.loads((file.parent/"run.json").read_text(encoding="utf-8-sig"))["started_utc"]
            candidates.append((stamp,file.parent.name))
        except (OSError,KeyError,ValueError):
            continue
    return max(candidates,default=("",""))[1]


def chart(figure, rows):
    fig=figure(figsize=(12,max(8,.43*(len(rows)+1))),facecolor="white")
    ax=fig.subplots()
    ax.axis("off")
    ax.set_title("ACT 회차 평가 결과",loc="left",fontsize=20,pad=12)
    data=[]
    for r in rows:
        v=r["값"]
        try: v=f"{float(v):.2f}"
        except (TypeError,ValueError): pass
        value=f'{v} {r["단위"]}'.strip() if v not in (None,"") else "측정 불가"
        data.append([r["항목"],r["지표"],value,r["표본·분모"]])
    table=ax.table(cellText=data,colLabels=["항목","지표","결과","표본"],cellLoc="left",colLoc="left",colWidths=[.15,.42,.21,.22],bbox=(0,.02,1,.95))
    table.auto_set_font_size(False)
    table.set_fontsize(10)
    for (i,j),cell in table.get_celld().items():
        cell.set_edgecolor("#d7e4de")
        if i==0: cell.set_facecolor("#dfede7")
    return fig
