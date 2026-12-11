"""Make shareable figures from an OMX evaluation.csv and optional recorded telemetry."""
import argparse
import json
from proximity import DistancePolicy, POLICY
import csv
import math
import os
from pathlib import Path
import tempfile

INK = "#172f36"
MUTED = "#4d6266"
TEAL = "#086963"
AMBER = "#a35c11"
PALE = "#d8e2e0"
LINE = "#c8d4d1"


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def numeric(value):
    try:
        n = float(value)
    except (TypeError, ValueError):
        return None
    return n if math.isfinite(n) else None


def label(n, digits=2):
    return "미측정" if n is None else f"{n:,.{digits}f}"


def plot_tools():
    import matplotlib
    from matplotlib import font_manager as fm
    from matplotlib.ft2font import FT2Font
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    families = ["Noto Sans CJK KR", "Noto Sans KR", "Malgun Gothic", "NanumGothic",
                "Noto Sans CJK JP", "Apple SD Gothic Neo"]
    def usable(path):
        try:
            face = FT2Font(str(path))
            return all(face.get_char_index(ord(c)) for c in "측정률궤적값")
        except (OSError, RuntimeError):
            return False

    for family in families:
        try:
            path = fm.findfont(family, fallback_to_default=False)
        except ValueError:
            continue
        if usable(path):
            return matplotlib, Figure, FigureCanvasAgg, family
    for item in fm.fontManager.ttflist:
        if usable(item.fname):
            return matplotlib, Figure, FigureCanvasAgg, item.name
    raise RuntimeError("한글 글꼴이 필요합니다. Ubuntu에서는 sudo apt install fonts-noto-cjk 후 다시 실행하세요.")


def save(fig, stem):
    paths = []
    for ext in ("png", "svg"):
        target = stem.with_suffix("." + ext)
        fd, temp = tempfile.mkstemp(dir=target.parent, prefix="." + stem.name + "-", suffix="." + ext)
        os.close(fd)
        try:
            fig.savefig(temp, format=ext, dpi=170, facecolor="white")
            os.replace(temp, target)
        finally:
            Path(temp).unlink(missing_ok=True)
        paths.append(target)
    return paths


def overview(figure, rows, evidence=()):
    from matplotlib.patches import Rectangle
    from matplotlib.lines import Line2D
    by_key = {(r["항목"], r["지표"]): r for r in rows}
    def value(group, metric, field="값"):
        return numeric(by_key.get((group, metric), {}).get(field))

    fig = figure(figsize=(11.8, 7.6))
    def txt(x, y, content, size=11, color=INK, weight="normal", **kw):
        fig.text(x,y,content,fontsize=size,color=color,fontweight=weight,va="center",**kw)
    def rect(x,y,w,h,color):
        fig.add_artist(Rectangle((x,y),w,h,transform=fig.transFigure,facecolor=color,edgecolor="none",zorder=0))
    def rule(x1,x2,y):
        fig.add_artist(Line2D([x1,x2],[y,y],transform=fig.transFigure,color=LINE,linewidth=.8))
    total = value("반복 작업", "ACT 수행 시간")
    success = value("반복 작업","O 배치·복귀 성공")
    fps = value("실시간 인식","처리 프레임률")
    count = value("실시간 인식","처리 프레임률","표본·분모")
    delay = value("실시간 인식","프레임 읽기 시작 → 거리 판정 P95")
    normal = value("속도 제어","정상 구간 TCP 평균 속도")
    slow = value("속도 제어","감속 구간 TCP 평균 속도")
    normal_s = value("속도 제어","정상 구간 TCP 평균 속도","표본·분모")
    slow_s = value("속도 제어","감속 구간 TCP 평균 속도","표본·분모")
    txt(.055,.923,"ACT 반복 작업 평가",26,weight="bold")
    txt(.056,.865,"OMX 팔로워   /   5 cm 미만 감속   ·   1 cm 미만 정지",11,MUTED)
    outcome = "O 배치·복귀 성공" if success == 1 else "완료 미확인" if success == 0 else "결과 미측정"
    txt(.945,.919,outcome,12,TEAL if success==1 else MUTED,"bold",ha="right")
    rule(.055,.945,.827)
    specs=[("ACT 수행 시간",total,"초","시작 자세 준비 이후"),
           ("영상 처리율",fps,"fps",("처리 영상 "+label(count,0)+"프레임") if count is not None else "프레임 수 미측정"),
           ("거리 판정 지연 · P95",delay,"ms","프레임 읽기 시작부터 판정까지"),
           ("정상 구간 TCP 속도",normal,"mm/s","엔코더 기반 공구 중심점 평균")]
    for i,(name,n,unit,detail) in enumerate(specs):
        x=.055+i*.229
        txt(x,.765,name,11,MUTED)
        txt(x,.705,label(n)+(f" {unit}" if n is not None else ""),20,weight="bold")
        txt(x,.648,detail,9,MUTED)
    rule(.055,.945,.597)
    txt(.055,.547,"ACT 구간별 시간",14,weight="bold")
    stop_s = value("ACT 시간","정지 적용 시간 (제어기 0%)")
    other_s = value("ACT 시간","그 외 시간")
    spans = [normal_s,slow_s,stop_s,other_s]
    if total and all(v is not None and v>=0 for v in spans) and abs(sum(spans)-total)<.002:
        x=.055
        for i,(seconds,name,color) in enumerate(zip(spans,["정상","감속","정지 적용 (0%)","그 외"],[TEAL,AMBER,"#a5474b",PALE])):
            width=.89*seconds/total
            rect(x,.479,width,.028,color)
            x+=width
            left=.055+i*.224
            rect(left,.432,.010,.015,color)
            txt(left+.016,.440,f"{name}  {seconds:.2f}초",10,MUTED)
    else:
        txt(.055,.48,"시간 분류에 필요한 원본 회차를 다시 집계하세요.",11,MUTED)
    rule(.055,.945,.394)
    txt(.055,.349,"작업자 인식",14,weight="bold")
    txt(.515,.349,"감속·정지·재개",14,weight="bold")
    onset_rows=[r for r in evidence if r["metric"]=="작업자 등장 → 손 검출"]
    stop_rows=[r for r in evidence if r["metric"]=="1 cm 진입 → 엔코더 정지"]
    notes={}
    if onset_rows and all("이미 손 검출" in r["reason"] for r in onset_rows):
        notes["작업자 등장 → 손 검출 · 중앙값"]="선검출 · 미측정"
    if stop_rows and all("진입한 시점 미확인" in r["reason"] for r in stop_rows):
        notes["1 cm 진입 → 엔코더 정지 · 중앙값"]="진입 시점 미확인"
    def row(x,y,name,n,unit):
        txt(x,y,name,11,MUTED)
        txt(x+.428,y,(label(n)+f" {unit}" if n is not None else notes.get(name, "미측정")),11,
            TEAL if n is not None else MUTED,"bold" if n is not None else "normal",ha="right")
    metrics1=[("손 검출 F1",value("작업자 인식 · 손 검출 기준","F1"),"%"),
              ("손 검출 재현율",value("작업자 인식 · 손 검출 기준","재현율"),"%"),
              ("작업자 등장 → 손 검출 · 중앙값",value("실시간 인식","관찰자가 표시한 등장 → 손 검출 판정 중앙값"),"ms")]
    metrics2=[("감속 구간 TCP 평균 속도",slow,"mm/s"),
              ("1 cm 진입 → 엔코더 정지 · 중앙값",value("1cm 정지","진입 관측 → 엔코더 정지 중앙값"),"ms"),
              ("손 이탈 → 재개 속도 반영 · P95",value("손 이탈 후 자동 재개","진입·이탈 관측 → 속도 반영 P95"),"ms")]
    if metrics2[1][1] is None:
        protective=value("깊이 일부 누락에 따른 예방 정지","0% 명령 → 엔코더 안정 구간 시작 중앙값")
        if protective is not None:
            metrics2[1]=("예방 정지 명령 → 엔코더 안정 · 중앙값",protective,"ms")
    if metrics2[2][1] is None:
        retreat=value("거리 확보 후 자동 재개","진입·이탈 관측 → 속도 반영 P95")
        if retreat is not None:
            metrics2[2]=("거리 확보 → 재개 속도 반영 · P95",retreat,"ms")
    for i,(left,right) in enumerate(zip(metrics1,metrics2)):
        y=.29-i*.057
        row(.055,y,*left)
        row(.515,y,*right)
    rule(.055,.945,.118)
    txt(.055,.073,"정지 적용은 제어기 속도 0% 피드백 구간입니다. 그 외에는 목표 전환과 피드백 공백 등이 포함됩니다.",9,MUTED)
    return fig


def timeline(figure, folder):
    vision_file, robot_file, events_file = (folder / (n+".csv") for n in ("vision","robot","events"))
    if not events_file.is_file() or not (vision_file.is_file() or robot_file.is_file()):
        return None
    marks={r["event"]:numeric(r["t_s"]) for r in read(events_file)}
    start=marks.get("act_start")
    if start is None:
        return None
    end=marks.get("act_end")
    def points(path,time_key,value_key,include=lambda r: True):
        if not path.is_file():
            return []
        result=[]
        for r in read(path):
            t,v=numeric(r.get(time_key)),numeric(r.get(value_key))
            if t is not None and v is not None and t>=start and (end is None or t<=end) and include(r):
                result.append((t-start,v))
        return result
    full=points(vision_file,"t_s","clearance_mm",lambda r:r["kind"]=="hand")
    partial=points(vision_file,"t_s","clearance_mm",lambda r:r["kind"]=="hand_bound")
    feedback=points(robot_file,"received_s","controller_scale")
    permitted=points(robot_file,"received_s","permitted_scale")
    if not (full or partial or feedback or permitted):
        return None
    fig=figure(figsize=(11.8,6.8))
    upper,lower=fig.subplots(2,1,sharex=True)
    fig.subplots_adjust(left=.103,right=.96,top=.76,bottom=.16,hspace=.50)
    fig.text(.06,.92,"ACT 수행 중 접근 거리와 제어 속도",fontsize=22,fontweight="bold",color=INK)
    fig.text(.062,.851,"ACT 시작을 0초로 맞춘 실측 로그  ·  점 사이의 빈 구간은 보간하지 않음",fontsize=11,color=MUTED)
    def dots(ax,pts,scale,name,color,marker,size):
        if pts:
            t,v=zip(*pts)
            ax.scatter(t,[scale*n for n in v],s=size,c=color,label=name,marker=marker,linewidths=.6,zorder=3)
    dots(upper,full,.1,"판정 거리",TEAL,"o",9)
    dots(upper,partial,.1,"부분 관측의 거리 하한",AMBER,"^",14)
    metadata = folder/"run.json"
    run = json.loads(metadata.read_text(encoding="utf-8-sig")) if metadata.is_file() else {}
    policy = DistancePolicy.from_run(run)
    graded = run.get("policy") == POLICY
    if graded:
        for mm, scale, name in policy.bands[1:]:
            upper.axhline(mm/10, color=AMBER, linewidth=1, linestyle="--", label=f"{mm//10} cm {name}")
    else:
        upper.axhline(5,color=AMBER,linewidth=1,linestyle="--",label="5 cm 감속")
    upper.axhline(policy.stop_mm/10,color="#ad4e4c",linewidth=1,linestyle=":",label=f"{policy.stop_mm/10:g} cm 정지")
    upper.set_ylim(bottom=0); upper.set_ylabel("판정 거리 (cm)")
    if not full and not partial:
        upper.text(.5,.52,"유효한 거리 표본 없음",transform=upper.transAxes,ha="center",color=MUTED)
    dots(lower,permitted,100,"비전 허용 비율","#a7b5b1","s",27)
    dots(lower,feedback,100,"제어기 적용 비율",TEAL,"o",7)
    lower.set(ylim=(-10,110),yticks=[0,25,50,75,100] if graded else [0,50,100],xlabel="ACT 경과 시간 (초)",ylabel="속도 비율 (%)")
    if not permitted and not feedback:
        lower.text(.5,.5,"속도 피드백 표본 없음",transform=lower.transAxes,ha="center",color=MUTED)
    xmax=end-start if end is not None else max(x for series in (full,partial,feedback,permitted) for x,_ in series)
    lower.set_xlim(0,max(.1,xmax))
    for ax in (upper,lower):
        ax.grid(axis="y",alpha=.22)
        ax.spines[["top","right"]].set_visible(False)
        ax.spines[["left","bottom"]].set_color(LINE)
        ax.tick_params(colors=MUTED)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="lower right",bbox_to_anchor=(1,1.01),ncol=4,frameon=False,fontsize=9)
    return fig


def render_run(source):
    source=Path(source)
    path=source/"evaluation.csv" if source.is_dir() else source
    from core_results import chart
    rows=read(path)
    if not rows or not {"항목","지표","값","단위","표본·분모"}.issubset(rows[0]):
        raise ValueError(f"평가 CSV 열을 확인하세요: {path}")
    reasons = path.with_name("measurement_evidence.csv")
    evidence = read(reasons) if path.name=="evaluation.csv" and reasons.is_file() else []
    mpl, Figure, canvas, font=plot_tools()
    paths=[]
    with mpl.rc_context({"font.family":font,"svg.fonttype":"path","axes.unicode_minus":False}):
        for name in ("overview", "timeline"):
            fig = (chart(Figure, rows) if "판독" in rows[0] else overview(Figure, rows, evidence)) if name == "overview" else timeline(Figure, path.parent)
            if fig is not None:
                canvas(fig)
                try:
                    paths.extend(save(fig,path.parent/(path.stem+"_"+name)))
                finally:
                    fig.clear()
    return paths


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path,help="평가 CSV 또는 회차 폴더. --all 사용 시 metrics 폴더")
    parser.add_argument("--all",action="store_true")
    args=parser.parse_args()
    files=sorted(args.source.glob("*/evaluation.csv")) if args.all else [args.source]
    if not files:
        parser.exit(1,"저장된 evaluation.csv가 없습니다.\n")
    for file in files:
        for out in render_run(file):
            print(out)

