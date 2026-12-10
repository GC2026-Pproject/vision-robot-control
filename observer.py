"""Optional independent observer labels for an ACT run (Ubuntu terminal)."""
import csv
import json
import os
from pathlib import Path
import select
import sys
import termios
import time
import tty

from act_metrics import ROOT
from run_names import sync_runs


def active_run(root):
    for item in sync_runs(root):
        path = item.folder / "run.json"
        try:
            meta=json.loads(path.read_text(encoding="utf8"))
        except (OSError, ValueError):
            continue
        if meta.get("status")!="recording" or "monotonic_origin_s" not in meta:
            continue
        try:
            os.kill(meta["pid"],0)
        except ProcessLookupError:
            continue
        return path,meta
    raise SystemExit("현재 기록 중인 ACT가 없습니다. UI에서 ACT 실행을 누른 뒤 다시 실행하세요.")


def write_labels(path, rows):
    tmp=path.with_suffix(".observer.tmp")
    with tmp.open("w",encoding="utf8",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(("label","start_s","end_s"))
        writer.writerows(rows)
    tmp.replace(path)


def observe():
    if not sys.stdin.isatty():
        raise SystemExit("Ubuntu의 별도 대화형 터미널에서 실행하세요.")
    source,meta=active_run(Path(os.environ.get("OMX_V2_METRICS_DIR", ROOT/"metrics")).expanduser())
    path=source.with_name("observer.csv")
    try:
        path.touch(exist_ok=False)
    except FileExistsError:
        raise SystemExit("이미 관찰자 기록이 있는 회차입니다. 한 회차에는 관찰자 한 명만 사용하세요.")
    print(source.parent,flush=True)
    print("실제 작업구역을 보고 1=작업자 있음, 0=없음, -=판독 보류, q=종료. Enter 없이 누르세요.",flush=True)
    keys={"1":"worker_present","0":"worker_absent","-":None}
    origin=meta["monotonic_origin_s"]
    history=[]
    label=None
    began=0.
    fd=sys.stdin.fileno()
    settings=termios.tcgetattr(fd)
    write_labels(path, [])
    try:
        tty.setcbreak(fd)
        while True:
            ready,_,_=select.select([fd],[],[],.5)
            key=os.read(fd,1).decode(errors="ignore").lower() if ready else None
            now=time.monotonic()-origin
            current=json.loads(source.read_text(encoding="utf8"))
            if current["status"]!="recording":
                now=min(now,current["end_s"])
                key="q"
            else:
                try:
                    os.kill(meta["pid"],0)
                except ProcessLookupError:
                    key="q"
            if key=="q" or key in keys and keys[key]!=label:
                if label and now>began:
                    history.append((label,began,now))
                label=keys.get(key)
                began=now
                print(f"{now:.2f} 초 · {label or '관찰 종료/보류'}",flush=True)
            # Only persist time actually observed, even if the observer terminal is killed.
            write_labels(path,history+([(label,began,now)] if label and now>began else []))
            if key=="q":
                break
    finally:
        termios.tcsetattr(fd,termios.TCSADRAIN,settings)


if __name__=="__main__":
    observe()

