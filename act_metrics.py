"""ACT telemetry; all file writes and report calculations stay off the control path."""
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
from proximity import DistancePolicy, POLICY
import queue
import sys
import threading
import time
from run_names import sync_runs

from observation import Observation

ROOT = Path(__file__).resolve().parent
TABLES = {
    "vision": ("t_s", "decision_s", "kind", "clearance_mm", "measured_mm", "link", "measured_tips", "rgb_hands"),
    "robot": ("t_s", "received_s", "mode", "reason", "permitted_scale", "controller_scale",
              "phase", "active", "cursor", "total", *(f"id{i}" for i in range(11,17))),
    "vision_timing": ("t_s","frames","span_s","decision_fps","read_peak_ms","queue_peak_ms","align_peak_ms","hand_peak_ms","latency_peak_ms"),
    "commands": ("t_s", "scale", "phase", "active"),
    "events": ("t_s", "event"),
}


def save_json(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    tmp.replace(path)


class ActRun:
    def __init__(self, root=None, *, settings=None):
        self.origin = time.monotonic()
        self.started = datetime.now(timezone.utc)
        root = Path(root) if root is not None else Path(os.environ.get("OMX_V2_METRICS_DIR", ROOT/"metrics"))
        label = sync_runs(root, self.started)
        self.folder = label.folder
        self.observation = Observation(self.folder, self.origin)
        self.queue = queue.Queue(maxsize=8192)
        self.dropped = 0
        self.closed = False
        self.lock = threading.Lock()
        self.error = None
        settings = settings or {}
        policy = DistancePolicy.from_run(settings)
        self.run_data = dict(**settings, version="2차 개선", policy=POLICY, speed_bands=[dict(max_mm=mm, scale=scale) for mm, scale, _ in policy.bands], stop_mm=policy.stop_mm, distance_margin_mm=16, run_name=label.title, run_number=label.number, started_kst=label.started.isoformat(), started_utc=self.started.isoformat(), status="recording",
                             monotonic_origin_s=self.origin, pid=os.getpid())
        save_json(self.folder/"run.json", self.run_data)
        (self.folder/"reference.csv").write_text("label,start_s,end_s,distance_mm\n",encoding="utf-8")
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def add(self, table, *row):
        with self.lock:
            if self.closed:
                return
            try:
                self.queue.put_nowait((table,row))
            except queue.Full:
                self.dropped += 1

    def marker(self, name):
        self.add("events", time.monotonic()-self.origin, name)

    def vision(self, capture, decision, kind, distance, link, tips, rgb_hands=None):
        # Store the exact selected-link clearances consumed by the live gate, in millimetres.
        raw = distance.get("measured") if isinstance(distance,dict) else None
        distance = distance.get("gripper") if isinstance(distance,dict) else None
        self.add("vision", capture-self.origin, decision-self.origin, kind,
                 None if distance is None else 1000*distance, None if raw is None else 1000*raw,
                 link, sum(tips["counts"]), rgb_hands)

    def robot(self, state):
        received = time.monotonic()
        sampled = received + (state["stamp"]-time.time())
        self.add("robot", sampled-self.origin, received-self.origin, state["mode"], state["reason"],
                 state["speed"], state.get("controller_speed"), state["phase"], int(state["active"]),
                 state["cursor"], state["total"], *state["ticks"])

    def command(self, msg):
        self.add("commands", msg["stamp"]-self.origin, msg["scale"], msg["phase"], int(msg["active"]))

    def _write(self):
        from contextlib import ExitStack
        try:
            with ExitStack() as stack:
                files, writers = {}, {}
                for table, headers in TABLES.items():
                    f = stack.enter_context((self.folder/(table+".csv")).open("w", newline="", encoding="utf-8"))
                    files[table], writers[table] = f, csv.writer(f)
                    writers[table].writerow(headers)
                last_flush = 0.
                while True:
                    item = self.queue.get()
                    if item is None:
                        return
                    table,row = item
                    writers[table].writerow(row)
                    if time.monotonic()-last_flush >= .5:
                        for f in files.values():
                            f.flush()
                        last_flush = time.monotonic()
        except Exception as exc:
            self.error = str(exc)
            print("실험 기록 저장 오류:", exc, file=sys.stderr, flush=True)

    def finish(self, status, on_ready=None):
        with self.lock:
            self.closed = True
        try:
            self.observation.finish()
        except OSError as exc:
            # The last persisted open interval is clipped by the evaluator at ACT end.
            print("관찰 종료 시각 저장 오류:", exc, file=sys.stderr, flush=True)
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=.1)
                break
            except queue.Full:
                continue
        self.thread.join()
        self.run_data.update(status=status, end_s=time.monotonic()-self.origin,
                             dropped_rows=self.dropped, recording_error=self.error)
        save_json(self.folder/"run.json", self.run_data)
        if self.error:
            raise OSError(self.error)
        from metrics_report import summarize
        return summarize(self.folder, on_ready=on_ready)
