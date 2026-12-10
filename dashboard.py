"""Local read-only operator display; no HTTP endpoint controls the arm."""
from collections import deque
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from run_names import runs_page
from pathlib import Path
import threading
import time
from proximity import MAX_AGE
from observation import ObservationConflict


def format_task_time(elapsed_ns):
    minutes, remainder = divmod(elapsed_ns // 100_000_000, 600)
    seconds, tenths = divmod(remainder, 10)
    return f"{minutes:02d}:{seconds:02d}.{tenths}"


class Dashboard:
    def __init__(self, port, on_task_end=None):
        self.lock = threading.Lock()
        self.metrics = None
        self.state = dict(mode="UNKNOWN", reason="연결 대기", speed=0, phase="대기", cursor=0,
                          total=0, active=False, distance=None, link="", remaining=None)
        self.state_at = 0
        self.events = deque(maxlen=12)
        self.image = b""
        self.extra = dict(source="Ubuntu · 실물", gpu="대기", vision="대기", sample=0,
                          task_time="00:00.0", task_time_label="작업 소요 시간 · 대기")
        self.ended = False
        self.task_start_ns = None
        self.on_task_end = on_task_end
        page = Path(__file__).with_name("dashboard.html").read_bytes()
        owner = self
        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                if self.path not in ("/observation/0", "/observation/1"):
                    self.send_error(404)
                    return
                port = self.server.server_port
                host = self.headers.get("Host")
                if host not in (f"127.0.0.1:{port}", f"localhost:{port}") or self.headers.get("Origin") != f"http://{host}":
                    self.send_error(403)
                    return
                run = owner.metrics
                if run is None:
                    code, body = 409, "ACT 회차가 열려 있지 않습니다."
                else:
                    try:
                        revision = int(self.headers.get("X-Observation-Revision", ""))
                        state = run.observation.select(self.path[-1], self.headers.get("X-Observation-Run"), revision)
                        code, body = 200, json.dumps(state)
                    except ValueError:
                        code, body = 400, "관찰 상태를 새로고침하세요."
                    except ObservationConflict as exc:
                        code, body = 409, str(exc)
                    except OSError:
                        code, body = 500, "관찰 파일을 저장할 수 없습니다. 폴더 권한과 남은 용량을 확인하세요."
                data = body.encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json" if code == 200 else "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/":
                    data, mime = page, "text/html; charset=utf-8"
                elif path == "/runs":
                    host = self.headers.get("Host")
                    port = self.server.server_port
                    if host not in (f"127.0.0.1:{port}", f"localhost:{port}"):
                        self.send_error(403)
                        return
                    root = Path(os.environ.get("OMX_V2_METRICS_DIR", Path(__file__).with_name("metrics"))).expanduser()
                    data, mime = runs_page(root), "text/html; charset=utf-8"
                elif path == "/state":
                    state = owner.snapshot()
                    run = owner.metrics
                    state["observer"] = run.observation.state if run is not None else None
                    data, mime = json.dumps(state, ensure_ascii=False).encode(), "application/json"
                elif path == "/camera.jpg":
                    with owner.lock:
                        data = owner.image
                    if not data:
                        self.send_error(404)
                        return
                    mime = "image/jpeg"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (ConnectionError, OSError):
                    pass
            def log_message(self, *_):
                pass
        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def update(self, state):
        with self.lock:
            if self.ended:
                return
            if (state["mode"], state["reason"]) != (self.state["mode"], self.state["reason"]):
                self.events.appendleft((time.strftime("%H:%M:%S"), state["mode"], state["reason"]))
            self.state = state
            self.state_at = time.monotonic()

    def mark(self, **values):
        with self.lock:
            self.extra.update(values)

    @contextmanager
    def time_task(self):
        with self.lock:
            self.task_start_ns = time.monotonic_ns()
        label = "중단까지 경과 시간"
        try:
            yield
            label = "총 수행 시간"
        finally:
            with self.lock:
                value = format_task_time(time.monotonic_ns() - self.task_start_ns)
                self.extra.update(task_time=value, task_time_label=label)
                self.task_start_ns = None
            if self.on_task_end:
                self.on_task_end(f"{label} {value}")

    def frame(self, jpg):
        with self.lock:
            self.image = jpg

    def snapshot(self):
        with self.lock:
            s = dict(self.state, **self.extra, events=list(self.events), has_image=bool(self.image))
            if self.task_start_ns is not None:
                s.update(task_time=format_task_time(time.monotonic_ns() - self.task_start_ns),
                         task_time_label="작업 소요 시간")
            stamp = s.pop("team_stamp", None)
            if stamp is not None and (self.ended or time.monotonic() - stamp > MAX_AGE):
                s["team_measurement"] = dict(counts=[], distance=None, link="", status="최신 측정 대기")
            if not self.ended and time.monotonic()-self.state_at > 0.65:
                s.update(mode="UNKNOWN", speed=0, distance=None, gripper_measured=None,
                         link="", remaining=None, controller_speed=None,
                         reason=self.extra.get("error") or "로봇 상태 수신 대기")
            return s

    def finish(self, mode, reason):
        with self.lock:
            self.ended = True
            self.state.update(mode=mode, reason=reason, speed=0, remaining=None, gripper_measured=None,
                              distance=None, link="", phase="종료", active=False)
            self.events.appendleft((time.strftime("%H:%M:%S"), mode, reason))

    def close(self):
        self.server.shutdown()
        self.server.server_close()

