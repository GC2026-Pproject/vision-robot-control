"""Ubuntu operator panel. One camera/ROS worker at a time, using the invoking terminal."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parent
LABELS = {"monitor": "모니터", "launch": "팔로워 드라이버 연결", "home": "시작 자세 복귀", "live": "ACT"}


from urllib.parse import unquote
from core_results import latest

def metrics_root():
    return Path(os.environ.get("OMX_V2_METRICS_DIR", ROOT/"metrics")).expanduser()


class Operator:
    def __init__(self, worker_args):
        self.worker_args = worker_args
        self.lock = threading.Lock()
        self.desired = "monitor"
        self.mode = self.proc = self.fd = self.port = None
        self.interrupted = False
        self.ticket = secrets.token_urlsafe(20)
        self.message = "모니터 연결 중"
        self.stage = self.last_error = ""
        self.last_task_time = ""
        self.metrics_message = ""
        self.result_run = latest(metrics_root())
        self.buffer = b""
        self.stop_started = None

    def actions(self):
        if self.desired in ("launch", "home", "live"):
            return ["stop"]
        if self.desired is None:
            return ["monitor"]
        if self.mode == "monitor" and self.port and not self.interrupted:
            return ["launch", "home", "live"]
        return []

    def snapshot(self):
        with self.lock:
            stage = self.stage
            if self.interrupted:
                stage = LABELS[self.mode] + " 종료 대기 · 카메라와 연결을 반환하는 중"
                if time.monotonic() - self.stop_started >= 8:
                    stage += " · 이전 작업이 아직 종료되지 않았습니다"
            message = self.message
            if self.last_task_time and self.mode in (None, "monitor"):
                message += " · 직전 ACT " + self.last_task_time
            return dict(actions=self.actions(), port=self.port, ticket=self.ticket, message=message,
                        metrics=self.metrics_message, result_run=self.result_run,
                        stage=stage, error=self.last_error)

    def request(self, action, ticket):
        with self.lock:
            if ticket != self.ticket or action not in self.actions():
                return False
            self.desired = "monitor" if action == "stop" else action
            if action == "live":
                self.last_task_time = ""
                self.metrics_message = ""
                self.result_run = ""
            if action != "stop":
                self.last_error = ""
            self.ticket = secrets.token_urlsafe(20)
            self.message = "작업 중지 요청 중" if action == "stop" else LABELS[action] + " 준비 중"
            if action == "stop" and self.mode == "monitor" and not self.interrupted:
                self.message = "실행 요청 취소 · 모니터"
            return True

    def spawn(self):
        read_fd, write_fd = os.pipe()
        try:
            os.set_blocking(read_fd, False)
            cmd = [sys.executable, "-u", str(ROOT / "supervised_act.py"),
                   "--" + self.desired, "--ui-port", "0", "--panel-fd", str(write_fd), *self.worker_args]
            env = os.environ.copy()
            sdk = Path(env.get("ASTRA_OPENNI_DIR") or ROOT.parent / "orbbec-astra/include/openni2_redist/x64")
            if (sdk / "libOpenNI2.so").is_file():
                env["ASTRA_OPENNI_DIR"] = str(sdk)
                env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (str(sdk), env.get("LD_LIBRARY_PATH"))))
            self.proc = subprocess.Popen(cmd, pass_fds=(write_fd,), env=env)
        except BaseException:
            os.close(read_fd)
            raise
        finally:
            os.close(write_fd)
        self.fd, self.mode = read_fd, self.desired
        self.interrupted = False
        self.buffer = b""
        self.stage = LABELS[self.mode] + " 프로그램 시작 중"

    def read_events(self):
        while self.fd is not None:
            try:
                data = os.read(self.fd, 8192)
            except BlockingIOError:
                return
            if not data:
                self.close_fd()
                return
            self.buffer += data
            while b"\n" in self.buffer:
                line, self.buffer = self.buffer.split(b"\n", 1)
                if not line:
                    continue
                if line.isdigit() and 0 < int(line) < 65536:
                    if self.interrupted:
                        continue
                    self.port = int(line)
                    if self.mode != "monitor":
                        self.message = LABELS[self.mode]
                    elif self.message in (
                            "모니터 연결 중", "모니터 준비 중", "작업 종료 · 모니터 재연결 중"):
                        self.message = "모니터"
                    continue
                event = json.loads(line)
                if "metrics" in event and self.mode == "live":
                    self.metrics_message = event["metrics"]
                elif "result_run" in event and self.mode == "live":
                    self.result_run = event["result_run"]
                elif "task_time" in event and self.mode == "live":
                    self.last_task_time = event["task_time"]
                elif self.interrupted:
                    continue
                elif "error" in event:
                    detail = LABELS[self.mode] + " · " + event["error"]
                    self.last_error = (self.last_error + "\n" + detail).strip()[-4000:]
                elif "stage" in event:
                    self.stage = event["stage"]

    def close_fd(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def tick(self):
        with self.lock:
            if self.proc is None:
                if self.desired:
                    try:
                        self.spawn()
                    except OSError as exc:
                        self.last_error = f"{LABELS[self.desired]} · {exc}"
                        self.message, self.stage, self.desired = "프로그램을 시작할 수 없습니다", "", None
                return
            result = self.proc.poll()
            self.read_events()
            if result is not None:
                self.close_fd()
                if self.mode == self.desired and not self.interrupted:
                    if self.mode == "monitor":
                        self.desired = None
                        self.message = "모니터 종료 · 터미널 확인 후 다시 연결하세요"
                    else:
                        self.desired = "monitor"
                        success = "시작 자세 명령 완료" if self.mode == "home" else LABELS[self.mode] + " 완료"
                        self.message = success if result == 0 else LABELS[self.mode] + " 오류"
                    if result and not self.last_error:
                        self.last_error = f"{LABELS[self.mode]} 종료 코드 {result} · 실행 터미널의 마지막 오류를 확인하세요"
                elif self.desired == "monitor":
                    self.message = "작업 종료 · 모니터 재연결 중"
                self.proc = self.mode = self.port = None
                self.stage = ""
                self.interrupted = False
                self.ticket = secrets.token_urlsafe(20)
                return
            if self.mode != self.desired and not self.interrupted:
                self.proc.send_signal(signal.SIGINT)
                self.interrupted = True
                self.stop_started = time.monotonic()
                self.port = None

    def shutdown(self):
        with self.lock:
            proc = self.proc
            self.desired = None
            self.close_fd()
            if proc and proc.poll() is None and not self.interrupted:
                proc.send_signal(signal.SIGINT)
        if proc:
            proc.wait()


def latest_figures_page():
    from base64 import b64encode
    from html import escape

    root = Path(os.environ.get("OMX_V2_METRICS_DIR", ROOT/"metrics")).expanduser()
    labels = {item.folder.name: item for item in sync_runs(root)}
    paths = (p for p in root.glob("*/evaluation_overview.png")
             if p.is_file() and not p.is_symlink() and not p.parent.is_symlink())
    newest = max(paths, key=lambda p: (p.parent.name in labels, labels[p.parent.name].started.timestamp() if p.parent.name in labels else 0, p.parent.name), default=None)
    parts = ['<!doctype html><html lang="ko"><meta charset="utf-8">',
             '<meta name="viewport" content="width=device-width,initial-scale=1">',
             '<title>최근 ACT 평가 그림</title><style>body{margin:24px auto;max-width:1160px;'
             'padding:0 16px;font:16px/1.5 system-ui;color:#172f36}img{width:100%;height:auto}'
             'figure{margin:18px 0}h1{font-size:1.2rem}p{color:#4d6266}</style>',
             '<main><h1>최근 ACT 평가 그림</h1>']
    if newest is None:
        parts.append('<p>저장된 평가 그림이 없습니다. 회차가 끝나면 이 페이지를 새로고침하세요.</p>')
    else:
        parts.append('<p>회차 '+escape(labels[newest.parent.name].title if newest.parent.name in labels else newest.parent.name)+'</p>')
        for path, alt in [(newest,'회차 평가 요약'),(newest.with_name('evaluation_timeline.png'),'접근 거리와 제어 속도 시계열')]:
            if path.is_file() and not path.is_symlink():
                png = b64encode(path.read_bytes()).decode("ascii")
                parts.append(f'<figure><img alt="{alt}" src="data:image/png;base64,{png}"></figure>')
    return (''.join(parts)+'</main></html>').encode("utf-8")


from run_names import runs_page, sync_runs


def make_server(operator, port):
    page = (ROOT / "omx_panel.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def local_host(self):
            port = self.server.server_port
            return self.headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}")

        def reply(self, code, body=b"", mime="text/plain", frame="DENY"):
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", frame)
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if not self.local_host():
                return self.reply(403)
            if self.path == "/":
                return self.reply(200, page, "text/html; charset=utf-8")
            if self.path == "/figures":
                return self.reply(200, latest_figures_page(), "text/html; charset=utf-8")
            if self.path == "/runs":
                root = Path(os.environ.get("OMX_V2_METRICS_DIR", ROOT / "metrics")).expanduser()
                return self.reply(200, runs_page(root), "text/html; charset=utf-8")
            if self.path.startswith("/result/"):
                name = unquote(self.path[len("/result/"):])
                if not name or name in (".","..") or any(ch in name for ch in ("/",chr(92),chr(0))):
                    return self.reply(404)
                folder = metrics_root()/name
                file = folder/"result.html"
                if folder.is_symlink() or file.is_symlink() or not file.is_file():
                    return self.reply(404)
                return self.reply(200,file.read_bytes(),"text/html; charset=utf-8","SAMEORIGIN")
            if self.path == "/state":
                return self.reply(200, json.dumps(operator.snapshot()).encode(), "application/json")
            self.reply(404)

        def do_POST(self):
            if not self.local_host() or self.headers.get("Origin") != "http://" + self.headers["Host"]:
                return self.reply(403)
            if self.path not in ("/command/launch", "/command/home", "/command/live", "/command/stop", "/command/monitor"):
                return self.reply(404)
            accepted = operator.request(self.path.rsplit("/", 1)[1], self.headers.get("X-OMX-Ticket"))
            self.reply(202 if accepted else 409)

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ui-port", default=8765, type=int)
    for flag in ("camera", "port", "server", "remote-model", "calibration", "base-transform",
                 "num-hands", "hand-points", "link-scope", "distance-preset", "clear-seconds"):
        parser.add_argument("--" + flag)
    options = vars(parser.parse_args())
    port = options.pop("ui_port")
    worker_args = [item for name, value in options.items() if value is not None
                   for item in ("--" + name.replace("_", "-"), value)]
    operator = Operator(worker_args)
    server = make_server(operator, port)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"OMX 조작 화면  http://127.0.0.1:{server.server_port}", flush=True)
    print("sudo 또는 GPU 서버 SSH 인증을 요청하면 이 터미널에서 입력하세요.", flush=True)
    try:
        while True:
            operator.tick()
            time.sleep(.08)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        operator.shutdown()


if __name__ == "__main__":
    main()
