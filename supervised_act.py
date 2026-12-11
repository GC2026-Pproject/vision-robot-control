"""Ubuntu OMX-F proximity monitor and supervised ACT execution."""
import argparse
from contextlib import ExitStack, contextmanager, nullcontext
import json
import math
import os
from pathlib import Path
import queue
import shlex
import subprocess
import sys
import threading
import time

from dashboard import Dashboard
from proximity import DistancePolicy, WorkspaceGate

ROOT = Path(__file__).resolve().parent
SCENE = ROOT / "models/mujoco/omx/scene.xml"


class Bridge:
    def __init__(self, proc, camera, ui):
        self.proc, self.camera, self.ui = proc, camera, ui
        self.lock = threading.Lock()
        self.replies = queue.Queue()
        self.state = {}
        self.dead = threading.Event()
        threading.Thread(target=self.receive, daemon=True).start()

    def receive(self):
        try:
            for line in self.proc.stdout:
                if line.startswith("STATE "):
                    data = json.loads(line[6:])
                    self.camera.add_pose(data)
                    self.state = data
                    self.ui.update(data)
                    if self.ui.metrics is not None:
                        self.ui.metrics.robot(data)
                elif line.startswith("SCALE ") and self.ui.metrics is not None:
                    self.ui.metrics.command(json.loads(line[6:]))
                elif line.startswith("OMX "):
                    self.replies.put(json.loads(line[4:]))
                else:
                    print(line.rstrip(), file=sys.stderr)
        finally:
            self.dead.set()
            self.replies.put({"error": "팔로워 ROS 연결이 종료되었습니다"})

    def disconnect(self):
        self.camera.shutdown()
        with self.lock:
            if not self.proc.stdin.closed:
                self.proc.stdin.close()

    def send(self, obj):
        with self.lock:
            self.proc.stdin.write(json.dumps(obj, separators=(",", ":")) + "\n")
            self.proc.stdin.flush()

    def vision(self, stamp, kind, distance, link):
        self.send(dict(op="vision", stamp=stamp, kind=kind, distance=distance, link=link))

    def result(self, timeout=None):
        deadline = None if timeout is None else time.monotonic()+timeout
        while True:
            if self.camera.failed.is_set():
                raise RuntimeError(self.camera.error)
            try:
                data = self.replies.get(timeout=.15)
            except queue.Empty:
                if self.dead.is_set() or (deadline and time.monotonic() > deadline):
                    raise RuntimeError("팔로워 ROS 응답 없음")
                continue
            if "error" in data:
                raise RuntimeError(data["error"])
            return data


def text(name):
    return (ROOT / name).read_text(encoding="utf-8")


def dispatch(bridge, limits, path, phase, interval, *, prediction_epoch=None):
    if not bridge.state:
        raise RuntimeError("팔로워 실측 위치 없음")
    unit = math.tau / 4096
    commands = []
    corrections = {}
    for row in path:
        if len(row) != 6:
            raise ValueError("Expected six ACT targets")
        command = list(row)
        for joint, (angle, (lo, hi)) in enumerate(zip(row, limits, strict=True)):
            mid = 11 + joint
            if not math.isfinite(angle) or not -2048*unit <= angle <= 2047*unit:
                raise ValueError(f"ID {mid} 단회전 위치로 해석할 수 없는 목표: {angle} rad")
            if (lo-2048)*unit <= angle <= (hi-2048)*unit:
                continue
            if prediction_epoch is None:
                raise ValueError(f"ID {mid} target {angle} rad outside [{lo}, {hi}] ticks")
            boundary = lo if angle < (lo-2048)*unit else hi
            command[joint] = (boundary - 2048) * unit
            corrections.setdefault((mid, boundary), 2048 + angle/unit)
        commands.append(command)
    if prediction_epoch is not None:
        latest = bridge.state
        if not latest.get("speed") or latest.get("epoch") != prediction_epoch:
            bridge.ui.mark(path_note="비전 상태 변경 · 새 영상 대기")
            return None
        if corrections:
            details = ", ".join(f"ID {mid} {original:.1f}→{bound}틱"
                                for (mid, bound), original in corrections.items())
            bridge.ui.mark(path_note=f"ACT 목표 {len(path)}개 전송 · 범위 보정 {details}")
        else:
            bridge.ui.mark(path_note=f"원본 ACT 목표 {len(path)}개 전송")
    bridge.send(dict(op="play", phase=phase, interval=interval, actions=commands if corrections else path))
    return bridge.result()


def next_observation(cam, bridge, seq, after=0):
    while True:
        if cam.failed.is_set() or bridge.dead.is_set():
            raise RuntimeError(cam.error or "팔로워 연결 끊김")
        if bridge.state.get("speed", 0) > 0:
            result = cam.observation(seq)
            if result and result[1] > after:
                return result
        time.sleep(.015)


def home_path(start, target, fps):
    distance_deg = max(abs(a - b) for a, b in zip(start, target, strict=True)) * 360 / 4096
    if distance_deg == 0:
        return []
    max_speed, acceleration = 10.0, 25.0  # degrees/s and degrees/s² on the longest-moving joint
    speed = min(max_speed, math.sqrt(acceleration * distance_deg))
    ramp = speed / acceleration
    duration = distance_deg / speed + ramp
    count = math.ceil(duration * fps)
    path = []
    for index in range(1, count + 1):
        t = duration * index / count
        if t < ramp:
            traveled = acceleration * t**2 / 2
        elif t <= duration - ramp:
            traveled = speed * (t - ramp / 2)
        else:
            traveled = distance_deg - acceleration * (duration - t)**2 / 2
        fraction = traveled / distance_deg
        path.append([(a + (b - a) * fraction - 2048) * math.tau / 4096
                     for a, b in zip(start, target, strict=True)])
    return path


def move_to_training_start(cam, bridge, limits):
    from run_act import TRAINING_START
    from run_follower_act import DATASET_FPS
    next_observation(cam, bridge, 0)
    bridge.send(dict(op="state"))
    feedback = bridge.result(3)
    start = feedback["held"]
    path = home_path(start, TRAINING_START, DATASET_FPS)
    if not path:
        return feedback
    bridge.ui.mark(path_note=f"시작 자세 복귀 · 정상 속도 계획 {len(path)/DATASET_FPS:.1f}초")
    return dispatch(bridge, limits, path, "시작 자세", 1/DATASET_FPS)


def serial_monitor(cam, ui, port_path):
    """Read-only cold-start commissioning, when Docker confirms no follower container exists."""
    import fcntl
    import termios
    from dynamixel_sdk import GroupSyncRead, PacketHandler, PortHandler
    gate = WorkspaceGate(cam.preflight.policy)
    guard = threading.Lock()
    class Observer:
        def vision(self, stamp, kind, distance, link):
            with guard:
                gate.observation(stamp, kind, distance, link, time.monotonic())
    port = PortHandler(str(port_path))
    if not port.openPort():
        raise RuntimeError("팔로워 시리얼 포트를 열 수 없습니다")
    try:
        if not port.setBaudRate(1_000_000):
            raise RuntimeError("팔로워 통신 속도 설정 실패")
        fcntl.ioctl(port.ser.fileno(), termios.TIOCEXCL)
        packet = PacketHandler(2.0)
        reader = GroupSyncRead(port, packet, 132, 4)
        for mid in range(11, 17):
            if packet.ping(port, mid) != (1060 if mid <= 13 else 1200, 0, 0) or not reader.addParam(mid):
                raise RuntimeError(f"팔로워 ID {mid} 확인 실패")
        ui.mark(gpu="모니터 전용")
        with cam.lock:
            cam.bridge = Observer()
        while not cam.failed.is_set():
            if reader.txRxPacket() or not all(reader.isAvailable(i, 132, 4) for i in range(11, 17)):
                raise RuntimeError("팔로워 관절값 읽기 실패")
            ticks = [reader.getData(i, 132, 4) for i in range(11, 17)]
            if any(t > 4095 for t in ticks):
                raise RuntimeError("관절 엔코더가 단일 회전 기준 범위를 벗어났습니다")
            cam.add_pose(dict(stamp=time.time(), ticks=ticks))
            with guard:
                view = gate.view(time.monotonic())
            ui.update(dict(**view, active=False, cursor=0, total=0, phase="관찰 전용"))
            cam.stop.wait(.03)
        raise RuntimeError(cam.error)
    finally:
        cam.shutdown()
        port.closePort()


def connect_follower(cam, ui, docker, port, monitor, stage):
    from run_follower_act import NAME, driver
    running = subprocess.check_output(docker + ["ps", "--filter", "name=^/"+NAME+"$",
                                               "--format", "{{.Names}}"], text=True).splitlines()
    if NAME in running:
        stage("실행 중인 팔로워 ROS 드라이버에 연결 중")
        driver(docker, Path(port), stop=False, reuse_only=True)
        return True
    if monitor:
        stage("모니터 전용 · USB로 팔로워 관절을 읽는 중")
        serial_monitor(cam, ui, port)
        return False
    ui.mark(vision="작업 영역 확인 중")
    previous = None
    while not cam.ready():
        if cam.failed.is_set():
            raise RuntimeError(cam.error)
        with cam.lock:
            view = cam.preflight.view(time.monotonic())
        reason = view["reason"]
        if view["remaining"] is not None:
            reason += f' · {math.ceil(view["remaining"])}초 남음'
        if reason != previous:
            stage("시작 전 비전 확인 · " + reason + " (카메라 시야에서 손을 빼 주세요)")
            previous = reason
        time.sleep(.05)
    stage("팔로워 ROS 드라이버 시작 중")
    driver(docker, Path(port), stop=False, activation_check=cam.ready)
    return True


def work(args, ui, stage):
    stage("보정 파일과 팔로워 설정을 읽는 중")
    import fcntl
    from camera_supervisor import CameraSupervisor
    from run_follower_act import NAME, SETUP, DATASET_FPS, docker_cli, first_message, pipe
    os.environ["ASTRA_COLOR_DEVICE"] = args.camera
    if args.port is None:
        raise ValueError("팔로워 USB 경로를 --port 또는 OMX_FOLLOWER_PORT로 지정하세요.")
    if args.live and (not args.server or not args.remote_model or not args.remote_model.startswith("/") or "," in args.remote_model):
        raise ValueError("GPU의 SSH 접속명과 체크포인트 절대경로를 --server 및 --remote-model로 지정하세요.")
    cam = CameraSupervisor(args, ui, SCENE)
    stage("Docker 권한 확인 중 · 실행 터미널에 sudo 암호 요청이 있으면 입력하세요")
    docker = docker_cli()
    port = args.port
    with ExitStack() as stack:
        lockdir = Path(os.environ.get("XDG_RUNTIME_DIR", str(Path.home()/".cache")))
        lockdir.mkdir(parents=True, exist_ok=True)
        lock = stack.enter_context((lockdir/"omx-follower-act.lock").open("a"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("다른 OMX 프로그램이 팔로워를 사용 중입니다. 실행 중인 다른 ACT 또는 모니터 터미널을 확인하세요.") from exc
        stage("Astra 카메라와 손 검출기 시작 중")
        cam.start()
        stack.callback(cam.shutdown)
        if not connect_follower(cam, ui, docker, port, args.monitor, stage):
            return
        base = text("ros_follower_bridge.py").partition('if __name__ == "__main__":')[0]
        policy_options = dict(preset=args.distance_preset, clear_seconds=args.clear_seconds, scope=args.link_scope)
        code = base + f"\nPOLICY_OPTIONS = {policy_options!r}\nEMIT_METRICS = {bool(args.live)}\n" + text("proximity.py") + "\n" + text("guard_bridge.py")
        proc = stack.enter_context(pipe(docker + ["exec", "-i", NAME, "/bin/bash", "-c",
                                                 SETUP+'python3 -u -c "$1"', "bridge", code]))
        bridge = Bridge(proc, cam, ui)
        stack.callback(bridge.disconnect)
        with cam.lock:
            cam.bridge = bridge
        stage("ROS에서 팔로워 관절 응답을 기다리는 중")
        setup = bridge.result(70)
        limits = setup["limits"]
        if args.monitor:
            stage("모니터 전용 · ROS 관절 연결됨")
            ui.mark(gpu="모니터 전용")
            while not bridge.dead.wait(.1):
                if cam.failed.is_set():
                    raise RuntimeError(cam.error)
            raise RuntimeError("팔로워 모니터가 종료되었습니다")

        if args.launch:
            print("팔로워 드라이버와 토크 상태 확인 완료.", flush=True)
            return
        if args.home:
            stage("시작 자세 복귀 · 비전이 허용하면 이동합니다")
            feedback = move_to_training_start(cam, bridge, limits)
            print("시작 자세 명령 완료. 현재 관절 위치", feedback["ticks"], flush=True)
            return

        modelpath = args.remote_model
        cmd = ["docker", "run", "--rm", "--pull=never", "-i", "--network", "none",
               "--device=nvidia.com/gpu=all", "--mount", f"type=bind,source={modelpath},target=/model,readonly",
               "omx-act-training:cyclo-v1", "-u", "-c", text("infer_act.py"), "--stream", "--device", "cuda"]
        stage("원격 GPU 연결 중 · 실행 터미널에 SSH 암호 요청이 있으면 입력하세요")
        gpu = stack.enter_context(pipe(["ssh", "-T", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=10",
                                       "-o", "ServerAliveCountMax=2", "--", args.server, shlex.join(cmd)]))
        # Close the robot command stream before waiting for the remote GPU process to exit.
        stack.callback(bridge.disconnect)
        ui.mark(gpu="SSH 연결 중")
        ready = first_message(gpu, 150)
        if not (ready.get("device") == "cuda" and ready.get("n_action_steps") == ready.get("chunk_size") == 100
                and ready.get("temporal_ensemble_coeff") is None):
            raise ValueError("팀 ACT 20k CUDA 체크포인트 설정 불일치")
        ui.mark(gpu=ready["name"])
        stage("GPU 연결됨 · 시작 자세 복귀 대기 또는 이동 중")
        with ui.time_task():
            if ui.metrics is not None:
                ui.metrics.marker("home_start")
            move_to_training_start(cam, bridge, limits)
            stage("ACT 실행 중 · 현재 허용 속도와 동작은 아래 모니터를 확인하세요")
            if ui.metrics is not None:
                ui.metrics.marker("act_start")
            try:
                follow_act(cam, bridge, ui, limits, gpu, 1/DATASET_FPS)
                if ui.metrics is not None:
                    ui.metrics.marker("complete_verified")
            finally:
                if ui.metrics is not None:
                    ui.metrics.marker("act_end")


def follow_act(cam, bridge, ui, limits, gpu, interval):
    from box_cycle import BoxCycle
    from live_act import predict

    seq, last, cycle = 0, time.monotonic(), None
    while True:
        seq += 1
        obs, last = next_observation(cam, bridge, seq, last)
        if seq == 1:
            try:
                cycle = BoxCycle(obs)
            except RuntimeError as exc:
                print(f"자동 완료 판별 대기 불가: {exc}. 종료는 Ctrl+C.", flush=True)
        elif cycle and cycle.placed_at_home(obs):
            for _ in range(2):
                obs, last = next_observation(cam, bridge, seq, last)
                if not cycle.placed_at_home(obs):
                    break
            else:
                ui.mark(gpu="작업 완료")
                print("COMPLETE: 상자가 O에 있고 팔로워가 복귀했습니다.", flush=True)
                return
        epoch = bridge.state["epoch"]
        prediction = predict(gpu, obs, 10)
        if prediction["seq"] != seq or len(prediction["actions_rad"]) != 100:
            raise ValueError("GPU 응답 순서 또는 목표 개수 불일치")
        if not bridge.state["speed"] or bridge.state["epoch"] != epoch:
            # No waypoint was issued yet. Acquire the new scene after the hold.
            continue
        ui.mark(sample=seq)
        dispatch(bridge, limits, prediction["actions_rad"], "ACT 추종", interval,
                 prediction_epoch=epoch)
        last = time.monotonic()


def demo(ui, policy=None):
    gate = WorkspaceGate(policy)
    t0 = last = time.monotonic()
    elapsed = 0.0
    ui.mark(source="모의 데모 · 장비 미연결", gpu="모의 입력", vision="모의 손 거리")
    while True:
        now = time.monotonic()
        t = (now-t0) % 26
        kind, d = ("clear", None) if t < 6 or t >= 17 else (
            ("hand", .15) if t < 8 else ("hand", .075) if t < 10 else ("hand", .035) if t < 13 else ("hand", .007) if t < 15 else ("hand", .07))
        distances = None if d is None else dict(gripper=d, measured=d+.016, gripper_link="집게 왼쪽")
        gate.observation(now, kind, distances, "", now)
        s = gate.view(now)
        elapsed += s["speed"]*(now-last)
        last = now
        index = int(elapsed*20)
        s.update(cursor=index%100, total=100, phase="ACT 모의 추종", active=bool(s["speed"]))
        ui.mark(sample=1+index//100)
        ui.update(s)
        time.sleep(.05)


@contextmanager
def record_act(ui, report, settings=None):
    from act_metrics import ActRun
    run = ActRun(settings=settings) if settings else ActRun()
    ui.metrics = run
    def announce(message):
        print(message, flush=True)
        try:
            report("metrics", message)
        except (BrokenPipeError, OSError):
            pass
    announce(f"실험 기록 중 · {run.folder}")
    outcome = "error"
    try:
        yield
        outcome = "completed"
    except KeyboardInterrupt:
        outcome = "interrupted"
        raise
    finally:
        try:
            def result_ready(folder):
                try:
                    report("result_run",folder.name)
                except (BrokenPipeError,OSError):
                    pass
            summary = run.finish(outcome,on_ready=result_ready)
            note = f" · 누락 {run.dropped}행" if run.dropped else ""
            announce(f"회차 결과 저장 · {run.folder / 'result.html'}{note}")
        except Exception as exc:
            announce(f"실험 기록 처리 오류 · {run.folder} · {exc}")


def main():
    from site_settings import defaults
    follower, server, model, calibration_dir = defaults(ROOT)
    p = argparse.ArgumentParser(description=__doc__)
    modes = p.add_mutually_exclusive_group()
    for flag in ("demo", "monitor", "live", "home", "launch"):
        modes.add_argument("--"+flag, action="store_true")
    for flag, name in (("calibration", "astra_rgbd_candidate.json"), ("base-transform", "astra_to_omx_base.json")):
        p.add_argument("--"+flag, type=Path, default=calibration_dir/name)
    p.add_argument("--camera", default=os.environ.get("ASTRA_COLOR_DEVICE", "/dev/video2"))
    p.add_argument("--port", type=Path, default=follower)
    p.add_argument("--server", default=server)
    p.add_argument("--remote-model", default=model)
    p.add_argument("--ui-port", type=int, default=8765)
    p.add_argument("--panel-fd", type=int, help=argparse.SUPPRESS)
    p.add_argument("--num-hands", type=int, choices=(1, 2), default=1)
    p.add_argument("--hand-points", choices=("tips", "tips-palm"), default="tips-palm")
    p.add_argument("--link-scope", choices=("arm", "gripper"), default="arm")
    p.add_argument("--distance-preset", choices=("standard", "wide"), default="standard")
    p.add_argument("--clear-seconds", type=float, default=3.)
    args = p.parse_args()
    args.settings = {name: getattr(args, name) for name in
                     ("num_hands", "hand_points", "link_scope", "distance_preset", "clear_seconds")}
    try:
        args.policy = DistancePolicy.from_run(args.settings)
    except ValueError as exc:
        p.error(str(exc))
    notify = os.fdopen(args.panel_fd, "w", encoding="utf-8") if args.panel_fd is not None else None
    def report(key, value):
        if notify:
            print(json.dumps({key: str(value)[:1200]}, ensure_ascii=False), file=notify, flush=True)

    def show_task_time(summary):
        print(summary, flush=True)
        if notify:
            try:
                report("task_time", summary)
            except BrokenPipeError:
                pass  # The operator panel may already be shutting down.

    ui = None
    try:
        ui = Dashboard(args.ui_port, on_task_end=show_task_time)
        if notify:
            print(ui.server.server_port, file=notify, flush=True)
        print(f"OMX 시작 자세 10°/s · ROS 속도 일시정지 | {ROOT}", flush=True)
        print(f"Ubuntu 작업 모니터  http://127.0.0.1:{ui.server.server_port}", flush=True)
        if args.live or args.home or args.launch or args.monitor:
            try:
                with record_act(ui, report, args.settings) if args.live else nullcontext():
                    work(args, ui, lambda value: report("stage", value))
            except Exception as exc:
                report("error", str(exc) or type(exc).__name__)
                ui.mark(error=str(exc), gpu="중단")
                ui.finish("FAULT", "오류로 실행 종료")
                print(f"실행 중단: {exc}", file=sys.stderr, flush=True)
                if args.panel_fd is not None:
                    raise SystemExit(1)
                print("UI에 오류를 표시합니다. 종료는 Ctrl+C.", flush=True)
                while True:
                    time.sleep(1)
            ui.mark(vision="종료", gpu="작업 완료")
            finished = "상자 배치와 팔 복귀 확인"
            if args.home:
                finished = "시작 자세 명령 완료"
            elif args.launch:
                finished = "팔로워 드라이버 연결 완료"
            ui.finish("DONE", finished)
            if args.panel_fd is not None:
                return
            print("작업 기록을 표시합니다. 종료는 Ctrl+C.", flush=True)
            while True:
                time.sleep(1)
        else:
            with ui.time_task():
                demo(ui, args.policy)
    except KeyboardInterrupt:
        if args.panel_fd is not None:
            raise SystemExit(130)
    except Exception as exc:
        report("error", str(exc) or type(exc).__name__)
        raise
    finally:
        if ui:
            ui.close()
        if notify:
            notify.close()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))

