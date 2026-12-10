"""One capture owner supplies original RGB to ACT and co-registered depth to vision."""
import base64
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "vision"))
from astra_calibrate import depth_rays, open_pair
from geometry import RGBDAlignment, load_extrinsic
from hand_tracker import HandTracker, prepare_model
from openni_depth import read_depth
from hand_distance import ArmEnvelope, GRIPPER_LABELS
from proximity import WorkspaceGate, MAX_AGE


def timed_depth_read(lib, stream):
    started = time.monotonic()
    depth, frame_id = read_depth(lib, stream, with_id=True)
    return depth, frame_id, started, time.monotonic()


def read_pair(cap, lib, stream, reader, last_id):
    stamp = time.monotonic()
    pending = reader.submit(timed_depth_read, lib, stream)
    ok, color = cap.read()
    color_at = time.monotonic()
    depth, frame_id, depth_start, depth_at = pending.result()
    captured_at = max(color_at, depth_at)
    if not ok or color is None or color.shape != (480, 640, 3) or depth.shape != (480, 640):
        raise RuntimeError("640×480 RGB-D 프레임 수신 실패")
    sync_issue = ""
    if frame_id == last_id:
        sync_issue = "깊이 프레임 번호 반복"
    elif captured_at - stamp >= .15 or abs(color_at - depth_at) >= .08 or depth_at - depth_start >= .08:
        sync_issue = "RGB·깊이 수신 시간차"
    return (stamp, color, depth, sync_issue, captured_at, (stamp + color_at) / 2), frame_id


def pose_at_frame(poses, stamp):
    """Interpolate measured encoder samples around the estimated RGB acquisition time."""
    nearby = [(t, q) for t, q in poses if abs(t - stamp) <= .05]
    if not nearby:
        return None
    before = max((p for p in nearby if p[0] <= stamp), key=lambda p: p[0], default=None)
    after = min((p for p in nearby if p[0] >= stamp), key=lambda p: p[0], default=None)
    if before is None or after is None:
        return min(nearby, key=lambda p: abs(p[0] - stamp))[1]
    if before[0] == after[0]:
        return before[1]
    a, b = np.asarray(before[1]), np.asarray(after[1])
    if np.any(np.abs(b - a) >= 2048):
        return None
    return a + (b - a) * ((stamp - before[0]) / (after[0] - before[0]))


def prepare_depth(align, depth):
    started = time.monotonic()
    aligned = align.align_depth(depth)
    usable = np.count_nonzero((aligned >= 550) & (aligned <= 3000)) > aligned.size * .05
    return aligned, usable, time.monotonic() - started


def team_measurement(hands, arm, *, rgb_ok, depth_ok):
    """Monitor the directly measured fingertips separately from the conservative clearance."""
    out = dict(counts=[], distance=None, link="", status="")
    if not rgb_ok:
        out["status"] = "RGB·깊이 동기화 대기"
        return out
    measured_points = []
    for hand in hands:
        out["counts"].append(len(hand.valid_indices))
        measured_points.extend(hand.points_base_m)
    if not depth_ok:
        out["status"] = "깊이 영상 대기"
    elif not hands:
        out["status"] = "손 미검출"
    elif not measured_points:
        out["status"] = "유효한 깊이 없음"
    elif arm is None:
        out["status"] = "팔 위치 확인 대기"
    else:
        points = np.asarray(measured_points, dtype=np.float64)
        if np.isfinite(points).all():
            out["distance"], out["link"] = arm.nearest(points, margin_m=0.0, boxes=arm.gripper_boxes)
            out["status"] = "일부 손끝 누락" if min(out["counts"]) < 5 else "손끝 5개 측정"
        else:
            out["status"] = "좌표 측정 오류"
    return out


class CameraSupervisor:
    def __init__(self, args, ui, scene):
        self.ui = ui
        self.compare_team = args.monitor
        self.terminal_diagnostics = getattr(args, "panel_fd", None) is None
        self.extrinsic = load_extrinsic(args.base_transform)
        self.align = RGBDAlignment(json.loads(args.calibration.read_text(encoding="utf-8")))
        self.arm = ArmEnvelope(scene)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.failed = threading.Event()
        self.error = ""
        self.latest = self.raw = self.bridge = None
        self.preview_ready = threading.Condition()
        self.preview_image = None
        self.poses = deque(maxlen=60)
        self.preflight = WorkspaceGate()

    def start(self):
        prepare_model()
        for fn in (self.capture, self.analyze, self.encode_preview):
            threading.Thread(target=self.protected, args=(fn,), daemon=True).start()

    def protected(self, fn):
        try:
            fn()
        except Exception as exc:
            self.error = str(exc)
            self.failed.set()
            self.stop.set()
            self.ui.mark(vision="오류", error=str(exc))
            with self.lock:
                bridge = self.bridge
            if bridge:
                try:
                    bridge.vision(time.monotonic(), "invalid", None, "비전 연결 오류")
                except (ValueError, OSError):
                    pass

    def capture(self):
        with open_pair() as (cap, lib, stream), ThreadPoolExecutor(max_workers=1) as reader:
            if not np.allclose(depth_rays(lib, stream), self.align.depth_rays, atol=1e-5):
                raise RuntimeError("Astra 깊이 투영과 보정 파일이 일치하지 않습니다")
            last_id = None
            while not self.stop.is_set():
                frame, last_id = read_pair(cap, lib, stream, reader, last_id)
                with self.lock:
                    self.raw = frame

    def encode_preview(self):
        while not self.stop.is_set():
            with self.preview_ready:
                self.preview_ready.wait_for(lambda: self.preview_image is not None or self.stop.is_set(),timeout=.25)
                image, self.preview_image = self.preview_image, None
            if image is not None:
                ok, jpg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok:
                    self.ui.frame(jpg.tobytes())

    def analyze(self):
        processed = 0
        last_depth_report = None
        peaks = {}
        window_start = None
        window_intervals = 0
        last_sent_at = None
        with HandTracker(num_hands=2) as tracker, ThreadPoolExecutor(max_workers=1) as worker:
            while not self.stop.is_set():
                with self.lock:
                    frame, bridge = self.raw, self.bridge
                if frame is None or frame[0] == processed:
                    self.stop.wait(0.006)
                    continue
                previous_stamp = processed
                processed, color, depth, sync_issue, captured_at, rgb_at = frame
                analysis_at = time.monotonic()
                distance, link = None, ""
                pending_depth = worker.submit(prepare_depth, self.align, depth)
                image = self.align.rectify_color(color)
                grey = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
                rgb_ok = cv2.meanStdDev(grey)[1].item() > 3
                kind = "invalid"
                hand_seconds = 0.0
                if rgb_ok:
                    hand_started = time.monotonic()
                    detections = tracker.detect_pixels(image, int(processed * 1e9))
                    hand_seconds = time.monotonic() - hand_started
                aligned, depth_ok, alignment_seconds = pending_depth.result()
                # Joint samples may have arrived while the hand detector was processing this image.
                with self.lock:
                    pose = min(self.poses, key=lambda p: abs(p[0] - processed), default=None)
                    image_pose = pose_at_frame(self.poses, rgb_at)
                depth_reports = []
                hands = []
                arm_for_frame = None
                timing_only_clear = rgb_ok and sync_issue == "RGB·깊이 수신 시간차" and not detections
                if rgb_ok and depth_ok and (not sync_issue or timing_only_clear):
                    clear_kind = "rgb_clear_unsynced" if timing_only_clear else "clear"
                    hand_started = time.monotonic()
                    hands = tracker.attach_depth(detections, aligned, self.align.intrinsics, self.extrinsic,
                                                 fingertips_only=True)
                    hand_seconds += time.monotonic() - hand_started
                    for hand_no, hand in enumerate(hands, 1):
                        for index, uv in enumerate(hand.landmarks_px):
                            if np.isfinite(uv).all() and (uv >= 0).all() and (uv < [640, 480]).all():
                                xy = tuple(np.rint(uv).astype(int))
                                valid = index not in hand.missing_depth
                                cv2.circle(image, xy, 4, (54, 207, 180) if valid else (20, 20, 255),
                                           -1 if valid else 1, cv2.LINE_AA)
                        if hand.missing_depth:
                            depth_reports.append(f"손 {hand_no} 손끝 깊이 {len(hand.valid_indices)}/5")
                    if bridge is None:
                        kind = clear_kind if not hands else "invalid"
                        link = "시작 전 손 검출" if hands else (sync_issue or "드라이버 기동 전 시야 확인")
                    elif image_pose is None:
                        link = "동기화된 관절값 없음"
                    else:
                        self.arm.update(image_pose)
                        visible, outlines = self.arm.project(self.extrinsic, self.align.intrinsics)
                        if visible:
                            arm_for_frame = self.arm
                        if not visible:
                            link = "팔이 보정 시야를 벗어남"
                        elif not hands:
                            kind, link = clear_kind, sync_issue
                        else:
                            try:
                                distance, partial = self.arm.gripper_distance(
                                    hands, self.extrinsic, self.align.intrinsics)
                                link = distance["gripper_link"]
                                kind = "hand_bound" if partial else "hand"
                            except ValueError as exc:
                                link = str(exc)
                        for name, corners in outlines.items():
                            is_gripper = name in GRIPPER_LABELS
                            color_bgr = (255, 205, 64) if is_gripper else (170, 190, 120)
                            if name == link:
                                color_bgr = (54, 130, 246)
                            cv2.polylines(image, [cv2.convexHull(corners)], True, color_bgr,
                                          2 if is_gripper else 1, cv2.LINE_AA)
                else:
                    if not rgb_ok:
                        link = "RGB 영상 명암 부족"
                    elif not depth_ok:
                        link = "유효 깊이 영상 부족"
                    else:
                        link = sync_issue + (" · 손 검출, 거리 확인 대기" if detections else "")
                if kind == "invalid" and rgb_ok and detections:
                    kind = "unmeasured_hand"
                # Send the gate decision before doing preview encoding.
                if bridge is not None:
                    bridge.vision(processed, kind, distance, link)
                sent_at = time.monotonic()
                if self.terminal_diagnostics and depth_reports and (last_depth_report is None or sent_at-last_depth_report >= 1):
                    print("[손 깊이] " + " | ".join(depth_reports), flush=True)
                    last_depth_report = sent_at
                with self.lock:
                    self.preflight.observation(processed, kind, distance, link, time.monotonic())
                    before_driver = self.preflight.view(time.monotonic())
                    if kind in ("clear", "hand", "hand_bound") and pose is not None and abs(pose[0] - processed) <= .15:
                        self.latest = processed, color, list(pose[1])
                    else:
                        self.latest = None
                if bridge is None:
                    self.ui.update(dict(**before_driver, phase="비전 준비", active=False,
                                        cursor=0, total=0))
                if self.compare_team or self.ui.metrics is not None:
                    result = team_measurement(hands, arm_for_frame,
                                              rgb_ok=rgb_ok and not sync_issue, depth_ok=depth_ok)
                    if self.ui.metrics is not None:
                        self.ui.metrics.vision(processed, sent_at, kind, distance, link, result,
                                               len(detections) if rgb_ok else None)
                    if self.compare_team:
                        self.ui.mark(team_measurement=result, team_stamp=processed)
                with self.preview_ready:
                    self.preview_image = image
                    self.preview_ready.notify()
                self.ui.mark(vision="손 거리 하한" if kind == "hand_bound" else
                             ("RGB-D" if kind in ("clear", "hand") else link))
                timings = {"읽기": captured_at-processed, "처리시작대기": analysis_at-captured_at,
                           "정렬": alignment_seconds, "손검출": hand_seconds,
                           "판정까지": sent_at-processed}
                if last_sent_at is not None:
                    timings["결과간격"] = sent_at-last_sent_at
                    timings["직전영상나이"] = sent_at-previous_stamp
                last_sent_at = sent_at
                for name, seconds in timings.items():
                    peaks[name] = max(peaks.get(name, 0.0), seconds)
                if window_start is None:
                    window_start = sent_at
                else:
                    window_intervals += 1
                if sent_at - window_start >= 3:
                    span = sent_at-window_start
                    hz = window_intervals/span
                    self.ui.mark(vision_fps=hz)
                    if self.ui.metrics is not None:
                        self.ui.metrics.add("vision_timing",sent_at-self.ui.metrics.origin,window_intervals+1,span,hz,
                                            *(1000*peaks[k] for k in ("읽기","처리시작대기","정렬","손검출","판정까지")))
                    window_start, window_intervals = sent_at, 0
                    summary = " ".join(f"{k}={v*1000:.0f}" for k, v in peaks.items())
                    if self.terminal_diagnostics:
                        print(f"[비전 구간별 최대 ms] {summary}", flush=True)
                    peaks.clear()

    def ready(self):
        with self.lock:
            return self.preflight.view(time.monotonic())["speed"] > 0

    def add_pose(self, state):
        stamp = time.monotonic() - (time.time() - state["stamp"])
        with self.lock:
            self.poses.append((stamp, state["ticks"]))

    def observation(self, seq):
        with self.lock:
            latest = self.latest
        if latest is None or not 0 <= time.monotonic() - latest[0] <= MAX_AGE:
            return None
        stamp, color, ticks = latest
        ok, jpg = cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError("ACT RGB 인코딩 실패")
        return {"seq": seq, "ticks": ticks, "jpeg": base64.b64encode(jpg).decode("ascii")}, stamp

