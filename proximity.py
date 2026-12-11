"""Software proximity interlock. All times are Linux CLOCK_MONOTONIC seconds."""
import math

MAX_AGE = 0.45
CLEAR_SECONDS = 3.0
SLOW_SPEED = 0.5
RELEASE_SECONDS = .25
# Distances in metres: enter stop, enter slow, leave stop, leave slow.
GRIPPER_ZONES = (.01, .05, .015, .06)
STOP_M, SLOW_M, STOP_EXIT_M, SLOW_EXIT_M = GRIPPER_ZONES
STOP_MM, SLOW_MM = 1000 * STOP_M, 1000 * SLOW_M


POLICY = "gripper-20-10-5-1"
LEGACY_POLICY = "gripper-5-1"
# Upper inclusive clearance in millimetres, controller scale, UI label.
BANDS = ((10, 0., "정지"), (50, .25, "감속 1"), (100, .5, "감속 2"), (200, .75, "감속 3"))
BAND_LABEL = {scale: name for _, scale, name in BANDS}
BAND_LABEL[1.] = "정상"


class DistancePolicy:
    def __init__(self, preset="standard", clear_seconds=CLEAR_SECONDS, scope="gripper"):
        if preset not in ("standard", "wide") or scope not in ("arm", "gripper"):
            raise ValueError("Unknown proximity configuration")
        if not math.isfinite(clear_seconds) or clear_seconds <= 0:
            raise ValueError("clear_seconds must be finite and positive")
        limits = tuple(band[0] for band in BANDS) if preset == "standard" else (50, 100, 180, 250)
        self.bands = tuple((mm, scale, name) for mm, (_, scale, name) in zip(limits, BANDS))
        self.clear_seconds = clear_seconds
        self.stop_mm = limits[0]
        self.release_mm = self.stop_mm + 5
        self.label = "로봇팔" if scope == "arm" else "그리퍼"

    @classmethod
    def from_run(cls, run):
        return cls(run.get("distance_preset", "standard"), run.get("clear_seconds", CLEAR_SECONDS),
                   run.get("link_scope", "gripper"))


def distance_scale(mm, bands=BANDS):
    return next((scale for limit, scale, _ in bands if mm <= limit), 1.)


def stop_distance(mm, graded):
    return mm <= getattr(graded, "stop_mm", STOP_MM) if graded else mm < STOP_MM


class Gate:
    """Enter a closer zone immediately and require sustained clearance to increase speed."""
    def __init__(self, zones=GRIPPER_ZONES):
        self.stop_m, self.slow_m, self.stop_exit_m, self.slow_exit_m = zones
        self.clear_seconds = CLEAR_SECONDS
        self.last = None
        self.last_input = None
        self.clear_frame = False
        self.absent_since = None
        self.hand_hold = False
        self.mode = "UNKNOWN"
        self.distance = None
        self.distance_bound = False
        self.link = ""
        self.reason = "비전 입력 대기"
        self.slow_speed = SLOW_SPEED
        self.zone = "RUN"
        self.release = None
        self.last_reset = ""
        self.epoch = 0

    def _confirmed(self, stamp, transition):
        if self.release is None or self.release[0] != transition:
            self.release = (transition, stamp)
            return False
        return stamp - self.release[1] >= RELEASE_SECONDS

    def _stop(self, mode, reason):
        self.release = None
        if self.mode == "SLOW":
            self.hand_hold = True
        if self.absent_since is not None:
            self.last_reset = reason
        if self.mode in ("RUN", "SLOW", "SYNC_WAIT"):
            self.epoch += 1
        self.mode, self.reason = mode, reason
        self.absent_since = None
        self.clear_frame = False

    def observation(self, stamp, kind, distance, link, now):
        self.distance_bound = False
        if self.last is not None and now - self.last > MAX_AGE:
            self._stop("UNKNOWN", "영상 수신 지연")
        if (not math.isfinite(stamp) or not 0 <= now - stamp <= MAX_AGE
                or (self.last_input is not None and stamp <= self.last_input)):
            self._stop("UNKNOWN", "만료되거나 순서가 바뀐 관측")
            self.distance, self.link = None, ""
            return
        if self.last is not None and stamp - self.last > MAX_AGE:
            self._stop("UNKNOWN", "연속 관측 끊김")
        self.last_input = stamp
        was_clear = self.clear_frame
        self.clear_frame = False
        self.distance, self.link = None, ""
        if kind == "rgb_clear_unsynced" and self.mode == "RUN" and was_clear:
            # A single RGB-only absence can withhold new targets, never refresh the RGB-D watchdog.
            self.mode, self.reason = "SYNC_WAIT", "손 미검출 · 다음 RGB-D 프레임 대기"
            return
        self.last = stamp
        if kind in ("hand", "hand_bound") and distance is not None and math.isfinite(distance) and distance >= 0:
            self.distance, self.link = distance, link
            self.distance_bound = kind == "hand_bound"
            if self.absent_since is not None:
                self.last_reset = "손 재검출"
                self.absent_since = None
            self._hand_zone(stamp, distance)
        elif kind == "clear":
            if self.mode == "SLOW" and not self.hand_hold:
                if not self._confirmed(stamp, "slow_clear"):
                    self.reason = "감속 유지 · 손 미검출 확인 중"
                    return
            elif self.mode != "SLOW":
                self.release = None
            if self.mode in ("UNKNOWN", "STOP", "WAIT", "REACQUIRE"):
                if self.absent_since is None:
                    self.absent_since = stamp
                    if not self.hand_hold:
                        self.mode, self.reason = "REACQUIRE", "손 미검출 1/2 · 다음 정상 영상 확인 중"
                        return
                if self.hand_hold and round(stamp * 1e9) - round(self.absent_since * 1e9) < int(self.clear_seconds * 1e9):
                    if self.mode == "STOP" and stamp - self.absent_since < RELEASE_SECONDS:
                        self.reason = "손 미검출 확인 중 · 정지 유지"
                    else:
                        self.mode, self.reason = "WAIT", "연속 손 미검출 확인 중"
                    return
            self.absent_since = None
            self.hand_hold = False
            self.zone, self.release = "RUN", None
            self.mode, self.reason = "RUN", "손 미검출"
            self.clear_frame = True
        else:
            if kind in ("unmeasured_hand", "hand", "hand_bound"):
                self.hand_hold = True
            self._stop("UNKNOWN", link or "거리 측정 불가")

    def _hand_zone(self, stamp, distance):
        if distance < self.stop_m:
            self.zone = "STOP"
            self._stop("STOP", f"손끝 깊이 일부 누락 · {self.stop_m*100:g} cm 간격 확인 대기"
                       if self.distance_bound else f"손끝 거리 {self.stop_m*100:g} cm 미만")
            self.hand_hold = True
            return
        if self.zone == "STOP":
            if distance < self.stop_exit_m:
                self.release = None
            if distance < self.stop_exit_m or not self._confirmed(stamp, "stop_to_slow"):
                self.mode, self.reason = "STOP", f"손끝 거리 {self.stop_exit_m*100:g} cm 이상 유지 확인 중"
                return
            self.zone, self.release = "SLOW", None
        if self.zone == "SLOW" and distance >= self.slow_exit_m and not self.distance_bound:
            if self._confirmed(stamp, "slow_to_run"):
                self.zone, self.release = "RUN", None
        else:
            self.release = None
            if distance < self.slow_m or self.distance_bound:
                self.zone = "SLOW"
        self.mode = self.zone
        self.hand_hold = False
        if self.distance_bound:
            self.reason = "일부 손끝 깊이 누락 · 거리 하한으로 감속"
        elif self.zone == "RUN":
            self.reason = f"손끝 거리 {self.slow_m*100:g} cm 이상"
        elif distance < self.slow_m:
            self.reason = f"손끝 거리 {self.slow_m*100:g} cm 미만"
        else:
            self.reason = f"손끝 거리 {self.slow_exit_m*100:g} cm 이상 유지 확인 중"

    def view(self, now):
        age = None if self.last is None else now - self.last
        if age is None or age > MAX_AGE:
            self._stop("UNKNOWN", "최신 비전 입력 없음")
            self.distance, self.link = None, ""
        remaining = None
        if self.absent_since is not None and self.hand_hold:
            remaining = max(0.0, self.clear_seconds - (self.last - self.absent_since))
        return dict(mode=self.mode, speed={"RUN": 1.0, "SLOW": self.slow_speed}.get(self.mode, 0.0),
                    remaining=remaining, distance=self.distance, distance_bound=self.distance_bound,
                    link=self.link, reason=self.reason,
                    age=age, epoch=self.epoch, last_reset=self.last_reset)


class WorkspaceGate(Gate):
    """Apply the configured workspace thresholds to the camera clearance."""
    def __init__(self, policy=None):
        super().__init__()
        self.policy = policy or DistancePolicy()
        self.clear_seconds = self.policy.clear_seconds
        self.stop_exit_m = self.policy.release_mm / 1000
        self.measured = None

    def _hand_zone(self, stamp, distance):
        requested = distance_scale(distance * 1000, self.policy.bands)
        if self.distance_bound:
            requested = min(requested, .5)
        current = {"RUN": 1., "STOP": 0., "SLOW": self.slow_speed}[self.zone]
        if requested == 0:
            self.zone = "STOP"
            reason = ("깊이 일부 누락 · " if self.distance_bound else "") + f"거리 {self.policy.stop_mm/10:g} cm 이하"
            self._stop("STOP", reason)
            self.hand_hold = True
            return
        if requested > current:
            if current == 0 and distance < self.stop_exit_m:
                self.release = None
                self.mode, self.reason = "STOP", f"거리 {self.policy.release_mm/10:g} cm 이상 유지 확인 중"
                return
            if not self._confirmed(stamp, ("increase", requested)):
                self.mode = self.zone
                self.reason = BAND_LABEL[current] + " 유지 · 거리 확보 확인 중"
                return
        self.release = None
        if requested < 1:
            self.slow_speed = requested
        self.zone = self.mode = "RUN" if requested == 1 else "SLOW"
        self.hand_hold = False
        self.reason = BAND_LABEL[requested] + (" · 일부 손끝 깊이 누락, 거리 하한 적용" if self.distance_bound else " · 손 측정점 거리")

    def observation(self, stamp, kind, distances, reason, now):
        data = distances if isinstance(distances, dict) else {}
        distance = data.get("gripper")
        self.measured = None
        if kind in ("hand", "hand_bound"):
            if type(distance) not in (int, float) or not math.isfinite(distance) or distance < 0:
                kind, reason, distance = "unmeasured_hand", self.policy.label + " 거리 측정 대기", None
            else:
                reason = data.get("gripper_link", reason)
                measured = data.get("measured")
                if kind == "hand" and type(measured) in (int, float) and math.isfinite(measured) and measured >= 0:
                    self.measured = measured
        super().observation(stamp, kind, distance, reason, now)

    def view(self, now):
        state = super().view(now)
        if state["distance"] is not None:
            state["reason"] = self.policy.label + " · " + state["reason"]
        state.update(distance_scope=self.policy.label, band_cm=[b[0]/10 for b in self.policy.bands],
                     clear_seconds=self.clear_seconds, release_cm=self.stop_exit_m*100)
        state["gripper_measured"] = self.measured if state["distance"] is not None else None
        return state
