"""Software proximity interlock. All times are Linux CLOCK_MONOTONIC seconds."""
import math

MAX_AGE = 0.45
CLEAR_SECONDS = 3.0
SLOW_SPEED = 0.5
RELEASE_SECONDS = .25
STOP_EXIT_M = .12
SLOW_EXIT_M = .22


class Gate:
    """Enter a closer zone immediately and require sustained clearance to increase speed."""
    def __init__(self):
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
            if distance < .10:
                self.zone = "STOP"
                self._stop("STOP", "손끝 깊이 일부 누락 · 10 cm 간격 확인 대기" if self.distance_bound
                           else "손끝 거리 10 cm 미만")
                self.hand_hold = True
                return
            if self.zone == "STOP":
                if distance < STOP_EXIT_M:
                    self.release = None
                if distance < STOP_EXIT_M or not self._confirmed(stamp, "stop_to_slow"):
                    self.mode, self.reason = "STOP", "손끝 거리 12 cm 이상 유지 확인 중"
                    return
                self.zone, self.release = "SLOW", None
            if self.zone == "SLOW" and distance >= SLOW_EXIT_M and not self.distance_bound:
                if self._confirmed(stamp, "slow_to_run"):
                    self.zone, self.release = "RUN", None
            else:
                self.release = None
                if distance < .20 or self.distance_bound:
                    self.zone = "SLOW"
            self.mode = self.zone
            self.hand_hold = False
            if self.distance_bound:
                self.reason = "일부 손끝 깊이 누락 · 거리 하한으로 감속"
            elif self.zone == "RUN":
                self.reason = "손끝 거리 20 cm 이상"
            elif distance < .20:
                self.reason = "손끝 거리 20 cm 미만"
            else:
                self.reason = "손끝 거리 22 cm 이상 유지 확인 중"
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
                if self.hand_hold and round(stamp * 1e9) - round(self.absent_since * 1e9) < int(CLEAR_SECONDS * 1e9):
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

    def view(self, now):
        age = None if self.last is None else now - self.last
        if age is None or age > MAX_AGE:
            self._stop("UNKNOWN", "최신 비전 입력 없음")
            self.distance, self.link = None, ""
        remaining = None
        if self.absent_since is not None and self.hand_hold:
            remaining = max(0.0, CLEAR_SECONDS - (self.last - self.absent_since))
        return dict(mode=self.mode, speed={"RUN": 1.0, "SLOW": SLOW_SPEED}.get(self.mode, 0.0),
                    remaining=remaining, distance=self.distance, distance_bound=self.distance_bound,
                    link=self.link, reason=self.reason,
                    age=age, epoch=self.epoch, last_reset=self.last_reset)

