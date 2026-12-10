"""Appended to the v6 ROS bridge in the follower container; Gate is supplied by the host."""
import queue
import threading
import time

TERMINAL_STATES = (4, 5, 6)  # SUCCEEDED, CANCELED, ABORTED
RESULT_RECHECK_S = 0.75
WAYPOINT_RESULT_S = 3.0
WINDOW_POINTS = 4  # At 20 Hz, 0.20 s of trajectory time per ROS action.


class GuardedFollower(Follower):
    def __init__(self):
        super().__init__()
        self.gate = WorkspaceGate()
        self.lock = threading.Lock()
        self.requests = queue.Queue()
        self.closed = threading.Event()
        self.last_publish = 0
        self.phase = "연결 중"
        self.cursor = 0
        self.total = 0
        self.active = False
        self.speed_pub = None
        self.completed_window = False

    def receive(self):
        try:
            for line in sys.stdin:
                req = json.loads(line)
                if req.get("op") == "vision":
                    with self.lock:
                        self.gate.observation(req["stamp"], req["kind"], req.get("distance"),
                                              req.get("link", ""), time.monotonic())
                elif req.get("op") in ("play", "state"):
                    self.requests.put(req)
                else:
                    raise ValueError("Invalid message from supervisor")
        finally:
            self.closed.set()

    def gate_state(self):
        with self.lock:
            return self.gate.view(time.monotonic())

    def sample(self):
        if self.closed.is_set():
            raise RuntimeError("Supervisor disconnected")
        state = self.snapshot(timeout=0.3)
        now = time.monotonic()
        if now - self.last_publish >= 0.035:
            print("STATE " + json.dumps(dict(**state, **self.gate_state(), phase=self.phase,
                                            cursor=self.cursor, total=self.total, active=self.active,
                                            controller_speed=(self.latest["held"].speed_scaling_factor
                                                              if self.speed_pub is not None else None))), flush=True)
            self.last_publish = now
        return state

    def prepare_speed_control(self):
        if self.speed_pub is not None:
            return
        from action_msgs.msg import GoalStatusArray
        from control_msgs.msg import SpeedScalingFactor
        from rclpy.qos import DurabilityPolicy, qos_profile_action_status_default

        previous_goals = []
        def update_status(msg):
            nonlocal previous_goals
            previous_goals = msg.status_list
        status_sub = self.create_subscription(
            GoalStatusArray, "/arm_controller/follow_joint_trajectory/_action/status",
            update_status, qos_profile_action_status_default)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.speed_msg = SpeedScalingFactor
        self.speed_pub = self.create_publisher(SpeedScalingFactor, "/arm_controller/speed_scaling_input", qos)
        deadline = time.monotonic() + 5
        try:
            while not self.speed_pub.get_subscription_count() or not status_sub.get_publisher_count():
                self.sample()
                require(time.monotonic() < deadline, "팔로워 제어기의 속도 입력 또는 목표 상태 연결 대기 초과")
            # Get any retained action status before touching the global speed input.
            until = time.monotonic() + .2
            while time.monotonic() < until:
                self.sample()
            require(not any(g.status in (1, 2, 3) for g in previous_goals),
                    "이전 ROS 목표가 아직 실행·취소 중입니다. 기존 작업을 종료한 뒤 다시 시작하세요.")
        finally:
            self.destroy_subscription(status_sub)
        self.initial_scale = self.latest["held"].speed_scaling_factor
        self.speed_epoch = self.gate_state()["epoch"]
        self.publish_scale(0.0)
        while not self.scale_ready:
            self.sample()
            self.sync_scale(0.0)

    def publish_scale(self, factor):
        self.scale_stamp = self.get_clock().now().nanoseconds
        self.speed_pub.publish(self.speed_msg(factor=factor))
        self.scale_sent_at = time.monotonic()
        if globals().get("EMIT_METRICS") and factor != getattr(self, "requested_scale", None):
            print("SCALE " + json.dumps(dict(stamp=self.scale_sent_at, scale=factor, phase=self.phase,
                                             active=self.active)), flush=True)
        self.requested_scale = factor
        self.scale_ready = False

    def sync_scale(self, desired):
        feedback = self.latest["held"]
        stamp = feedback.header.stamp
        if stamp.sec * 1_000_000_000 + stamp.nanosec >= self.scale_stamp:
            matches = abs(feedback.speed_scaling_factor - self.requested_scale) < 1e-6
            if self.scale_ready and not matches:
                raise RuntimeError("다른 속도 입력이 팔로워 제어기 설정을 변경했습니다")
            self.scale_ready = matches
        if desired < self.requested_scale or (desired != self.requested_scale and self.scale_ready):
            self.publish_scale(desired)
        if not self.scale_ready and time.monotonic() - self.scale_sent_at > 0.6:
            raise RuntimeError(f"팔로워 제어기 속도 {self.requested_scale:.0%} 반영 미확인")

    def vision_speed(self, *, can_advance):
        gate = self.gate_state()
        desired = gate["speed"]
        if gate["epoch"] != self.speed_epoch:
            self.speed_epoch = gate["epoch"]
            desired = 0.0
        # Do not accelerate while idle; raise the factor only after our new goal is accepted.
        self.sync_scale(desired if can_advance else min(desired, self.requested_scale))
        return desired

    def confirm_waypoint(self, handle):
        futures = [handle.get_result_async()]
        elapsed = 0.0
        last = time.monotonic()
        terminal_since = None
        try:
            while True:
                for future in futures:
                    if future.done():
                        result = future.result()
                        if result.status in TERMINAL_STATES:
                            require(result.status == 4 and result.result.error_code == 0,
                                    f"ROS 최종 상태 {result.status}, 결과 {result.result.error_code} "
                                    f"{result.result.error_string}")
                            return
                self.sample()
                now = time.monotonic()
                # Count controller trajectory time. A hand or missing vision may pause it indefinitely.
                if self.scale_ready:
                    elapsed += (now - last) * self.requested_scale
                last = now
                if handle.status == 3:
                    self.sync_scale(0.0)
                else:
                    self.vision_speed(can_advance=True)
                if handle.status in (*TERMINAL_STATES, 3):
                    if terminal_since is None:
                        terminal_since = now
                    require(now - terminal_since < WAYPOINT_RESULT_S,
                            f"ROS 상태 {handle.status} · 동일 목표의 최종 결과 미수신")
                if len(futures) == 1 and (elapsed > RESULT_RECHECK_S or
                                         (terminal_since is not None and now - terminal_since > RESULT_RECHECK_S)):
                    futures.append(handle.get_result_async())
                require(elapsed < WAYPOINT_RESULT_S,
                        f"{self.phase} 목표 {self.cursor + 1}/{self.total} · ROS 목표 완료 시간 초과")
        finally:
            for future in futures:
                if not future.done():
                    future.cancel()

    def play(self, req):
        path = req["actions"]
        dt = req["interval"]
        require(path and 0 < dt <= 0.051, "Invalid supervised action interval")
        for row in path:
            require(len(row) == 6 and all(math.isfinite(a) and (lo-2048)*UNIT <= a <= (hi-2048)*UNIT
                                          for a, (lo, hi) in zip(row, self.limits)), "Target outside servo limits")
        self.torque()
        self.prepare_speed_control()
        self.phase, self.total, self.cursor = req["phase"], len(path), 0
        handle = None
        try:
            while self.cursor < self.total:
                self.sample()
                if not self.vision_speed(can_advance=False) or not self.scale_ready:
                    continue
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = NAMES
                window = path[self.cursor:self.cursor + WINDOW_POINTS]
                for index, row in enumerate(window, 1):
                    point = JointTrajectoryPoint(positions=row)
                    point.time_from_start = Duration(seconds=index * dt).to_msg()
                    goal.trajectory.points.append(point)
                self.completed_window = False
                handle = self.wait(self.action.send_goal_async(goal), 1.0)
                require(handle.accepted, "Controller refused waypoint")
                self.active = True
                self.confirm_waypoint(handle)
                self.active = False
                handle = None
                self.cursor += len(window)
                self.completed_window = True
        except BaseException:
            # An explicit shutdown or a fault also stops the single outstanding action.
            # Never restore nonzero scaling after an unconfirmed termination.
            self.completed_window = False
            try:
                self.publish_scale(0.0)
            finally:
                if handle is not None and handle.accepted and handle.status not in TERMINAL_STATES:
                    self.wait(handle.cancel_goal_async(), 1.0)
            raise
        finally:
            self.active = False
        self.phase = "대기"
        return self.sample()

def guarded_main():
    rclpy.init()
    node = GuardedFollower()
    threading.Thread(target=node.receive, daemon=True).start()
    try:
        print("OMX " + json.dumps(node.setup()), flush=True)
        node.phase = "대기"
        while not node.closed.is_set():
            node.sample()
            try:
                req = node.requests.get_nowait()
            except queue.Empty:
                continue
            result = node.play(req) if req["op"] == "play" else node.sample()
            print("OMX " + json.dumps(result), flush=True)
    except Exception as exc:
        print("OMX " + json.dumps({"error": str(exc)}), flush=True)
        raise
    finally:
        if node.closed.is_set() and node.completed_window and node.requested_scale != node.initial_scale:
            node.publish_scale(node.initial_scale)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    guarded_main()

