"""ROS side of the local JSON pipe. Only the official driver owns the USB port."""

import json
import math
import select
import sys
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from dynamixel_interfaces.msg import DynamixelState
from dynamixel_interfaces.srv import GetDataFromDxl
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]
IDS = list(range(11, 17))
UNIT = math.tau / 4096


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def ticks(names, values):
    return [round(values[names.index(name)] / UNIT + 2048) for name in NAMES]


class Follower(Node):
    def __init__(self):
        super().__init__("omx_remote_act")
        self.latest = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for key, kind, topic in (
            ("actual", JointState, "/joint_states"),
            (
                "held",
                JointTrajectoryControllerState,
                "/arm_controller/controller_state",
            ),
            ("dxl", DynamixelState, "/dynamixel_hardware_interface/dxl_state"),
        ):
            self.create_subscription(
                kind, topic, lambda msg, k=key: self.latest.update({k: msg}), qos
            )
        self.read = self.create_client(
            GetDataFromDxl, "/dynamixel_hardware_interface/get_dxl_data"
        )
        self.action = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.limits = []
        self.client_pipe = select.poll()
        self.client_pipe.register(sys.stdin.fileno(), select.POLLHUP | select.POLLERR)

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        require(future.done(), "ROS request timed out")
        return future.result()

    def register(self, mid, name):
        req = GetDataFromDxl.Request(id=mid, item_name=name, timeout_sec=0.5)
        reply = self.wait(self.read.call_async(req), 1.5)
        require(reply.result, f"Cannot read ID {mid} {name}")
        return reply.item_data

    def snapshot(self, timeout=1.5, after=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            now = self.get_clock().now().nanoseconds / 1e9
            if len(self.latest) != 3 or any(
                not -0.02
                <= now - (m.header.stamp.sec + m.header.stamp.nanosec / 1e9)
                <= 0.18
                for m in self.latest.values()
            ):
                continue
            state, ctrl, dxl = (self.latest[k] for k in ("actual", "held", "dxl"))
            if after is not None and any(
                m.header.stamp.sec + m.header.stamp.nanosec / 1e9 < after
                for m in (state, ctrl)
            ):
                continue
            require(
                dxl.comm_state == 0
                and sorted(dxl.id) == IDS
                and len(dxl.dxl_hw_state) == 6
                and not any(dxl.dxl_hw_state),
                "Follower reports a communication or hardware fault",
            )
            actual = ticks(list(state.name), state.position)
            held = ticks(list(ctrl.joint_names), ctrl.reference.positions)
            return {
                "ticks": actual,
                "held": held,
                "stamp": state.header.stamp.sec + state.header.stamp.nanosec / 1e9,
            }
        raise RuntimeError("Missing fresh joint, controller or DYNAMIXEL feedback")

    def torque(self):
        # Read the servo register. In image 5.1.4 the published torque_state
        # array may be false even after activation.
        for mid in IDS:
            require(self.register(mid, "Torque Enable") == 1, f"Torque off on ID {mid}")

    def fresh_state(self):
        return self.snapshot(after=self.get_clock().now().nanoseconds / 1e9)

    def setup(self):
        require(
            self.action.wait_for_server(timeout_sec=35)
            and self.read.wait_for_service(timeout_sec=10),
            "Follower action or DYNAMIXEL service unavailable; inspect driver logs",
        )
        self.limits = [
            [
                self.register(i, "Min Position Limit"),
                self.register(i, "Max Position Limit"),
            ]
            for i in IDS
        ]
        require(all(0 <= lo < hi < 4096 for lo, hi in self.limits),
                "Invalid motor position limit registers")
        self.torque()
        return {"limits": self.limits, **self.snapshot(5)}

    def move(self, request):
        actions, interval = request["actions"], request["interval"]
        require(actions and math.isfinite(interval) and interval > 0, "Invalid trajectory")
        self.torque()
        self.fresh_state()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = NAMES
        for index, row in enumerate(actions, 1):
            require(len(row) == len(IDS), "Expected six joint angles")
            for mid, angle, (lo, hi) in zip(IDS, row, self.limits, strict=True):
                require(math.isfinite(angle) and (lo - 2048) * UNIT <= angle <= (hi - 2048) * UNIT,
                        f"ID {mid} target {angle} rad outside motor range [{lo}, {hi}] ticks")
            point = JointTrajectoryPoint(positions=row)
            point.time_from_start = Duration(nanoseconds=round(index * interval * 1e9)).to_msg()
            goal.trajectory.points.append(point)
        # Omit tolerance overrides so the installed ROS controller applies its own settings.
        require(not self.client_pipe.poll(0), "Local command connection closed")
        handle = self.wait(self.action.send_goal_async(goal), 2.0)
        require(handle.accepted, "Controller rejected trajectory")
        try:
            future = handle.get_result_async()
            deadline = time.monotonic() + len(actions) * interval + 7
            while not future.done():
                require(not self.client_pipe.poll(0), "Local command connection closed")
                self.snapshot(timeout=0.4)
                require(time.monotonic() < deadline, "Controller result timed out")
            result = future.result()
            require(result.status == 4 and result.result.error_code == 0,
                    f"Controller stopped: status={result.status}, {result.result.error_string}")
            return self.fresh_state()
        except BaseException:
            if handle.status not in (4, 5, 6):
                self.wait(handle.cancel_goal_async(), 1.5)
            raise


def main():
    rclpy.init()
    node = Follower()
    try:
        print("OMX " + json.dumps(node.setup()), flush=True)
        for line in sys.stdin:
            request = json.loads(line)
            if request["op"] == "state":
                result = node.fresh_state()
            elif request["op"] == "move":
                result = node.move(request)
            else:
                raise ValueError("Unknown ROS operation")
            print("OMX " + json.dumps(result), flush=True)
    except RuntimeError as exc:
        print("OMX " + json.dumps({"error": str(exc)}), flush=True)
        raise SystemExit(1) from None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
