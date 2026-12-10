"""Exercise the distributed bridge with the installed JTC and six GenericSystem joints, no USB."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import signal
import subprocess
import threading
import time
import unittest

try:
    import rclpy
except ImportError:
    raise unittest.SkipTest("Requires the follower ROS image")
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_msgs.msg import Header
from dynamixel_interfaces.msg import DynamixelState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ROOT = Path(__file__).resolve().parent
CONFIG = "/root/ros2_ws/src/open_manipulator/open_manipulator_bringup/config/omx_f_follower_ai/hardware_controller_manager.yaml"


def description(names):
    joints, interfaces = [], []
    parent = "base"
    for name in names:
        child = name + "_link"
        joints.append(f'<link name="{child}"/><joint name="{name}" type="revolute">'
                      f'<parent link="{parent}"/><child link="{child}"/>'
                      '<axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="2" effort="1"/></joint>')
        interfaces.append(f'<joint name="{name}"><command_interface name="position"/>'
                          '<state_interface name="position"/><state_interface name="velocity"/></joint>')
        parent = child
    return ('<robot name="test"><link name="base"/>' + ''.join(joints)
            + '<ros2_control name="offline" type="system"><hardware><plugin>mock_components/GenericSystem'
            + '</plugin></hardware>' + ''.join(interfaces) + '</ros2_control></robot>')


class NativeControllerTest(unittest.TestCase):
    def test_native_pause_and_resume_on_same_action(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        source = (ROOT/"ros_follower_bridge.py").read_text().partition('if __name__ == "__main__":')[0]
        scope = dict(__name__="mock_hardware_test")
        exec(source + "\n" + (ROOT/"proximity.py").read_text() + "\n" + (ROOT/"guard_bridge.py").read_text(), scope)
        node = scope["GuardedFollower"]()
        self.addCleanup(node.destroy_node)
        names = scope["NAMES"]
        helper = Node("offline_omx_model")
        self.addCleanup(helper.destroy_node)
        model_pub = helper.create_publisher(String, "/robot_description",
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        model_pub.publish(String(data=description(names)))
        motors = helper.create_publisher(DynamixelState, "/dynamixel_hardware_interface/dxl_state", 1)
        def publish_motors():
            motors.publish(DynamixelState(header=Header(stamp=helper.get_clock().now().to_msg()),
                                          id=list(range(11,17)), dxl_hw_state=[0]*6))
        helper.create_timer(.02, publish_motors)
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        executor.add_node(helper)
        thread = threading.Thread(target=executor.spin)
        thread.start()
        def stop_executor():
            executor.shutdown()
            thread.join(3)
        self.addCleanup(stop_executor)
        proc = subprocess.Popen(["/opt/ros/jazzy/lib/controller_manager/ros2_control_node",
                                 "--ros-args","--params-file",CONFIG], stdout=subprocess.DEVNULL)
        def close_manager():
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        self.addCleanup(close_manager)
        for controller in ("joint_state_broadcaster", "arm_controller"):
            subprocess.run(["/opt/ros/jazzy/lib/controller_manager/spawner",controller,
                            "--param-file",CONFIG,"--controller-manager-timeout","12"],check=True,timeout=20)
        self.assertTrue(node.action.wait_for_server(timeout_sec=4))
        node.snapshot(timeout=3)
        gate = dict(mode="RUN", speed=1., epoch=0, reason="ok")
        node.gate_state = lambda: dict(gate)
        node.torque = lambda: None
        node.limits = [(0,4095)]*6
        with redirect_stdout(io.StringIO()):
            node.play(dict(phase="시작 자세", interval=.05, actions=[[n*.004]*6 for n in range(1,12)]))
            self.assertEqual(node.cursor,11)
            # A hand enters the gripper slowdown zone between waypoint groups.
            def gripper_frame(clearance):
                now = time.monotonic()
                node.gate.observation(now, "hand", dict(gripper=clearance,
                    gripper_link="집게 오른쪽", measured=clearance+.016), "", now)
                return node.gate.view(now)
            original_gate = node.gate_state
            seen_slow = []
            def at_boundary():
                if node.phase == "접근 시험" and node.cursor >= 4 and not node.active:
                    gate.update(gripper_frame(.035))
                if gate["speed"] == .25:
                    seen_slow.append((node.cursor, node.latest["held"].speed_scaling_factor))
                return dict(gate)
            node.gate_state = at_boundary
            start_at = time.monotonic()
            for phase, offset in (("접근 시험",0), ("다음 묶음",12)):
                target = [[.045 + (offset+n)*.006]*6 for n in range(1,13)]
                node.play(dict(phase=phase,interval=.05,actions=target))
                measured = node.fresh_state()["ticks"][0]
                self.assertAlmostEqual(measured,2048+target[-1][0]/scope["UNIT"],delta=2)
                self.assertEqual(node.cursor,12)
            self.assertTrue(any(i>=4 and f==.25 for i,f in seen_slow))
            boundary_time = time.monotonic() - start_at
            node.gate_state = original_gate
            gate.update(mode="RUN", speed=1., reason="ok")
            node.phase, node.total, node.cursor = "ACT", 1, 0
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = names
            goal.trajectory.points = [JointTrajectoryPoint(positions=[.22 + i*.0325]*6,
                                                          time_from_start=Duration(nanosec=i*200_000_000))
                                      for i in range(1,5)]
            handle = node.wait(node.action.send_goal_async(goal),1)
            self.assertTrue(handle.accepted)
            observed = []
            original = node.sample
            start = time.monotonic()
            def sample():
                data = original()
                elapsed = time.monotonic() - start
                clearance = .25 if elapsed < .15 or elapsed > 4.1 else (.035 if elapsed < .6 else .007)
                gate.update(gripper_frame(clearance))
                observed.append((elapsed, node.latest["held"].speed_scaling_factor, data["ticks"][0]))
                return data
            node.sample = sample
            node.confirm_waypoint(handle)
        end = time.monotonic() + 1
        while handle.status != 4 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)
        self.assertEqual(handle.status,4)
        self.assertTrue(any(.25 < t < .6 and f == .25 for t, f, _ in observed))
        held = [q for t, f, q in observed if .85 < t < 4.0 and f == 0.]
        self.assertGreater(len(held), 10)
        self.assertLessEqual(max(held)-min(held),1)
        self.assertGreater(observed[-1][-1],max(held)+10)
        self.assertTrue(any(t>4.1 and f==1 for t,f,_ in observed))
        from supervised_act import home_path
        node.sample = original
        start_ticks = node.fresh_state()["ticks"]
        # Same maximum travel as the user's old 759-waypoint reset.
        target_ticks = list(start_ticks)
        target_ticks[0] -= 1423
        path = home_path(start_ticks, target_ticks, 20)
        start_time = time.monotonic()
        with redirect_stdout(io.StringIO()):
            final = node.play(dict(phase="시작 자세", interval=.05, actions=path))
        self.assertLessEqual(abs(final["ticks"][0] - target_ticks[0]),2)
        self.assertEqual(node.cursor,len(path))
        print(f"Mock home: {len(path)} goals, plan {len(path)/20:.2f}s, wall {time.monotonic()-start_time:.2f}s")
        print(f"Slow approach: two chunks, 24 targets, wall {boundary_time:.2f}s")


if __name__ == "__main__":
    unittest.main()
