"""Local Docker follower launch helpers shared with v6."""
import fcntl
import json
from pathlib import Path
import shutil
import signal
import subprocess
import termios
import time
from contextlib import contextmanager
from dynamixel_sdk import PacketHandler, PortHandler
from live_act import message
from run_act import difference, require
import math

ROOT = Path(__file__).resolve().parent

BASE_IMAGE = "robotis/open-manipulator:5.1.4"

IMAGE = "omx-follower-local:5.1.4-regread1"

NAME = "omx-follower-remote-act"

LABEL = "omx.remote-act.follower"

SETUP = "source /root/ros2_ws/install/setup.bash && exec "

UNIT = math.tau / 4096

DATASET_FPS = 20

def docker_cli():
    require(
        shutil.which("docker"),
        "Install Docker on the robot laptop: sudo apt update && sudo apt install -y docker.io",
    )
    cmd = ["docker", "--host", "unix:///var/run/docker.sock"]
    if subprocess.run(
        cmd + ["info"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    ).returncode:
        subprocess.run(["sudo", "-v"], check=True)
        cmd = ["sudo", "-n", *cmd]
        subprocess.run(cmd + ["info"], check=True, stdout=subprocess.DEVNULL)
    return cmd

def pose_ok(pose, limits, *, measured=False):
    require(len(pose) == len(limits) == 6, "Expected six joints")
    bad = [
        f"ID {i}={v} [{lo},{hi}]"
        for i, (v, (lo, hi)) in enumerate(zip(pose, limits), 11)
        if not (0 <= v < 4096 and (lo - 1 if measured and i == 12 else lo) <= v <= hi)
    ]
    require(not bad, "Outside motor limits: " + ", ".join(bad))

def before_launch(port_name):
    # The official driver may energize on activation, even with init_position false.
    # This is the only pre-launch serial access. Release USB before ROS starts.
    port = PortHandler(str(port_name))
    require(port.openPort(), "Cannot open follower for read-only preflight")
    packet = PacketHandler(2.0)
    try:
        require(port.setBaudRate(1_000_000), "Cannot set serial rate")
        fcntl.ioctl(port.ser.fileno(), termios.TIOCEXCL)

        def read(i, addr, size):
            v, status, fault = getattr(packet, f"read{size}ByteTxRx")(port, i, addr)
            require(
                (status, fault) == (0, 0), f"ID {i} register {addr}: {status}, {fault}"
            )
            return v

        ids = range(11, 17)
        bounds = []
        for i in ids:
            require(
                packet.ping(port, i) == (1060 if i <= 13 else 1200, 0, 0),
                f"Unexpected motor ID {i}",
            )
            require(read(i, 70, 1) == 0, f"Hardware fault on ID {i}")
            require(
                read(i, 10, 1) == 4 and read(i, 11, 1) == (4, 3, 3, 3, 3, 5)[i - 11],
                f"Unexpected motor mode ID {i}",
            )
            bounds.append((read(i, 52, 4), read(i, 48, 4)))
        pose = [read(i, 132, 4) for i in ids]
        pose_ok(pose, bounds)
        for _ in range(4):
            time.sleep(0.1)
            fresh = [read(i, 132, 4) for i in ids]
            pose_ok(fresh, bounds)
            require(
                difference(pose, fresh) <= 2, "Pose is not stable for driver activation"
            )
    finally:
        port.closePort()

def driver(docker, port, *, stop, activation_check=None, reuse_only=False):
    listing = subprocess.check_output(
        docker
        + ["ps", "-a", "--filter", "name=^/" + NAME + "$", "--format", "{{.Names}}"],
        text=True,
    ).splitlines()
    if NAME in listing:
        cfg = json.loads(
            subprocess.check_output(docker + ["inspect", NAME], text=True)
        )[0]
        require(
            cfg["Config"]["Labels"].get(LABEL) == "1"
            and cfg["Config"]["Image"] in (BASE_IMAGE, IMAGE)
            and cfg["HostConfig"]["NetworkMode"] == "none",
            "Container name is already in use by another configuration",
        )
        if stop:
            subprocess.run(docker + ["stop", "-t", "8", NAME], check=True)
            return
        require(
            cfg["Config"]["Image"] == IMAGE,
            "Previous follower driver is running. Support the arm, run this program "
            "with --stop, then start it again to load the register-read fix.",
        )
        require(cfg["State"]["Running"], "Follower container is not running")
        require(
            cfg["HostConfig"]["Devices"][0]["PathOnHost"]
            == str(port.resolve(strict=True)),
            "Follower USB path changed; stop the old driver with the arm supported",
        )
        return
    if stop:
        print("Follower driver is already stopped.")
        return
    require(not reuse_only, "Monitor mode requires a running follower driver")
    if subprocess.run(
        docker + ["image", "inspect", IMAGE],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    ).returncode:
        print(
            "Building the local follower driver with the register-read fix.", flush=True
        )
        subprocess.run(
            docker
            + [
                "build",
                "--network",
                "none",
                "-t",
                IMAGE,
                str(ROOT / "follower-driver"),
            ],
            check=True,
        )
    resolved = port.resolve(strict=True)
    before_launch(port)
    if activation_check is not None:
        require(activation_check(), "Vision is not clear for driver activation")
    subprocess.run(
        docker
        + [
            "run",
            "-d",
            "--rm",
            "--init",
            "--name",
            NAME,
            "--label",
            LABEL + "=1",
            "--network",
            "none",
            "--device",
            str(resolved) + ":/dev/ttyACM0",
            "-e",
            "RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
            "-e",
            "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
            "--entrypoint",
            "/bin/bash",
            IMAGE,
            "-c",
            SETUP + "ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py "
            "port_name:=/dev/ttyACM0 init_position:=false",
        ],
        check=True,
    )
    print("Follower-only ROS launch started.", flush=True)

@contextmanager
def pipe(cmd):
    proc = subprocess.Popen(
        cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf-8"
    )
    try:
        yield proc
    finally:
        try:
            proc.stdin.close()
        except BrokenPipeError:
            pass
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        proc.stdout.close()

def first_message(proc, timeout, peer="GPU worker"):
    def expired(*args):
        raise TimeoutError(f"Timed out waiting for {peer} startup")

    old = signal.signal(signal.SIGALRM, expired)
    signal.alarm(timeout)
    try:
        return message(proc.stdout, peer=peer)
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old)

if __name__ == "__main__":
    from supervised_act import main
    main()
