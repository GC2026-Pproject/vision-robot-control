"""Access control and the MuJoCo trajectory used by the tabletop demo."""
import math

import mujoco
import numpy as np

from prepare_models import ASSETS, SCENE

RELEASE_SECONDS = 0.60
LEG_SECONDS = 3.0
POSE_A = np.array([-0.65, 0.0, 0.0, 0.0, 0.0])
POSE_B = np.array([ 0.65, 0.0, 0.0, 0.0, 0.0])


class AccessPolicy:
    def __init__(self, *, stop, warning, release):
        self.stop, self.warning, self.release = stop, warning, release
        self.stopped = True
        self.clear_since = None

    def update(self, distance, now):
        missing = distance is None or not math.isfinite(distance)
        if missing or distance <= self.stop:
            self.stopped = True
            self.clear_since = None
            return ("UNKNOWN" if missing else "STOP"), 0.0
        if self.stopped:
            if distance < self.release:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = now
            if self.clear_since is None or now - self.clear_since < RELEASE_SECONDS:
                return "HOLD", 0.0
            self.stopped = False
        scale = min(1.0, (distance - self.stop) / (self.warning - self.stop))
        return ("NORMAL" if scale == 1.0 else "SLOW"), scale


class RoundTrip:
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.phase = 0.0
        self.motors = [model.actuator(f"joint{i}").id for i in range(1, 6)]
        for i, angle in enumerate(POSE_A, start=1):
            data.joint(f"joint{i}").qpos[0] = angle
        data.ctrl[self.motors] = POSE_A
        mujoco.mj_forward(model, data)

    def step(self, speed_scale):
        dt = self.model.opt.timestep
        self.phase = (self.phase + math.pi / LEG_SECONDS * speed_scale * dt) % math.tau
        blend = (1.0 - math.cos(self.phase)) / 2.0
        self.data.ctrl[self.motors] = POSE_A + blend * (POSE_B - POSE_A)
        # Keep physics running even while holding the target.
        mujoco.mj_step(self.model, self.data)


def load_model():
    # Pass model bytes through MuJoCo's virtual filesystem to support Korean Windows paths.
    files = [SCENE.with_name("omx.xml"), *(ASSETS / "meshes/omx_f").glob("*.stl")]
    return mujoco.MjModel.from_xml_string(SCENE.read_text(encoding="utf-8"),
                                          assets={p.name: p.read_bytes() for p in files})
