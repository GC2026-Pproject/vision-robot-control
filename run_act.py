"""Training start and geometry checks shared with the verified v6 runner."""
import math
import os
from pathlib import Path
import sys

TRAINING_START = (2039, 901, 3045, 3057, 2057, 2029)
CONTACT_TOLERANCE_M = 0.0001

class JawTableLimit(RuntimeError):
    def __init__(self, message, verified_targets):
        super().__init__(message)
        self.verified_targets = verified_targets

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def difference(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))

def verify_path(start, goals, *, model, rising, report, native=False):
    import mujoco as mj
    import numpy as np

    if model is None:
        # Load relative to the model directory for the Windows MuJoCo mesh loader.
        os.chdir(Path(sys.executable).resolve().parents[2] / "models/mujoco/omx")
        model = mj.MjModel.from_xml_path("scene.xml")
    data = mj.MjData(model)
    joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1", "gripper_joint_2"]
    meshes = []
    for geom in range(model.ngeom):
        mesh = model.geom_dataid[geom]
        body = model.body(model.geom_bodyid[geom]).name
        if model.geom_group[geom] == 3 and mesh >= 0 and body in {f"link{i}" for i in range(2, 8)}:
            offset = model.mesh_vertadr[mesh]
            meshes.append((geom, body, model.mesh_vert[offset:offset + model.mesh_vertnum[mesh]]))
    require({"link6","link7"} <= {body for _, body, _ in meshes}, "Missing gripper collision geometry")
    previous = initial = None
    segments = zip([start] + goals[:-1], goals, strict=True)
    clearance = 0.0 if native else (0.001 if rising else 0.008)
    for target_no, (a, b) in enumerate(segments, start=1):
        samples = 1 if a == b else max(2 if native else 16, math.ceil(difference(a, b) / 3) + 1)
        for t in np.linspace(0, 1, samples):
            q = ((1 - t) * np.array(a) + t * np.array(b) - 2048) * (math.tau / 4096)
            for name, angle in zip(joints, [*q, -q[-1]], strict=True):
                data.joint(name).qpos[0] = angle
            mj.mj_forward(model, data)
            jaw = []
            for geom, body, vertices in meshes:
                z = float((vertices @ data.geom_xmat[geom].reshape(3, 3)[2]).min() + data.geom_xpos[geom, 2])
                is_jaw = body in ("link6", "link7")
                # For native trajectories, use the same contact tolerance for jaw-to-table mesh heights.
                if native and is_jaw:
                    limit = -CONTACT_TOLERANCE_M
                    passes = z >= limit
                else:
                    limit = clearance
                    passes = z > limit
                if not passes:
                    point = "경로 시작점" if target_no == 1 and t == 0 else f"목표 {target_no}/{len(goals)} 구간 {t:.0%}"
                    message = (f"{body} too close to modeled table · {point} · "
                               f"계산 높이 {z*1000:+.3f} mm, 기준 {limit*1000:+.3f} mm")
                    if native and is_jaw:
                        raise JawTableLimit(message, target_no - 1)
                    raise RuntimeError(message)
                if is_jaw:
                    jaw.append(z)
            h = min(jaw)
            if initial is None:
                initial = h
            if rising:
                require(previous is None or h >= previous - 0.0002, "First segment is not an upward motion")
                require(h >= initial - 0.0002, "Predicted descent in lift")
            for contact in data.contact:
                if not math.isfinite(contact.dist):
                    raise RuntimeError("충돌 거리 계산 실패")
                if contact.dist < -CONTACT_TOLERANCE_M:
                    labels = []
                    for geom_id in (contact.geom1, contact.geom2):
                        geom = model.geom(int(geom_id))
                        labels.append(geom.name or model.body(model.geom_bodyid[geom_id]).name)
                    raise RuntimeError(
                        f"Predicted robot collision · {labels[0]} ↔ {labels[1]} · "
                        f"목표 {target_no}/{len(goals)} 구간 {t:.0%} · "
                        f"모델 겹침 {-1000 * contact.dist:.3f} mm"
                    )
            previous = h
    if rising:
        require(previous > initial + 0.001, "No upward motion in first segment")
    if report:
        print(f"Predicted gripper rise: {(previous-initial)*1000:.1f} mm", flush=True)
