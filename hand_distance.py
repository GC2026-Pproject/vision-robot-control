"""Conservative 3-D proximity using the same OMX model and measured pose as ACT."""
import itertools
import math

import mujoco as mj
import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1", "gripper_joint_2"]
LABELS = dict(zip([f"link{i}" for i in range(8)],
                  ["베이스", "베이스 회전부", "위팔", "아래팔", "손목", "집게 몸체", "집게 왼쪽", "집게 오른쪽"]))
TIP_PADDING_PX = np.array([[-6., -6.], [6., -6.], [6., 6.], [-6., 6.]])
TIP_MARGIN_M = .016
GRIPPER_LINKS = {"link5", "link6", "link7"}
GRIPPER_LABELS = {LABELS[body] for body in GRIPPER_LINKS}


class ArmEnvelope:
    def __init__(self, scene):
        self.model = mj.MjModel.from_xml_path(str(scene))
        self.data = mj.MjData(self.model)
        self.boxes = []
        for g in range(self.model.ngeom):
            mesh = self.model.geom_dataid[g]
            body = self.model.body(self.model.geom_bodyid[g]).name
            if body not in LABELS or mesh < 0 or self.model.geom_group[g] != 3:
                continue
            start = self.model.mesh_vertadr[mesh]
            verts = self.model.mesh_vert[start:start + self.model.mesh_vertnum[mesh]]
            lo, hi = verts.min(axis=0), verts.max(axis=0)
            corners = np.array(list(itertools.product(*zip(lo, hi))))
            self.boxes.append((body, g, lo, hi, corners))
        if {b[0] for b in self.boxes} != LABELS.keys():
            raise ValueError("Incomplete OMX-F collision geometry")
        self.arm_boxes = [box for box in self.boxes if box[0] != "link0"]
        self.gripper_boxes = [box for box in self.boxes if box[0] in GRIPPER_LINKS]

    def update(self, ticks):
        angles = (np.asarray(ticks) - 2048) * (math.tau / 4096)
        for name, q in zip(JOINTS, [*angles, -angles[-1]], strict=True):
            self.data.joint(name).qpos[0] = q
        mj.mj_forward(self.model, self.data)

    def project(self, base_from_cam, k, *, boxes=None):
        outlines = {}
        in_view = True
        for body, g, _, _, corners in (self.boxes if boxes is None else boxes):
            world = corners @ self.data.geom_xmat[g].reshape(3, 3).T + self.data.geom_xpos[g]
            camera = (world - base_from_cam[:3, 3]) @ base_from_cam[:3, :3]
            if (camera[:, 2] <= 0).any():
                in_view = False
                continue
            pixels = camera @ k.T
            uv = pixels[:, :2] / pixels[:, 2, None]
            if body != "link0" and not ((uv >= [0, 0]) & (uv < [640, 480])).all():
                in_view = False
            outlines[LABELS[body]] = np.rint(uv).clip(-10000, 10000).astype(np.int32)
        return in_view, outlines

    def nearest(self, points, *, margin_m=TIP_MARGIN_M, boxes=None):
        best = (math.inf, "")
        if boxes is None:
            boxes = self.boxes
        for body, g, lo, hi, _ in boxes:
            local = (points - self.data.geom_xpos[g]) @ self.data.geom_xmat[g].reshape(3, 3)
            outside = local - np.clip(local, lo, hi)
            # Allow for fingertip extent and depth/registration uncertainty.
            distance = max(0.0, float(np.linalg.norm(outside, axis=1).min()) - margin_m)
            if distance < best[0]:
                best = distance, LABELS[body]
        return best

    def hand_distance(self, hands, base_from_camera, intrinsics, *, boxes=None, margin_m=TIP_MARGIN_M):
        """Closest fingertip on either hand, including a lower bound for missing depths."""
        if boxes is None:
            boxes = self.boxes
        nearest = (math.inf, "")
        missing = []
        for hand in hands:
            pixels = np.asarray(hand.landmarks_px)
            valid = np.asarray(hand.valid_indices)
            if (pixels.shape not in ((5, 2), (10, 2)) or not np.isfinite(pixels).all()
                    or (pixels < 0).any() or (pixels >= [640, 480]).any()
                    or not len(valid) or not np.isfinite(hand.points_base_m).all()):
                raise ValueError("손끝 위치 또는 깊이 확인 대기")
            nearest = min(nearest, self.nearest(hand.points_base_m, boxes=boxes, margin_m=margin_m))
            missing.extend(pixels[np.setdiff1d(range(len(pixels)), valid)])
        if missing:
            # One cone per missing endpoint, independent of all other fingers' depths.
            inverse_k = np.linalg.inv(intrinsics)
            for pixel in missing:
                rays = np.c_[pixel + TIP_PADDING_PX, np.ones(4)] @ inverse_k.T
                planes = np.cross(rays, np.roll(rays, -1, axis=0))
                planes /= np.linalg.norm(planes, axis=1)[:, None]
                planes *= np.sign(planes @ rays.mean(axis=0))[:, None]
                if not np.isfinite(planes).all():
                    raise ValueError("손끝 투영 확인 대기")
                for body, geom, _, _, corners in boxes:
                    world = corners @ self.data.geom_xmat[geom].reshape(3, 3).T + self.data.geom_xpos[geom]
                    camera = (world - base_from_camera[:3, 3]) @ base_from_camera[:3, :3]
                    # A plane separating the entire link from the tip cone bounds all depths.
                    gap = (-np.max(camera @ planes.T, axis=0)).max()
                    nearest = min(nearest, (max(0., float(gap) - margin_m), LABELS[body]))
        if not math.isfinite(nearest[0]):
            raise ValueError("손끝 위치 확인 대기")
        return (*nearest, bool(missing))

    def gripper_distance(self, hands, base_from_camera, intrinsics, *, boxes=None):
        gripper, jaw, partial = self.hand_distance(hands, base_from_camera, intrinsics,
                                                  boxes=self.gripper_boxes if boxes is None else boxes, margin_m=0.)
        return dict(gripper=max(0., gripper - TIP_MARGIN_M), gripper_link=jaw,
                    measured=None if partial else gripper), partial

