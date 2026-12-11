"""Metric RGB-D projection and hand-to-link geometry."""

import json
import math
from pathlib import Path

import cv2
import numpy as np


# Joint 1 X origin in ROBOTIS's OMX-F URDF, in metres.
OMX_BASE_AXIS_X_M = -0.01125


def load_extrinsic(path):
    matrix = np.asarray(json.loads(Path(path).read_text(encoding="utf-8"))["T_base_cam"],
                        dtype=np.float64)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1])):
        raise ValueError("T_base_cam must be a finite 4x4 rigid transform")
    rotation = matrix[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5)):
        raise ValueError("T_base_cam must have a proper rotation")
    return matrix


def invert_se3(matrix):
    inverse = np.eye(4)
    inverse[:3, :3] = matrix[:3, :3].T
    inverse[:3, 3] = -inverse[:3, :3] @ matrix[:3, 3]
    return inverse


def transform_points(matrix, points):
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


def backproject_pixels(pixels, depth_m, intrinsics):
    homogeneous = np.column_stack((pixels, np.ones(len(pixels))))
    return (homogeneous @ np.linalg.inv(intrinsics).T) * depth_m[:, None]


class RGBDAlignment:
    def __init__(self, calibration):
        self.size = tuple(calibration["size"])
        if self.size != (640, 480):
            raise ValueError("Calibration must match the Astra 640x480 streams")
        self.intrinsics = np.asarray(calibration["rgb_K"], dtype=np.float64)
        self.depth_rays = np.asarray(calibration["depth_pixel_to_ray"], dtype=np.float64)
        self.color_from_depth = np.asarray(calibration["T_rgb_depth_m"], dtype=np.float64)
        distortion = np.asarray(calibration["rgb_distortion"], dtype=np.float64)
        self.maps = cv2.initUndistortRectifyMap(
            self.intrinsics, distortion, None, self.intrinsics, self.size, cv2.CV_16SC2
        )
        u, v = np.meshgrid(np.arange(self.size[0]), np.arange(self.size[1]))
        pixels = np.column_stack((u.ravel(), v.ravel(), np.ones(u.size)))
        rotation = self.color_from_depth[:3, :3]
        rotated_rays = (pixels @ self.depth_rays.T) @ rotation.T
        # A calibrated RGB camera's last intrinsic row is [0, 0, 1].
        # Cache the two image numerators and camera Z direction for each depth pixel.
        self.rays = np.ascontiguousarray((rotated_rays @ self.intrinsics.T).T)
        self.u_ray, self.v_ray, self.z_ray = self.rays
        self.u_shift, self.v_shift, self.z_shift = self.intrinsics @ self.color_from_depth[:3, 3]

        self.roi_rays = self.rays.reshape(3, self.size[1], self.size[0]).astype(np.float32)
        self.depth_to_image = self.intrinsics @ rotation @ self.depth_rays
        self.pixel_shift = np.array([self.u_shift, self.v_shift, self.z_shift])

    def align_hands(self, depth, detections):
        """Inverse-project each padded RGB box at the near/far depth planes, then z-buffer only that crop."""
        width, height = self.size
        output = np.zeros((height, width), np.uint16)
        near = np.min(depth, where=depth > 0, initial=65535)
        far = depth.max()
        if far == 0:
            return output
        inverse = []
        for mm in (near, far):
            h = self.depth_to_image.copy()
            h[:, 2] += self.pixel_shift * (1000. / float(mm))
            inverse.append(np.linalg.inv(h))
        for pixels in detections:
            if not np.isfinite(pixels).all():
                continue
            x0, y0 = np.maximum(np.floor(pixels.min(axis=0)).astype(int) - 24, 0)
            x1, y1 = np.minimum(np.ceil(pixels.max(axis=0)).astype(int) + 25, self.size)
            if x1 <= x0 or y1 <= y0:
                continue
            corners = np.array([[x,y,1.] for x in (x0-1,x1) for y in (y0-1,y1)])
            projected = np.concatenate([corners @ matrix.T for matrix in inverse])
            if np.all(projected[:, 2] > 0):
                uv = projected[:, :2] / projected[:, 2:]
                lo = np.maximum(np.floor(uv.min(axis=0)).astype(int) - 1, 0)
                hi = np.minimum(np.ceil(uv.max(axis=0)).astype(int) + 2, self.size)
                if np.any(lo >= hi):
                    continue
                crop = np.s_[lo[1]:hi[1], lo[0]:hi[0]]
            else:
                crop = np.s_[:,:]
            metres = depth[crop].astype(np.float32) * np.float32(.001)
            u, v, z = self.roi_rays[:, crop[0], crop[1]] * metres + self.pixel_shift.astype(np.float32)[:,None,None]
            valid = (metres > 0) & (z > .001)
            denominator = np.where(valid, z, np.float32(1))
            uvz = np.stack((u / denominator, v / denominator, 1000*z))
            rounded = np.rint(uvz)
            # At a half-pixel or half-mm tie, float32 rounding can move a foreground
            # pixel into a hole. Resolve just those samples against the calibration precision.
            ties = valid & (np.abs(np.abs(uvz - rounded) - .5) < .001).any(axis=0)
            if ties.any():
                rays = self.rays.reshape(3, height, width)[:, crop[0], crop[1]][:, ties]
                exact = rays * (depth[crop][ties] * .001) + self.pixel_shift[:, None]
                rounded[:, ties] = np.rint([exact[0]/exact[2], exact[1]/exact[2], 1000*exact[2]])
            u, v, z_mm = rounded
            valid &= (u >= x0) & (u < x1) & (v >= y0) & (v < y1)
            patch = np.full((y1-y0, x1-x0), 65536, np.int32)
            np.minimum.at(patch, (v[valid].astype(int)-y0, u[valid].astype(int)-x0),
                          np.clip(z_mm[valid], 1, 65535).astype(np.int32))
            patch[patch == 65536] = 0
            output[y0:y1, x0:x1] = patch
        return output

    def apply(self, color, depth_mm):
        return self.rectify_color(color), self.align_depth(depth_mm)

    def rectify_color(self, color):
        return cv2.remap(color, *self.maps, cv2.INTER_LINEAR)

    def align_depth(self, depth_mm):
        flat = depth_mm.ravel()
        metres = flat * 0.001
        z = self.z_ray * metres + self.z_shift
        valid = (flat > 0) & (z > 0.001)
        denominator = np.where(valid, z, 1.0)
        u = np.rint((self.u_ray * metres + self.u_shift) / denominator)
        v = np.rint((self.v_ray * metres + self.v_shift) / denominator)
        width, height = self.size
        inside = valid & (u >= 0) & (u < width) & (v >= 0) & (v < height)
        z_mm = np.clip(np.rint(1000 * z[inside]), 1, 65535)
        ix = v[inside].astype(np.intp) * width + u[inside].astype(np.intp)
        depth = np.full(width * height, 65536, dtype=np.int32)
        np.minimum.at(depth, ix, z_mm.astype(np.int32))
        depth[depth == 65536] = 0
        return depth.reshape(height, width).astype(np.uint16)


def partial_arm_capsules(yaw, pitch):
    """Approximate the column and upper arm using the robot's first two joints."""
    shoulder = np.array([OMX_BASE_AXIS_X_M, 0, 0.0975])
    reach = 0.0415 * math.cos(pitch) + 0.11315 * math.sin(pitch)
    height = 0.11315 * math.cos(pitch) - 0.0415 * math.sin(pitch)
    elbow = shoulder + [reach * math.cos(yaw), reach * math.sin(yaw), height]
    return (
        ("base_column", np.zeros(3), shoulder, 0.035),
        ("upper_arm", shoulder, elbow, 0.024),
    )


def nearest_capsule(points_m, capsules):
    """Return distance, hand point index, capsule name and closest surface point."""
    if len(points_m) == 0:
        return float("inf"), None, None, None
    best = (float("inf"), None, None, None)
    for name, start, end, radius_m in capsules:
        start, end = np.asarray(start), np.asarray(end)
        segment = end - start
        length_squared = segment @ segment
        fraction = np.zeros(len(points_m))
        if length_squared > 0:
            fraction = np.clip((points_m - start) @ segment / length_squared, 0, 1)
        axes = start + fraction[:, None] * segment
        offsets = points_m - axes
        lengths = np.linalg.norm(offsets, axis=1)
        distances = np.maximum(lengths - radius_m, 0)
        index = int(np.argmin(distances))
        if distances[index] < best[0]:
            surface = axes[index]
            if lengths[index] > 0:
                surface = surface + offsets[index] * min(1, radius_m / lengths[index])
            best = float(distances[index]), index, name, surface
    return best
