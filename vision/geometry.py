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
        self.rotated_rays = (pixels @ self.depth_rays.T) @ rotation.T

    def apply(self, color, depth_mm):
        color = cv2.remap(color, *self.maps, cv2.INTER_LINEAR)
        flat = depth_mm.ravel()
        valid = flat > 0
        points = self.rotated_rays[valid] * flat[valid, None] * 0.001
        points += self.color_from_depth[:3, 3]
        points = points[points[:, 2] > 0.001]
        projected = points @ self.intrinsics.T
        uv = np.rint(projected[:, :2] / projected[:, 2, None]).astype(int)
        width, height = self.size
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height)
        z_mm = np.clip(np.rint(1000 * points[inside, 2]), 1, 65535)
        ix = uv[inside, 1] * width + uv[inside, 0]
        depth = np.full(width * height, 65536, dtype=np.int32)
        np.minimum.at(depth, ix, z_mm.astype(np.int32))
        depth[depth == 65536] = 0
        return color, depth.reshape(height, width).astype(np.uint16)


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
