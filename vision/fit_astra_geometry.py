"""Fit a candidate RGB-D transform to captured metric board planes."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def make_observations(views, square_mm):
    observations = []
    for view in views:
        pixels = np.asarray(view["pixels"])
        ids = np.asarray(view["ids"], dtype=int)
        # The 8-by-6 ChArUco board has seven interior corners across.
        grid = np.column_stack((ids % 7, ids // 7)) * square_mm / 1000
        a, b = np.triu_indices(len(ids), 1)
        separation = np.linalg.norm(grid[a] - grid[b], axis=1)
        keep = separation >= 2 * square_mm / 1000
        if not keep.any():
            raise ValueError("A saved view does not span enough board corners")
        plane = view["depth_plane"]
        observations.append((pixels, a[keep], b[keep], separation[keep],
                             np.asarray(plane["normal"]), plane["offset_m"]))
    return observations


def spacing_errors(parameters, observations, indices):
    r = Rotation.from_rotvec(parameters[:3]).as_matrix()
    t = parameters[3:6]
    focal = parameters[6:8]
    radial = parameters[8]
    principal = parameters[9:11]
    errors = []
    for i in indices:
        pixels, a, b, spacing, normal, offset = observations[i]
        normal = r @ normal
        offset += normal @ t
        distorted = (pixels - principal) / focal
        xy = distorted.copy()
        for _ in range(6):
            xy = distorted / (1 + radial * np.sum(xy**2, axis=1)[:, None])
        rays = np.column_stack((xy, np.ones(len(xy))))
        # Keep nearly parallel trial rays finite during fitting.
        xyz = rays * (offset / np.minimum(rays @ normal, -0.1))[:, None]
        errors.append(1000 * (np.linalg.norm(xyz[a] - xyz[b], axis=1) - spacing))
    return errors


def fit(data):
    obs = make_observations(data["views"], data["square_mm"])
    if len(obs) < 12 or data["size"] != [640, 480]:
        raise ValueError("Expected at least 12 views at 640x480")
    train = [i for i in range(len(obs)) if i % 4 != 3]
    validate = [i for i in range(len(obs)) if i % 4 == 3]

    def residuals(parameters):
        errors = spacing_errors(parameters, obs, train)
        return np.concatenate([view / np.sqrt(view.size) for view in errors])

    # Use a near-parallel stereo geometry and centered optics as initial estimates.
    initial = [0., 0., 0., -.03, 0., 0., 580., 580., 0., 319.5, 239.5]
    lower = [-.38]*3 + [-.10]*3 + [440., 440., -.35, 300., 220.]
    upper = [.38]*3 + [.10]*3 + [780., 780., .35, 340., 260.]
    result = least_squares(residuals, initial, bounds=(lower, upper), loss="cauchy",
                           f_scale=.45, x_scale="jac", max_nfev=150)
    if not result.success:
        raise ValueError("Metric board-plane optimization did not converge")
    p = result.x
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_rotvec(p[:3]).as_matrix()
    transform[:3, 3] = p[3:6]
    metrics = spacing_errors(p, obs, validate)
    return {
        "method": "board_plane_metric_fit_candidate",
        "size": data["size"],
        "rgb_K": [[p[6], 0., p[9]], [0., p[7], p[10]], [0., 0., 1.]],
        "rgb_distortion": [p[8], 0., 0., 0., 0.],
        "depth_pixel_to_ray": data["depth_pixel_to_ray"],
        "T_rgb_depth_m": transform.tolist(),
        "train_views": len(train),
        "validation_views": len(validate),
        "validation_board_spacing_median_mm": [float(np.median(abs(e))) for e in metrics],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", type=Path, default=Path("output/astra_alignment"))
    args = parser.parse_args()
    data = json.loads((args.dir / "astra_board_views.json").read_text(encoding="utf-8"))
    result = fit(data)
    path = args.dir / "astra_rgbd_candidate.json"
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(path)
    print("Held-out median board spacing errors (mm):",
          np.round(result["validation_board_spacing_median_mm"], 2))


if __name__ == "__main__":
    main()
