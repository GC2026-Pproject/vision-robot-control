"""Calibrate legacy Astra Pro RGB to its metric depth frame using a flat ChArUco board."""

import argparse
from contextlib import contextmanager, nullcontext
import ctypes as ct
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

from geometry import RGBDAlignment, backproject_pixels, load_extrinsic
from openni_depth import (
    DEPTH_1_MM, DEPTH_SENSOR, Frame, HEIGHT, VIDEO_MODE, VideoMode, WIDTH,
    astra_uri, check, read_depth,
)


SIZE = (WIDTH, HEIGHT)
SQUARES = (8, 6)
SQUARE_MM = 28.0
MARKER_MM = 20.0
MIN_VIEWS = 12
PANEL = 640
BOARD_DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def board_for(square_mm):
    scale = square_mm / SQUARE_MM * 0.001
    return cv2.aruco.CharucoBoard(
        SQUARES, SQUARE_MM * scale, MARKER_MM * scale, BOARD_DICTIONARY
    )


@contextmanager
def open_color():
    if os.name == "posix":
        from linux_capture import color_camera
        with color_camera() as cap:
            yield cap
        return
    # Device order for CAP_DSHOW is the DirectShow video input enumeration order.
    from pygrabber.dshow_graph import FilterGraph

    cameras = [i for i, name in enumerate(FilterGraph().get_input_devices())
               if name == "Astra Pro HD Camera"]
    if len(cameras) != 1:
        raise RuntimeError(f"Expected one Astra Pro HD Camera, found {len(cameras)}")
    cap = cv2.VideoCapture(cameras[0], cv2.CAP_DSHOW)
    try:
        if not cap.isOpened():
            raise RuntimeError("Could not open Astra color camera")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, 30)
        yield cap
    finally:
        cap.release()


@contextmanager
def open_pair():
    if os.name == "posix":
        from linux_capture import rgbd_camera
        with rgbd_camera() as pair:
            yield pair
        return
    if os.name != "nt":
        raise RuntimeError("Astra capture requires native Windows x64")
    sdk_dir = os.environ.get("ASTRA_OPENNI_DIR")
    if not sdk_dir:
        raise RuntimeError("Set ASTRA_OPENNI_DIR to the Orbbec Win64-Release/sdk/libs directory")
    dll = Path(sdk_dir).expanduser().resolve() / "OpenNI2.dll"
    if not dll.is_file():
        raise RuntimeError("OpenNI2.dll was not found in ASTRA_OPENNI_DIR")
    previous_dir = Path.cwd()
    os.chdir(dll.parent)
    try:
        with os.add_dll_directory(str(dll.parent)):
            lib = ct.CDLL(str(dll))
            lib.oniGetExtendedError.restype = ct.c_char_p
            lib.oniFrameRelease.argtypes = [ct.POINTER(Frame)]
            lib.oniCoordinateConverterDepthToWorld.argtypes = [
                ct.c_void_p, ct.c_float, ct.c_float, ct.c_float,
                ct.POINTER(ct.c_float), ct.POINTER(ct.c_float), ct.POINTER(ct.c_float),
            ]
            check(lib, "Initialize OpenNI", lib.oniInitialize(2003))
            device, stream = ct.c_void_p(), ct.c_void_p()
            try:
                check(lib, "Open Astra depth", lib.oniDeviceOpen(astra_uri(lib), ct.byref(device)))
                check(lib, "Create depth stream", lib.oniDeviceCreateStream(device, DEPTH_SENSOR, ct.byref(stream)))
                mode = VideoMode(DEPTH_1_MM, WIDTH, HEIGHT, 30)
                check(lib, "Set 640x480 depth",
                      lib.oniStreamSetProperty(stream, VIDEO_MODE, ct.byref(mode), ct.sizeof(mode)))
                # The RGB camera is unmirrored. Disable depth mirroring in this capture.
                mirror = ct.c_int(0)
                check(lib, "Disable depth mirroring",
                      lib.oniStreamSetProperty(stream, 7, ct.byref(mirror), ct.sizeof(mirror)))
                check(lib, "Start depth", lib.oniStreamStart(stream))
                read_depth(lib, stream)
                with open_color() as cap:
                    yield cap, lib, stream
            finally:
                if stream:
                    lib.oniStreamStop(stream)
                    lib.oniStreamDestroy(stream)
                if device:
                    lib.oniDeviceClose(device)
                lib.oniShutdown()
    finally:
        os.chdir(previous_dir)


def depth_rays(lib, stream):
    """Extract the SDK's depth projection in the OpenCV axis convention."""
    def unproject(u, v):
        values = [ct.c_float() for _ in range(3)]
        check(lib, "Read depth projection", lib.oniCoordinateConverterDepthToWorld(
            stream, u, v, 1000.0, *(ct.byref(value) for value in values)
        ))
        return np.array([value.value for value in values], dtype=np.float64) / 1000

    center = unproject(WIDTH / 2, HEIGHT / 2)
    du = (unproject(WIDTH / 2 + 32, HEIGHT / 2) - center) / 32
    dv = (unproject(WIDTH / 2, HEIGHT / 2 + 32) - center) / 32
    matrix = np.column_stack((du, dv, center - du * WIDTH / 2 - dv * HEIGHT / 2))
    if not np.isfinite(matrix).all() or abs(du[0]) < 1e-5 or abs(dv[1]) < 1e-5:
        raise RuntimeError("SDK depth projection is invalid")
    if not np.allclose(matrix @ [64, 64, 1], unproject(64, 64), atol=1e-3):
        raise RuntimeError("SDK depth projection is inconsistent")
    return np.diag([np.sign(du[0]), np.sign(dv[1]), 1.0]) @ matrix


def sampled_plane(depth, center, rays):
    x, y = center
    radius = 22
    if not (radius <= x < WIDTH - radius and radius <= y < HEIGHT - radius):
        raise ValueError("Select the board center away from the image border")
    py, px = np.mgrid[y-radius:y+radius+1:3, x-radius:x+radius+1:3]
    z = depth[py, px].astype(np.float64) / 1000.0
    good = (z >= 0.55) & (z < 3.0)
    if good.sum() < 0.75 * z.size:
        raise ValueError("Too many missing depth pixels inside the square")
    pixels = np.column_stack((px[good], py[good], np.ones(good.sum())))
    points = (pixels @ rays.T) * z[good, None]
    centroid = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centroid, full_matrices=False)
    normal = vt[-1]
    if normal @ centroid > 0:
        normal *= -1
    residuals = (points - centroid) @ normal
    rmse = float(np.sqrt(np.mean(residuals**2)))
    if rmse > 0.010:
        raise ValueError(f"Depth patch is not flat ({rmse*1000:.1f} mm RMS)")
    return {"normal": normal.tolist(), "offset_m": float(normal @ centroid),
            "rms_mm": rmse * 1000}


def registered_transform(normals_depth, offsets_depth, normals_rgb, offsets_rgb):
    u, _, vt = np.linalg.svd(normals_rgb.T @ normals_depth)
    proper = np.diag([1.0, 1.0, np.linalg.det(u @ vt)])
    rotation = u @ proper @ vt
    translation, _, rank, spread = np.linalg.lstsq(
        normals_rgb, offsets_rgb - offsets_depth, rcond=None
    )
    if rank < 3 or spread[-1] / spread[0] < 0.12:
        raise ValueError("Too little tilt variation. Capture views tilted on both axes.")
    return rotation, translation


def solve(dataset):
    records = dataset["views"]
    if len(records) < MIN_VIEWS:
        raise ValueError(f"Need at least {MIN_VIEWS} board views")
    target = board_for(dataset["square_mm"]).getChessboardCorners()
    pixels = [np.asarray(v["pixels"], dtype=np.float32) for v in records]
    corners = [target[np.asarray(v["ids"], dtype=int)] for v in records]
    training = [i for i in range(len(records)) if i % 4 != 3]
    validation = [i for i in range(len(records)) if i % 4 == 3]
    error, k, d, _, _ = cv2.calibrateCamera(
        [corners[i] for i in training], [pixels[i] for i in training], SIZE, None, None
    )
    if not np.isfinite(k).all() or not np.isfinite(d).all():
        raise ValueError("RGB camera calibration is invalid")
    rgb_normal, rgb_offset, residual_px = [], [], []
    for obj, image in zip(corners, pixels):
        ok, rvec, tvec = cv2.solvePnP(obj, image, k, d)
        if not ok or tvec[2, 0] <= 0:
            raise ValueError("Could not solve a board pose in the color camera")
        n = cv2.Rodrigues(rvec)[0][:, 2]
        if n @ tvec.ravel() > 0:
            n *= -1
        rgb_normal.append(n)
        rgb_offset.append(float(n @ tvec.ravel()))
        projected = cv2.projectPoints(obj, rvec, tvec, k, d)[0].reshape(-1, 2)
        residual_px.append(float(np.sqrt(np.mean(np.sum((projected - image) ** 2, axis=1)))))

    nr, dr = np.array(rgb_normal), np.array(rgb_offset)
    nd = np.array([v["depth_plane"]["normal"] for v in records])
    dd = np.array([v["depth_plane"]["offset_m"] for v in records])
    r, t = registered_transform(nd[training], dd[training], nr[training], dr[training])
    prediction = nd[validation] @ r.T
    angle = np.rad2deg(np.arccos(np.clip(np.sum(prediction * nr[validation], axis=1), -1, 1)))
    offset_mm = 1000 * (dd[validation] + prediction @ t - dr[validation])
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = r, t
    return {
        "size": list(SIZE), "rgb_K": k.tolist(), "rgb_distortion": d.ravel().tolist(),
        "depth_pixel_to_ray": dataset["depth_pixel_to_ray"],
        "T_rgb_depth_m": transform.tolist(), "train_views": len(training),
        "validation_views": len(validation), "train_rgb_rms_px": float(error),
        "validation_rgb_rms_px": [residual_px[i] for i in validation],
        "validation_plane_angles_deg": angle.tolist(),
        "validation_plane_offsets_mm": offset_mm.tolist(),
    }


def read_pair(cap, library, stream):
    ok, color = cap.read()
    depth = read_depth(library, stream)
    if not ok or color.shape[:2] != (HEIGHT, WIDTH) or depth.shape != (HEIGHT, WIDTH):
        raise RuntimeError("Astra color and depth must both produce 640x480 frames")
    return color, depth


def save_result(directory, data):
    result = solve(data)
    name = directory / "astra_rgbd_calibration.json"
    name.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Saved {name}")
    print("Held-out plane offsets (mm):", np.round(result["validation_plane_offsets_mm"], 2))
    print("Held-out normal angles (deg):", np.round(result["validation_plane_angles_deg"], 2))
    return result


def capture(directory, square_mm):
    window = "Astra Pro RGB-D calibration | Q to quit"
    board = board_for(square_mm)
    detector = cv2.aruco.CharucoDetector(board)
    patch = None
    data_path = directory / "astra_board_views.json"

    def click(event, x, y, *_):
        nonlocal patch
        # Right half is the unregistered depth image.
        if event == cv2.EVENT_LBUTTONDOWN and PANEL <= x < 2 * PANEL and 64 <= y < HEIGHT:
            patch = (x - PANEL, y)

    with open_pair() as (cap, library, stream):
        rays = depth_rays(library, stream)
        data = {"square_mm": square_mm, "size": list(SIZE),
                "depth_pixel_to_ray": rays.tolist(), "views": []}
        if data_path.is_file():
            data = json.loads(data_path.read_text(encoding="utf-8"))
            if not math_compatible(data, square_mm, rays):
                raise ValueError("Existing views use another board size or depth mode. Choose a new --out.")
        cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(window, click)
        status = "Tilt and move the rigid board between views."
        while True:
            color, depth = read_pair(cap, library, stream)
            corners, ids, _, _ = detector.detectBoard(color)
            points = np.empty((0, 2)) if corners is None else np.asarray(corners).reshape(-1, 2)
            corner_ids = np.empty(0, dtype=int) if ids is None else np.asarray(ids).ravel()
            count = len(points) if len(points) == len(corner_ids) else 0
            for x, y in points[:count]:
                cv2.circle(color, (round(float(x)), round(float(y))), 3, (90, 239, 125), -1, cv2.LINE_AA)
            scale = np.clip((depth.astype(np.float32) - 550) / 1450, 0, 1)
            depth_view = cv2.applyColorMap(((1 - scale) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            depth_view[depth == 0] = 0
            if patch:
                x, y = patch
                cv2.rectangle(depth_view, (x - 22, y - 22), (x + 22, y + 22), (247, 245, 242), 2)
            view = cv2.hconcat([color, depth_view])
            cv2.rectangle(view, (0, 0), (2 * PANEL, 63), (22, 31, 43), -1)
            for x, title in [(13, f"RGB  |  board corners {count}"),
                             (PANEL + 13, f"Depth  |  captured {len(data['views'])}/{MIN_VIEWS}")]:
                cv2.putText(view, title, (x, 25), cv2.FONT_HERSHEY_SIMPLEX,
                            0.64, (246, 248, 251), 2, cv2.LINE_AA)
            cv2.putText(view, "Click board center on depth  |  SPACE save  |  C solve  |  Q quit",
                        (13, 49), cv2.FONT_HERSHEY_SIMPLEX, .52, (216, 226, 236), 1, cv2.LINE_AA)
            cv2.putText(view, status, (PANEL + 13, 49), cv2.FONT_HERSHEY_SIMPLEX,
                        .48, (163, 224, 244), 1, cv2.LINE_AA)
            cv2.imshow(window, view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord(" "):
                try:
                    if patch is None or count < 12:
                        raise ValueError("Need 12 RGB corners and a depth click")
                    plane = sampled_plane(depth, patch, rays)
                    view_ids, view_pixels = corner_ids.tolist(), points.tolist()
                    if data["views"]:
                        previous = data["views"][-1]
                        a = dict(zip(view_ids, view_pixels))
                        b = dict(zip(previous["ids"], previous["pixels"]))
                        overlap = a.keys() & b.keys()
                        if len(overlap) >= 10 and np.median(
                            [np.linalg.norm(np.subtract(a[i], b[i])) for i in overlap]
                        ) < 14:
                            raise ValueError("Move or tilt board before saving again")
                    data["views"].append({"ids": view_ids, "pixels": view_pixels, "depth_plane": plane})
                    directory.mkdir(parents=True, exist_ok=True)
                    data_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
                    status = f"Saved view {len(data['views'])}. Change position and tilt."
                    patch = None
                except (ValueError, OSError) as error:
                    status = str(error)
            if key == ord("c"):
                try:
                    result = save_result(directory, data)
                    error = max(map(abs, result["validation_plane_offsets_mm"]))
                    status = f"Saved calibration. Holdout plane error up to {error:.1f} mm."
                except (ValueError, cv2.error, OSError) as error:
                    status = str(error).splitlines()[0]
                    print(error)


def math_compatible(data, square_mm, rays):
    return (data["size"] == list(SIZE) and abs(data["square_mm"] - square_mm) < 1e-6
            and np.allclose(data["depth_pixel_to_ray"], rays, atol=1e-5))


def fill_preview_holes(depth):
    """Fill isolated display holes only when nearby depths agree."""
    valid = depth > 0
    kernel = np.ones((3, 3), dtype=np.uint8)
    count = cv2.boxFilter(valid.astype(np.float32), -1, (3, 3), normalize=False,
                          borderType=cv2.BORDER_CONSTANT)
    nearest = cv2.erode(np.where(valid, depth, np.iinfo(np.uint16).max).astype(np.uint16), kernel)
    farthest = cv2.dilate(depth, kernel)
    spread = farthest.astype(np.int32) - nearest.astype(np.int32)
    small_holes = ~valid & (count >= 4) & (spread >= 0) & (spread <= 30)
    result = depth.copy()
    result[small_holes] = nearest[small_holes] + spread[small_holes] // 2
    return result


def preview_alignment(directory, candidate=False, show_hands=False, benchmark=False, partial_arm=False):
    path = directory / ("astra_rgbd_candidate.json" if candidate else "astra_rgbd_calibration.json")
    result = json.loads(path.read_text(encoding="utf-8"))
    alignment = RGBDAlignment(result)
    if candidate:
        spacing = max(result["validation_board_spacing_median_mm"])
        metric = f"Candidate  |  max held-out median board spacing error {spacing:.1f} mm"
    else:
        held_out = max(map(abs, result["validation_plane_offsets_mm"]))
        metric = f"Diagnostic  |  held-out plane error up to {held_out:.0f} mm"
    window = ("Astra Pro RGB-D hands | Q to quit" if show_hands else
              "Astra Pro RGB-D alignment check | Q to quit")
    trial = None
    arm = None
    base_from_camera = np.eye(4)
    joint_reader = nullcontext()
    if benchmark:
        from astra_hand_benchmark import HandBenchmark

        trial = HandBenchmark(directory / "astra_hand_benchmark.jsonl")
        window = "Astra - Index fingertip distance test | Q to quit"
    if partial_arm:
        from astra_partial_arm import PartialArmOverlay, open_joint_reader

        base_from_camera = load_extrinsic(directory / "astra_to_omx_base.json")
        arm = PartialArmOverlay(base_from_camera, alignment.intrinsics)
        joint_reader = open_joint_reader()
        window = "Astra - Live Hand to OMX-F ID 11 and 12 | Q to quit"
    show_edges = not show_hands
    fill_display = True
    frozen = False
    cursor = None
    picks = [None, None]
    header_height = 80
    reference = None
    reference_pixel = None
    reference_click = None
    reference_status = ""

    def point_at(event, x, y, *_):
        nonlocal cursor, reference_click
        if not (0 <= x < 2 * WIDTH and header_height <= y < HEIGHT):
            cursor = None
            return
        cursor = (x % WIDTH, y)
        if show_hands and arm is None and frozen and event == cv2.EVENT_LBUTTONDOWN and x < WIDTH:
            reference_click = cursor
        elif not show_hands and frozen and event == cv2.EVENT_LBUTTONDOWN:
            picks[x // WIDTH] = cursor
            if all(p is not None for p in picks):
                dx, dy = np.subtract(picks[1], picks[0])
                print(f"Depth minus RGB: dx={dx:+d} px, dy={dy:+d} px, "
                      f"offset={np.hypot(dx, dy):.1f} px", flush=True)

    tracker = nullcontext()
    if show_hands:
        from hand_tracker import HandTracker

        tracker = HandTracker()
    with joint_reader as read_angles, tracker as detector, open_pair() as (cap, library, stream):
        if not np.allclose(depth_rays(library, stream), alignment.depth_rays, atol=1e-5):
            raise ValueError("Current depth projection differs from the saved calibration")
        cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(window, point_at)
        while True:
            if not frozen:
                image, depth = read_pair(cap, library, stream)
                angles = read_angles() if read_angles is not None else None
                rgb_grid, aligned = alignment.apply(image, depth)
                if detector is not None:
                    ts = time.perf_counter_ns()
                    hands = detector.detect(rgb_grid, aligned, alignment.intrinsics, base_from_camera, ts)
            color = rgb_grid.copy()
            valid = aligned > 0
            z = aligned.astype(np.int32)
            edge = np.zeros_like(aligned, dtype=np.uint8)
            edge[:, 1:] |= (valid[:, 1:] & valid[:, :-1] & (np.abs(z[:, 1:] - z[:, :-1]) > 35))
            edge[1:, :] |= (valid[1:, :] & valid[:-1, :] & (np.abs(z[1:, :] - z[:-1, :]) > 35))
            edge = cv2.dilate(edge, np.ones((3, 3), dtype=np.uint8)).astype(bool)
            if show_edges:
                color[edge] = (40, 220, 255)
            if detector is not None:
                if reference_click is not None:
                    x, y = reference_click
                    patch = aligned[max(0, y-2):y+3, max(0, x-2):x+3]
                    samples = patch[(patch >= 550) & (patch <= 3000)]
                    if samples.size >= 5 and np.ptp(samples) <= 40:
                        reference = backproject_pixels(
                            np.array([reference_click], dtype=float),
                            np.array([np.median(samples) / 1000]), alignment.intrinsics,
                        )[0]
                        reference_pixel = reference_click
                        reference_status = ""
                    else:
                        reference = reference_pixel = None
                        reference_status = "Reference depth invalid: click on a flat visible surface"
                    reference_click = None

                hand = hands[0] if hands else None
                valid_ids = set(hand.valid_indices.tolist()) if hand is not None else set()
                metric = "No hand detected"
                if hand is not None:
                    metric = f"Depth available at {len(valid_ids)}/21 hand points"
                    for i, (u, v) in enumerate(hand.landmarks_px):
                        point = (round(float(u)), round(float(v)))
                        tint = (105, 235, 105) if i in valid_ids else (0, 165, 250)
                        cv2.circle(color, point, 3, tint, -1, cv2.LINE_AA)
                    if 9 in valid_ids:
                        x, y, z_m = hand.points_cam_m[np.flatnonzero(hand.valid_indices == 9)[0]]
                        metric += f"  |  middle knuckle camera XYZ (cm) {100*x:.1f}, {100*y:.1f}, {100*z_m:.1f}"
                if reference_pixel is not None:
                    cv2.drawMarker(color, reference_pixel, (240, 175, 255),
                                   cv2.MARKER_DIAMOND, 20, 2, cv2.LINE_AA)
                distance_cm = None
                if reference is not None and valid_ids and (trial is None or 8 in valid_ids):
                    distances = np.linalg.norm(hand.points_cam_m - reference, axis=1)
                    index = int(np.argmin(distances)) if trial is None else int(np.flatnonzero(hand.valid_indices == 8)[0])
                    tip = tuple(np.rint(hand.landmarks_px[hand.valid_indices[index]]).astype(int))
                    cv2.line(color, reference_pixel, tip, (240, 175, 255), 2, cv2.LINE_AA)
                    distance_cm = float(100 * distances[index])
                    label = "Gap to fixed reference point" if trial is None else "Index fingertip gap"
                    reference_status = f"{label}: {distance_cm:.1f} cm"
                elif reference is not None:
                    missing = "hand" if trial is None else "index fingertip"
                    reference_status = f"Gap unavailable: missing {missing} depth"
                if trial is not None and not frozen:
                    trial.update(ts, hand is not None, distance_cm)
                if arm is not None:
                    metric, arm_guide = arm.draw(color, angles, hands)
            display_depth = fill_preview_holes(aligned) if fill_display else aligned
            scale = np.clip((display_depth.astype(np.float32) - 550) / 1450, 0, 1)
            view = cv2.applyColorMap(((1 - scale) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            view[display_depth == 0] = 0
            display = cv2.hconcat([color, view])
            cv2.rectangle(display, (0, 0), (2 * WIDTH, header_height), (22, 31, 43), -1)
            color_label = "Index fingertip distance test" if trial is not None else "RGB with projected depth edges (yellow)"
            if arm is not None:
                color_label = "OMX-F partial arm | ID 11 and 12 | READ ONLY"
            for offset, label in [(12, color_label),
                                  (WIDTH + 12, "Depth projected into RGB   "
                                   + ("[isolated holes hidden]" if fill_display else "[raw]"))]:
                cv2.putText(display, label, (offset, 25), cv2.FONT_HERSHEY_SIMPLEX,
                            0.64, (246, 248, 251), 2, cv2.LINE_AA)
            cv2.putText(display, metric, (12, 48),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (232, 225, 216), 1, cv2.LINE_AA)
            guide = "SPACE freeze   |   H raw depth view   |   E edges   |   Q quit"
            if frozen:
                guide = "FROZEN: click the same corner in each pane   |   SPACE resume   |   R reset picks"
            if all(p is not None for p in picks):
                dx, dy = np.subtract(picks[1], picks[0])
                guide = (f"FROZEN: depth minus RGB  dx {dx:+d}, dy {dy:+d}, "
                         f"offset {np.hypot(dx, dy):.1f} px   |   R reset   |   SPACE resume")
            if arm is not None:
                guide = "FROZEN | SPACE resume | Q quit" if frozen else arm_guide
            elif detector is not None:
                guide = ("FROZEN: click a stationary reference in the RGB pane | SPACE resume" if frozen
                         else "SPACE freeze and set stationary reference | R clear reference | Q quit")
                if trial is not None and reference is not None and not frozen:
                    guide = trial.status
                if reference_status:
                    guide = reference_status + "   |   " + guide
            cv2.putText(display, guide, (12, 70), cv2.FONT_HERSHEY_SIMPLEX,
                        .51, (180, 225, 248), 1, cv2.LINE_AA)
            if cursor is not None:
                for offset in (0, WIDTH):
                    cv2.drawMarker(display, (offset + cursor[0], cursor[1]), (255, 240, 145),
                                   cv2.MARKER_CROSS, 19, 1, cv2.LINE_AA)
            for side, point in enumerate(picks):
                if point is not None:
                    cv2.circle(display, (side*WIDTH + point[0], point[1]), 7,
                               (210, 110, 255), 2, cv2.LINE_AA)
            cv2.imshow(window, display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("e"):
                show_edges = not show_edges
            if key == ord("h"):
                fill_display = not fill_display
            if key == ord(" "):
                frozen = not frozen
                picks = [None, None]
                if trial is not None and frozen:
                    trial.reset()
            if key == ord("r"):
                picks = [None, None]
                reference = reference_pixel = None
                reference_status = ""
                if trial is not None:
                    trial.reset()
            if trial is not None and reference is not None and not frozen and key in b"123":
                trial.start(10 * (key - ord("0")), ts)
            if arm is not None and not frozen and angles is not None and key == ord("v"):
                arm.aligned = not arm.aligned


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("output/astra_alignment"))
    parser.add_argument("--square-mm", type=float, default=SQUARE_MM)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--pattern", type=Path, help="Write calibration board image")
    modes.add_argument("--check", action="store_true", help="Check for RGB-D frames without a window")
    modes.add_argument("--solve-only", action="store_true", help="Solve from captured board views")
    modes.add_argument("--preview", action="store_true", help="Inspect RGB and projected depth edges")
    modes.add_argument("--preview-candidate", action="store_true", help="Inspect the metric fit candidate")
    modes.add_argument("--live-hands", action="store_true", help="Show real depth at MediaPipe hand landmarks")
    modes.add_argument("--hand-benchmark", action="store_true", help="Compare index fingertip distance against a ruler")
    modes.add_argument("--live-partial-arm", action="store_true", help="Read OMX-F joints 11 and 12 for live hand distance")
    args = parser.parse_args()
    if not 0 < args.square_mm < 100:
        parser.error("--square-mm must be between 0 and 100")
    directory = args.out.resolve()
    if args.pattern:
        args.pattern.parent.mkdir(parents=True, exist_ok=True)
        image = board_for(SQUARE_MM).generateImage((2240, 1680), marginSize=0, borderBits=1)
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise RuntimeError("Could not write board image")
        args.pattern.write_bytes(encoded.tobytes())
    elif args.check:
        with open_pair() as (cap, library, stream):
            print("Depth pixel-to-ray:", depth_rays(library, stream))
            for _ in range(6):
                color, depth = read_pair(cap, library, stream)
                print(f"RGB {color.shape[1]}x{color.shape[0]}, depth {depth.shape[1]}x{depth.shape[0]}, "
                      f"valid {np.count_nonzero(depth) / depth.size:.1%}")
    elif args.solve_only:
        save_result(directory, json.loads((directory / "astra_board_views.json").read_text(encoding="utf-8")))
    else:
        try:
            hands = args.live_hands or args.hand_benchmark or args.live_partial_arm
            if args.preview or args.preview_candidate or hands:
                preview_alignment(directory, args.preview_candidate or hands, hands, args.hand_benchmark,
                                  args.live_partial_arm)
            else:
                capture(directory, args.square_mm)
        finally:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError, cv2.error) as error:
        raise SystemExit(str(error)) from error
