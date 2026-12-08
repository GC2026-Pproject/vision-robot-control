"""Register a fixed Astra color camera to the OMX-F base using the printed board."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path

import cv2
import numpy as np

from astra_calibrate import SIZE, SQUARES, board_for, open_color
from geometry import OMX_BASE_AXIS_X_M, invert_se3


def board_centered_corners(square_mm):
    board = board_for(square_mm)
    center = np.array([SQUARES[0] / 2, SQUARES[1] / 2, 0.0]) * square_mm / 1000
    return board, (board.getChessboardCorners() - center).astype(np.float32)


def camera_board_pose(object_points, pixel_points, k, d):
    ok, rvec, tvec = cv2.solvePnP(object_points, pixel_points, k, d)
    if not ok or tvec[2, 0] <= 0:
        raise ValueError("Could not solve the visible board pose")
    projected = cv2.projectPoints(object_points, rvec, tvec, k, d)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((projected - pixel_points) ** 2, axis=1))))
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(rvec)[0]
    transform[:3, 3] = tvec.ravel()
    return transform, rms, rvec, tvec


def camera_to_base(camera_from_board, axis_to_board_mm):
    # Print title towards robot +X, with text readable from behind the base:
    # board right is robot -Y, board down is robot -X and board normal is -Z.
    base_from_board = np.eye(4)
    base_from_board[:3, :3] = ((0, -1, 0), (-1, 0, 0), (0, 0, -1))
    base_from_axis_floor = np.array([OMX_BASE_AXIS_X_M, 0.0, 0.0])
    base_from_board[:3, 3] = base_from_axis_floor + np.asarray(axis_to_board_mm) / 1000
    return base_from_board @ invert_se3(camera_from_board)


def capture(directory):
    cal = json.loads((directory / "astra_rgbd_candidate.json").read_text(encoding="utf-8"))
    data = json.loads((directory / "astra_board_views.json").read_text(encoding="utf-8"))
    square_mm = data["square_mm"]
    board, local_points = board_centered_corners(square_mm)
    k = np.asarray(cal["rgb_K"], dtype=np.float64)
    d = np.asarray(cal["rgb_distortion"], dtype=np.float64)
    detector = cv2.aruco.CharucoDetector(board)
    title = "Astra - OMX-F base registration | Q to quit"
    status = "Place the board flat  |  board title towards robot front"
    axes = np.asarray([(0., 0., 0.), (0., -.05, 0.), (-.05, 0., 0.)], dtype=np.float64)
    try:
        with open_color() as cap:
            while True:
                ok, image = cap.read()
                if not ok or image.shape[1::-1] != SIZE:
                    raise RuntimeError("Expected an Astra color frame at 640x480")
                corners, ids, _, _ = detector.detectBoard(image)
                points = np.empty((0, 2)) if corners is None else np.asarray(corners).reshape(-1, 2)
                labels = np.empty(0, dtype=int) if ids is None else np.asarray(ids).ravel()
                count = len(labels) if len(labels) == len(points) else 0
                if count:
                    for u, v in points:
                        cv2.circle(image, (round(float(u)), round(float(v))), 3, (93, 232, 110), -1)
                pose, rms = None, None
                if count >= 12:
                    try:
                        pose, rms, rvec, tvec = camera_board_pose(local_points[labels], points, k, d)
                    except (ValueError, cv2.error):
                        pass
                if pose is not None:
                    origin, forward, left = np.rint(
                        cv2.projectPoints(axes, rvec, tvec, k, d)[0].reshape(-1, 2)
                    ).astype(int).tolist()
                    cv2.drawMarker(image, origin, (255, 240, 110), cv2.MARKER_CROSS, 19, 2)
                    for tip, label, tint in [(forward, "+X FRONT", (123, 235, 255)),
                                             (left, "+Y LEFT", (185, 222, 134))]:
                        cv2.arrowedLine(image, origin, tip, tint, 2, cv2.LINE_AA, tipLength=.25)
                        cv2.putText(image, label, (tip[0] + 5, tip[1]), cv2.FONT_HERSHEY_SIMPLEX,
                                    .44, tint, 1, cv2.LINE_AA)
                cv2.rectangle(image, (0, 0), (SIZE[0], 105), (22, 31, 44), -1)
                text = f"Board corners: {count}"
                if rms is not None:
                    text += f"  |  RGB reprojection RMS: {rms:.2f} px"
                for y, line in [(26, "OMX-F BASE CALIBRATION"),
                                (51, text), (74, "SPACE save board pose  |  Q close"),
                                (96, status)]:
                    cv2.putText(image, line, (14, y), cv2.FONT_HERSHEY_SIMPLEX,
                                .52, (239, 245, 250), 1, cv2.LINE_AA)
                cv2.imshow(title, image)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27) or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key == ord(" "):
                    if pose is None:
                        status = "Need at least 12 clear board corners"
                        continue
                    payload = {
                        "captured_at": datetime.now(timezone.utc).isoformat(),
                        "square_mm": square_mm,
                        "corners": count,
                        "rgb_reprojection_rms_px": rms,
                        "T_camera_board_m": pose.tolist(),
                    }
                    path = directory / "astra_camera_board_pose.json"
                    path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
                    status = "Saved board pose. Keep the camera and base in place."
                    print(f"Saved board pose: {count} corners, RGB RMS {rms:.2f} px", flush=True)
    finally:
        cv2.destroyAllWindows()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--dir", type=Path, default=Path("output/astra_alignment"))
    cli.add_argument("--axis-to-board-mm", type=float, nargs=3, metavar=("FRONT", "LEFT", "HEIGHT"))
    cli.add_argument("--board-rotated-180", action="store_true",
                     help="The printed title was opposite the robot front during capture")
    args = cli.parse_args()
    directory = args.dir.resolve()
    if args.axis_to_board_mm is None:
        capture(directory)
        return
    record = json.loads((directory / "astra_camera_board_pose.json").read_text(encoding="utf-8"))
    camera_from_board = np.asarray(record["T_camera_board_m"])
    if args.board_rotated_180:
        camera_from_board = camera_from_board @ np.diag([-1.0, -1.0, 1.0, 1.0])
    transform = camera_to_base(camera_from_board, args.axis_to_board_mm)
    if not np.isfinite(transform).all() or transform[2, 3] <= 0:
        raise ValueError("Expected the camera above the base. Check the board orientation and measurements.")
    path = directory / "astra_to_omx_base.json"
    meta = {
        "method": "centered_charuco_board",
        "axis_projection_to_board_center_mm": args.axis_to_board_mm,
        "board_rotated_180": args.board_rotated_180,
        "board_pose_rgb_rms_px": record["rgb_reprojection_rms_px"],
        "captured_at": record["captured_at"],
    }
    path.write_text(json.dumps({"T_base_cam": transform.tolist(), "meta": meta}, indent=2,
                               allow_nan=False) + "\n", encoding="utf-8")
    print(f"Saved {path}")
    print("Camera origin in robot-base mm:", np.round(1000 * transform[:3, 3], 1))


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError, cv2.error) as error:
        raise SystemExit(str(error)) from error
