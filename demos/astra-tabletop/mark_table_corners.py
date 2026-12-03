"""Mark a measured rectangle on a local Astra RGB still and save only its geometry."""
import argparse
import json
import math
import tempfile
from pathlib import Path

import cv2
import numpy as np
from pygrabber.dshow_graph import FilterGraph


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("width_cm", type=float, help="measured A to B length in cm")
    parser.add_argument("depth_cm", type=float, help="measured B to C length in cm")
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 12 for v in (args.width_cm, args.depth_cm)):
        parser.error("Both sides must exceed 12 cm to contain the 6 cm band on each edge.")
    names = FilterGraph().get_input_devices()
    matches = [i for i, n in enumerate(names) if n.casefold() == "astra pro hd camera"]
    if len(matches) != 1:
        raise SystemExit("Astra RGB camera not uniquely available.")
    camera = cv2.VideoCapture(matches[0], cv2.CAP_DSHOW)
    try:
        if not camera.isOpened():
            raise SystemExit("Could not open Astra RGB camera.")
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        for _ in range(20):
            ok, still = camera.read()
            if not ok or still is None:
                raise SystemExit("Astra RGB frame unavailable.")
        if still.shape[:2] != (480, 640):
            raise SystemExit("The camera must supply 640 x 480 RGB frames.")
    except BaseException:
        camera.release()
        raise

    h, w = still.shape[:2]
    window = "Astra - Table corners"
    points = []
    notices = []
    live = True
    labels = ["A (first corner)", "B (along width)", "C (along depth)", "D (last corner)"]

    def click(event, x, y, flags, userdata):
        nonlocal live
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4 and 0 <= x < w and 0 <= y < h:
            live = False
            points.append((x, y))
            notices.clear()

    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window, click)
    try:
        first = True
        while True:
            if live:
                ok, frame = camera.read()
                if not ok or frame is None or frame.shape[:2] != (h, w):
                    raise SystemExit("Astra RGB preview interrupted. Reopen this window to retry.")
                still = frame
            canvas = cv2.copyMakeBorder(still, 0, 57, 0, 0, cv2.BORDER_CONSTANT)
            if len(points) > 1:
                cv2.polylines(canvas, [np.int32(points)], len(points) == 4, (0, 200, 70), 2)
            for label, point in zip("ABCD", points):
                cv2.drawMarker(canvas, point, (0, 0, 255), cv2.MARKER_CROSS, 13, 2)
                cv2.putText(canvas, label, (point[0]+5, point[1]-5), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
            prompt = "Click " + labels[len(points)] if len(points) < 4 else "Check the outline, then press Enter to save."
            if live:
                prompt = "LIVE: show all 4 dots. Press Space or click A to freeze."
            cv2.putText(canvas, notices[-1] if notices else prompt, (7, h+21), cv2.FONT_HERSHEY_SIMPLEX, .56, (255, 255, 255), 1)
            cv2.putText(canvas, "Backspace: undo    R: live / retake    Esc: cancel", (7, h+46), cv2.FONT_HERSHEY_SIMPLEX, .48, (205, 205, 205), 1)
            cv2.imshow(window, canvas)
            key = cv2.waitKey(40) & 255
            if first:
                print("TABLE_CORNERS_READY", flush=True)
                first = False
            if key == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                print("CANCELLED", flush=True)
                return
            if key in (8, 127) and points:
                points.pop()
                notices.clear()
            elif key in (ord("r"), ord("R")):
                points.clear()
                notices.clear()
                live = True
            elif key == ord(" ") and live:
                live = False
            elif key in (10, 13) and len(points) == 4:
                vertices = np.float32(points)
                if not cv2.isContourConvex(vertices) or cv2.contourArea(vertices) < 100:
                    notices[:] = ["Invalid outline. Press R and mark A, B, C, D around the edge."]
                    continue
                doc = dict(plane="tabletop", camera=names[matches[0]], backend="DirectShow",
                           size=[w,h], points=dict(zip("ABCD", points)))
                width, depth = args.width_cm / 100, args.depth_cm / 100
                table = np.float32([[0, 0], [width, 0], [width, depth], [0, depth]])
                transform = cv2.getPerspectiveTransform(vertices, table)
                doc.update(width_m=width, depth_m=depth, image_to_table_m=transform.tolist())
                dest = Path(__file__).resolve().with_name("astra_table_calibration.json")
                with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=dest.parent, delete=False) as out:
                    json.dump(doc, out, indent=2)
                    tmp = Path(out.name)
                try:
                    tmp.replace(dest)
                finally:
                    tmp.unlink(missing_ok=True)
                print("TABLE_CORNERS_SAVED", flush=True)
                return
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
