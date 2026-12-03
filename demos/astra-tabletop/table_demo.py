"""Local Astra palm-controlled OMX-F simulation. No hardware motor interface."""
import json
import math
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np
from pygrabber.dshow_graph import FilterGraph

from prepare_models import ASSETS, PALM_NAME
from simulation import AccessPolicy, RoundTrip, load_model

ROOT = Path(__file__).resolve().parent
WINDOW = "Astra - OMX-F access demo"
# Inside the marked rectangle, the first 6 cm are a slowdown band for this demo.
BAND_M = 0.06


class PalmDetector:
    """Decode the MediaPipe palm model from OpenCV Zoo (192 px, 2016 anchors)."""
    def __init__(self):
        weights = ASSETS / PALM_NAME
        self.net = cv2.dnn.readNetFromONNX(np.frombuffer(weights.read_bytes(), np.uint8))
        grids = []
        for size, repeats in ((24, 2), (12, 6)):
            y, x = np.mgrid[:size, :size]
            centers = (np.stack((x, y), axis=-1).reshape(-1, 2) + .5) / size
            grids.append(np.repeat(centers, repeats, axis=0))
        self.anchors = np.vstack(grids)

    def centers(self, image):
        height, width = image.shape[:2]
        scale = 192 / max(height, width)
        small = cv2.resize(image, (round(width * scale), round(height * scale)))
        y = (192 - small.shape[0]) // 2
        x = (192 - small.shape[1]) // 2
        rgb = np.zeros((192, 192, 3), np.uint8)
        rgb[y:y+small.shape[0], x:x+small.shape[1]] = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
        self.net.setInput(rgb[None].astype(np.float32) / 255.)
        regression, logits = self.net.forward(["Identity", "Identity_1"])
        scores = 1 / (1 + np.exp(-np.clip(logits.ravel(), -60, 60)))
        selected = np.flatnonzero(scores >= .55)
        if not selected.size:
            return []
        xy = (regression[0, selected, :2] + self.anchors[selected] * 192 - [x, y]) / scale
        wh = regression[0, selected, 2:4] / scale
        rects = np.column_stack((xy - wh/2, wh))
        keep = cv2.dnn.NMSBoxes(rects.tolist(), scores[selected].tolist(), .55, .3)
        return [tuple(np.rint(xy[i]).astype(int)) for i in np.asarray(keep).ravel()]


def clearance(center, matrix, width, depth):
    point = matrix @ [*center, 1.]
    if not np.isfinite(point).all() or abs(point[2]) < 1e-8:
        return None
    x, y = point[:2] / point[2]
    outside = math.hypot(max(0., -x, x-width), max(0., -y, y-depth))
    return outside if outside else -min(x, width-x, y, depth-y)


def main():
    calibration_path = ROOT / "astra_table_calibration.json"
    if not calibration_path.is_file():
        raise SystemExit("Run mark_table_corners.py with your measured width and depth first.")
    cal = json.loads(calibration_path.read_text(encoding="utf-8"))
    if cal["plane"] != "tabletop" or cal["backend"] != "DirectShow":
        raise ValueError("Expected Astra RGB tabletop calibration")
    width, depth = cal["width_m"], cal["depth_m"]
    if min(width, depth) <= 2 * BAND_M:
        raise ValueError("Table area too small for demo band")
    matrix = np.asarray(cal["image_to_table_m"])
    outer = np.int32([cal["points"][c] for c in "ABCD"])
    k = BAND_M
    inset = np.float64([[[k,k], [width-k,k], [width-k,depth-k], [k,depth-k]]])
    inner = np.rint(cv2.perspectiveTransform(inset, np.linalg.inv(matrix))[0]).astype(np.int32)
    names = FilterGraph().get_input_devices()
    matches = [i for i, name in enumerate(names) if name.casefold() == cal["camera"].casefold()]
    if len(matches) != 1:
        raise RuntimeError("Connect one Astra Pro HD Camera")
    detector = PalmDetector()
    model = load_model()
    data = mujoco.MjData(model)
    arm = RoundTrip(model, data)
    policy = AccessPolicy(stop=-BAND_M, warning=0., release=-.04)
    view = mujoco.MjvCamera()
    view.lookat[:] = (.08, 0., .14)
    view.distance, view.azimuth, view.elevation = .73, 125, -22
    cap = cv2.VideoCapture(matches[0], cv2.CAP_DSHOW)
    try:
        if not cap.isOpened():
            raise RuntimeError("Astra camera unavailable")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cal["size"][0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cal["size"][1])
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 1000, 485)
        with mujoco.Renderer(model, height=320, width=380) as renderer:
            prev, last_state = time.monotonic(), None
            while True:
                ok, frame = cap.read()
                if not ok or frame is None or list(frame.shape[1::-1]) != cal["size"]:
                    raise RuntimeError("Camera interrupted or resolution changed; demo ended.")
                centers = detector.centers(frame)
                distances = [clearance(c, matrix, width, depth) for c in centers]
                distance = min(distances) if distances and None not in distances else None
                now = time.monotonic()
                state, scale = policy.update(distance, now)
                if state == "UNKNOWN":
                    state = "WAIT - SHOW PALM"
                elapsed, prev = min(now-prev, .12), now
                for _ in range(max(1, round(elapsed/model.opt.timestep))):
                    arm.step(scale)
                renderer.update_scene(data, camera=view)
                sim = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
                cv2.polylines(frame, [outer], True, (0,220,255), 2, cv2.LINE_AA)
                cv2.polylines(frame, [inner], True, (35,65,245), 2, cv2.LINE_AA)
                for c in centers:
                    cv2.circle(frame, c, 8, (40,245,90), -1, cv2.LINE_AA)
                    cv2.circle(frame, c, 9, (20,30,20), 2, cv2.LINE_AA)
                panel = np.full((480,380,3), 29, np.uint8)
                panel[40:360] = sim
                def line(text, row, color=(235,235,235), size=.63):
                    cv2.putText(panel, text, (13,row), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)
                line("OMX-F  |  SIMULATION",27)
                line(f"{state}   {scale:.0%}",390, (80,200,255), .8)
                line("Yellow: slow   Red: stop",427)
                line("Green dot: palm center     Esc: close",458,size=.52)
                cv2.imshow(WINDOW, np.hstack((frame,panel)))
                if state != last_state:
                    print(f"DEMO {state} scale={scale:.2f}",flush=True)
                    last_state = state
                key = cv2.waitKey(1) & 255
                if key in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
