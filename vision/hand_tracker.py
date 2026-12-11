"""MediaPipe CPU hand landmarks with measured Astra depth."""

from dataclasses import dataclass, field
import hashlib
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

import cv2
import numpy as np

from geometry import backproject_pixels, transform_points


MODEL = Path(__file__).resolve().parent / "models" / "hand_landmarker.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
MODEL_SHA256 = "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1"
FINGERTIP_IDS = (4, 8, 12, 16, 20)
PALM_INDICES = (0, 1, 5, 9, 13, 17)


def prepare_model():
    if MODEL.is_file() and hashlib.sha256(MODEL.read_bytes()).hexdigest() == MODEL_SHA256:
        return MODEL
    with urlopen(MODEL_URL, timeout=45) as response:
        content = response.read()
    if hashlib.sha256(content).hexdigest() != MODEL_SHA256:
        raise ValueError("Unexpected MediaPipe model checksum")
    MODEL.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=MODEL.parent, delete=False) as temporary:
        temporary.write(content)
    path = Path(temporary.name)
    try:
        path.replace(MODEL)
    finally:
        path.unlink(missing_ok=True)
    return MODEL


@dataclass
class Hand:
    landmarks_px: np.ndarray
    points_cam_m: np.ndarray
    points_base_m: np.ndarray
    valid_indices: np.ndarray
    missing_depth: dict = field(default_factory=dict)


def landmark_depths(depth_mm, pixels, *, reasons=None):
    """Use a local foreground depth for fingers, with palm-based rejection."""
    samples = np.full(len(pixels), np.nan)
    height, width = depth_mm.shape
    for index, (u, v) in enumerate(np.rint(pixels).astype(int)):
        if not (0 <= u < width and 0 <= v < height):
            if reasons is not None:
                reasons[index] = "화면 밖"
            continue
        window = depth_mm[max(0, v - 3):v + 4, max(0, u - 3):u + 4]
        ordered = np.sort(window[(window >= 550) & (window <= 3000)])
        if ordered.size:
            rank = ordered.size // 2 if index in PALM_INDICES else round(0.15 * (ordered.size - 1))
            samples[index] = ordered[rank]
        elif reasons is not None:
            nonzero = window[window > 0]
            if nonzero.size:
                reasons[index] = f"유효 범위 밖({nonzero.min()}~{nonzero.max()}mm)"
            else:
                reasons[index] = "주변 깊이 픽셀 없음"
    palm = samples[list(PALM_INDICES)]
    palm = palm[np.isfinite(palm)]
    if palm.size:
        rejected = np.abs(samples - np.median(palm)) > 140
        if reasons is not None:
            for index in np.flatnonzero(rejected):
                reasons[int(index)] = "손바닥 기준 깊이와 140mm 초과 차이"
        samples[rejected] = np.nan
    return samples / 1000


def fingertip_depths(depth_mm, pixels, *, reasons):
    """Sample the selected hand points. Reject isolated speckles and unsupported edges."""
    samples = np.full(len(pixels), np.nan)
    height, width = depth_mm.shape
    for index, uv in enumerate(pixels):
        if not np.isfinite(uv).all() or (uv < 0).any() or (uv >= [width, height]).any():
            reasons[index] = "화면 밖"
            continue
        u, v = np.rint(uv).astype(int)
        patch = depth_mm[max(0, v-3):v+4, max(0, u-3):u+4]
        values = np.sort(patch[(patch >= 550) & (patch <= 3000)].astype(float))
        # Near a silhouette the background may occupy most of the window.
        # Look for the closest locally supported surface, with a sample near the tip.
        center = depth_mm[max(0, v-1):v+2, max(0, u-1):u+2].astype(float)
        if values.size >= 4:
            clusters = np.flatnonzero(values[3:] - values[:-3] <= 24)
            if clusters.size:
                front = values[clusters[0]]
                near = center[(center >= front) & (center <= front + 24)]
                if near.size:
                    samples[index] = np.median(near) / 1000
                    continue
        reasons[index] = "손끝 깊이 확인 대기"
    return samples


class HandTracker:
    def __init__(self, num_hands=1):
        import mediapipe as mp

        if not MODEL.is_file():
            raise FileNotFoundError("Missing model. Run python hand_tracker.py first.")
        options = mp.tasks.vision.HandLandmarkerOptions(
            # Loading bytes also works for clones under paths with non-ASCII characters.
            base_options=mp.tasks.BaseOptions(model_asset_buffer=MODEL.read_bytes(),
                                             delegate=mp.tasks.BaseOptions.Delegate.CPU),
            running_mode=mp.tasks.vision.RunningMode.VIDEO,
            num_hands=num_hands,
        )
        self.detector = mp.tasks.vision.HandLandmarker.create_from_options(options)
        self.mp = mp
        self.last_timestamp_ms = -1

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.detector.close()

    def detect(self, color, depth_mm, intrinsics, base_from_camera, monotonic_ns):
        pixels = self.detect_pixels(color, monotonic_ns)
        return self.attach_depth(pixels, depth_mm, intrinsics, base_from_camera)

    def detect_pixels(self, color, monotonic_ns):
        timestamp = max(monotonic_ns // 1_000_000, self.last_timestamp_ms + 1)
        self.last_timestamp_ms = timestamp
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB,
                              data=cv2.cvtColor(color, cv2.COLOR_BGR2RGB))
        result = self.detector.detect_for_video(image, timestamp)
        height, width = color.shape[:2]
        return [np.array([(p.x * width, p.y * height) for p in landmarks])
                for landmarks in result.hand_landmarks]

    @staticmethod
    def attach_depth(detections, depth_mm, intrinsics, base_from_camera, *, fingertips_only=False, include_palm=False):
        hands = []
        for pixels in detections:
            reasons = {}
            if fingertips_only:
                indices = FINGERTIP_IDS + ((0, 5, 9, 13, 17) if include_palm else ())
                pixels = pixels[list(indices)]
                depths = fingertip_depths(depth_mm, pixels, reasons=reasons)
            else:
                depths = landmark_depths(depth_mm, pixels, reasons=reasons)
            valid = np.flatnonzero(np.isfinite(depths))
            points = backproject_pixels(pixels[valid], depths[valid], intrinsics)
            hands.append(Hand(pixels, points, transform_points(base_from_camera, points), valid, reasons))
        return hands


if __name__ == "__main__":
    print(prepare_model())
