"""Record short, ruler-referenced Astra hand measurements."""

from datetime import datetime, timezone
import json

import numpy as np


class HandBenchmark:
    def __init__(self, path):
        self.path = path
        self.started_ns = None
        self.target_cm = None
        self.frames = 0
        self.hand_frames = 0
        self.distances_cm = []
        self.status = "1/2/3 record 10/20/30 cm | SPACE freeze | R reset | Q quit"

    def start(self, target_cm, timestamp_ns):
        self.started_ns = timestamp_ns + 2_000_000_000
        self.target_cm = target_cm
        self.frames = 0
        self.hand_frames = 0
        self.distances_cm = []
        self.status = f"Get ready at {target_cm} cm | recording starts in 2 s"

    def reset(self):
        self.started_ns = None
        self.status = "1/2/3 record 10/20/30 cm | SPACE freeze | R reset | Q quit"

    def update(self, timestamp_ns, hand_detected, distance_cm):
        if self.started_ns is None:
            return
        elapsed = (timestamp_ns - self.started_ns) / 1_000_000_000
        if elapsed < 0:
            return
        if elapsed < 3:
            self.frames += 1
            self.hand_frames += int(hand_detected)
            if distance_cm is not None:
                self.distances_cm.append(distance_cm)
            self.status = f"Recording {self.target_cm} cm | hold the index fingertip still | {3-elapsed:.1f} s"
            return
        self.started_ns = None
        distances = np.asarray(self.distances_cm)
        record = {
            "time_utc": datetime.now(timezone.utc).isoformat(),
            "reference_cm": self.target_cm,
            "frames": self.frames,
            "hand_detected_frames": self.hand_frames,
            "valid_fingertip_depth_frames": int(distances.size),
            "median_distance_cm": None,
            "median_absolute_error_cm": None,
            "distance_iqr_cm": None,
        }
        if distances.size:
            record["median_distance_cm"] = round(float(np.median(distances)), 3)
            record["median_absolute_error_cm"] = round(float(np.median(np.abs(distances - self.target_cm))), 3)
            record["distance_iqr_cm"] = round(float(np.ptp(np.percentile(distances, [25, 75]))), 3)
        with self.path.open("a", encoding="utf-8") as log:
            log.write(json.dumps(record) + "\n")
        median = record["median_distance_cm"]
        result = f"median {median:.2f} cm" if median is not None else "no fingertip depth"
        self.status = (f"Saved {self.target_cm} cm | {result} | hand {self.hand_frames}/{self.frames}"
                       f" | depth {distances.size}/{self.frames}")
        print(self.status, flush=True)
