"""Stream one JSON object per Astra RGB-D frame to stdout."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from astra_calibrate import depth_rays, open_pair, read_pair
from geometry import RGBDAlignment, load_extrinsic
from hand_tracker import HandTracker


def result_record(seq, frame_name, times, hands=(), reference=None, *, camera_error=False,
                  depth_present=True):
    stamp_ns, monotonic_ns = times
    hand_detected = None if camera_error else bool(hands)
    hand = hands[0] if hands else None
    landmarks = []
    distance_m = None
    if camera_error:
        status = "camera_error"
    elif not depth_present or (hand is not None and not len(hand.valid_indices)):
        status = "depth_unavailable"
    elif hand is None:
        status = "no_hand"
    else:
        status = "ok"
        landmarks = [
            {"id": int(index), "xyz_m": np.round(point, 6).tolist()}
            for index, point in zip(hand.valid_indices, hand.points_base_m, strict=True)
        ]
        if reference is not None:
            distance_m = round(float(np.min(np.linalg.norm(hand.points_base_m - reference, axis=1))), 6)
    return {
        "schema_version": 1,
        "seq": seq,
        "timestamp_unix_ns": stamp_ns,
        "timestamp_monotonic_ns": monotonic_ns,
        "status": status,
        "hand_detected": hand_detected,
        "coordinate_frame": frame_name,
        "landmarks": landmarks,
        "reference_point_m": reference,
        "distance_m": distance_m,
    }


def emit(record):
    print(json.dumps(record, allow_nan=False, separators=(",", ":")), flush=True)


def run(args):
    calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
    alignment = RGBDAlignment(calibration)
    extrinsic = load_extrinsic(args.base_transform) if args.base_transform else np.eye(4)
    frame_name = "omx_base" if args.base_transform else "astra_rgb_optical"
    seq = 0
    with ExitStack() as stack:
        tracker = stack.enter_context(HandTracker())
        try:
            cap, library, stream = stack.enter_context(open_pair())
        except (OSError, RuntimeError, cv2.error) as error:
            emit(result_record(seq, frame_name, (time.time_ns(), time.monotonic_ns()),
                               reference=args.reference_m, camera_error=True))
            print(error, file=sys.stderr)
            return 1
        if not np.allclose(depth_rays(library, stream), alignment.depth_rays, atol=1e-5):
            raise ValueError("Current depth projection differs from the saved calibration")
        while args.frames == 0 or seq < args.frames:
            try:
                color, depth = read_pair(cap, library, stream)
            except (OSError, RuntimeError, cv2.error) as error:
                emit(result_record(seq, frame_name, (time.time_ns(), time.monotonic_ns()),
                                   reference=args.reference_m, camera_error=True))
                print(error, file=sys.stderr)
                return 1
            times = time.time_ns(), time.monotonic_ns()
            color, aligned = alignment.apply(color, depth)
            hands = tracker.detect(color, aligned, alignment.intrinsics, extrinsic, times[1])
            emit(result_record(seq, frame_name, times, hands, args.reference_m,
                               depth_present=bool(aligned.any())))
            seq += 1
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", type=Path,
                        default=Path("output/astra_alignment/astra_rgbd_candidate.json"))
    parser.add_argument("--base-transform", type=Path)
    parser.add_argument("--reference-m", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="Optional fixed reference in the output coordinate frame (metres)")
    parser.add_argument("--frames", type=int, default=0, help="Exit after this many RGB-D pairs, 0 = continuous")
    args = parser.parse_args()
    if args.frames < 0 or (args.reference_m is not None and not np.isfinite(args.reference_m).all()):
        parser.error("Expected non-negative --frames and finite reference coordinates")
    try:
        return run(args)
    except KeyboardInterrupt:
        return 0
    except (ValueError, KeyError, RuntimeError, OSError, cv2.error) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
