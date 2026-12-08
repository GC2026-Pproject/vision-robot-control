"""Read real Astra updates on the same PC without issuing robot commands."""

import argparse
import asyncio
import json
from pathlib import Path
import sys
import time


async def read_updates(vision_args, max_age_ms):
    stream_script = Path(__file__).resolve().parents[1] / "stream.py"
    process = await asyncio.create_subprocess_exec(
        sys.executable, "-u", str(stream_script), *vision_args, stdout=asyncio.subprocess.PIPE,
    )
    unavailable = None
    last_counter = -1
    try:
        while True:
            try:
                line = await asyncio.wait_for(process.stdout.readline(), timeout=max_age_ms / 1000)
            except TimeoutError:
                if unavailable != "timeout":
                    print("unavailable (waiting for a fresh vision result)", flush=True)
                unavailable = "timeout"
                continue
            if not line:
                return_code = await process.wait()
                print(f"unavailable (vision stream closed, exit {return_code})", flush=True)
                return return_code

            result = json.loads(line)
            age_ms = (time.monotonic_ns() - result["timestamp_monotonic_ns"]) / 1e6
            status = result["status"]
            if result["schema_version"] != 1 or not (0 <= age_ms <= max_age_ms):
                status = "invalid_or_stale"
            if result["seq"] <= last_counter:
                status = "repeated_record"
            last_counter = result["seq"]
            if status != "ok":
                if status != unavailable:
                    print(f"unavailable ({status})", flush=True)
                unavailable = status
                continue
            unavailable = None
            points = [landmark["xyz_m"] for landmark in result["landmarks"]]
            gap_m = result["distance_m"]
            # The ACT adapter can consume points and frame. This example only prints.
            print(f'{result["seq"]}: {result["coordinate_frame"]}, {len(points)} 3D points, '
                  f'gap_m={gap_m}, age_ms={age_ms:.1f}', flush=True)
    finally:
        if process.returncode is None:
            try:
                process.terminate()
            except ProcessLookupError:
                pass
            await process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     epilog="Additional options are passed to stream.py.")
    parser.add_argument("--max-age-ms", type=int, default=500)
    args, vision_args = parser.parse_known_args()
    if args.max_age_ms <= 0:
        parser.error("Expected --max-age-ms > 0")
    try:
        return asyncio.run(read_updates(vision_args, args.max_age_ms))
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
