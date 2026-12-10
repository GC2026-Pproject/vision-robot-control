"""ACT inference for the OMX-F model in the team's training container."""
import argparse
import base64
import hashlib
import io
import json
import math
from pathlib import Path
import sys
import time

import av
import numpy as np
from PIL import Image
import pyarrow.parquet as pq
import torch
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.act.modeling_act import ACTPolicy

CAMERA = "observation.images.camera1"
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]
WEIGHTS_SHA = "84c88c010e72748a76d382f85f548448f8ceb24c5e6506a454c4dcf69dc20675"


def recorded_observation(dataset, episode, frame):
    meta = json.loads((dataset / "meta/info.json").read_text())
    if meta["features"]["observation.state"]["names"] != JOINTS:
        raise ValueError("Unexpected joint order in the recording")
    if not 0 <= episode < meta["total_episodes"] or frame < 0:
        raise ValueError("Invalid episode or frame")
    keys = dict(episode_index=episode, episode_chunk=episode // meta["chunks_size"], video_key=CAMERA)
    table = pq.read_table(dataset / meta["data_path"].format(**keys),
                          columns=["frame_index", "episode_index", "observation.state"])
    if frame >= len(table) or table["frame_index"][frame].as_py() != frame or table["episode_index"][frame].as_py() != episode:
        raise ValueError(f"Frame {frame} missing from episode {episode}")
    with av.open(str(dataset / meta["video_path"].format(**keys))) as stream:
        for index, video_frame in enumerate(stream.decode(video=0)):
            if index == frame:
                return video_frame.to_ndarray(format="rgb24"), table["observation.state"][frame].as_py()
    raise ValueError(f"Video frame {frame} missing from episode {episode}")


def captured_observation(folder):
    obs = json.loads((folder / "live-observation.json").read_text())
    if not 0 <= obs["skew"] < 0.22:
        raise ValueError("Image and joint sample are too far apart")
    ticks = np.asarray(obs["ticks"], dtype=np.float32)
    with Image.open(folder / "live-start-astra.jpg") as image:
        rgb = np.array(image.convert("RGB"))
    return rgb, (ticks - 2048) * (math.tau / 4096)


def load_model(folder, device):
    if device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("PyTorch cannot access CUDA inside this container")
    with (folder / "model.safetensors").open("rb") as weights:
        if hashlib.file_digest(weights, "sha256").hexdigest() != WEIGHTS_SHA:
            raise ValueError("Expected the team's 20k ACT checkpoint; check the Git LFS download")
    config = PreTrainedConfig.from_pretrained(folder, local_files_only=True)
    config.device = device
    config.pretrained_backbone_weights = None
    model = ACTPolicy.from_pretrained(folder, config=config, strict=True, local_files_only=True)
    return model.to(device).eval()


def predict(model, device, image, state):
    state = torch.as_tensor(state, dtype=torch.float32)
    if image.shape != (480, 640, 3) or state.shape != (6,) or not torch.isfinite(state).all():
        raise ValueError("Expected 640x480 RGB and six finite joint angles")
    rgb = torch.from_numpy(image.copy()).permute(2, 0, 1).float().div_(255)
    inputs = {CAMERA: rgb[None].to(device), "observation.state": state[None].to(device)}
    if device == "cuda":
        torch.cuda.synchronize()
    started = time.perf_counter()
    with torch.inference_mode():
        chunk = model.predict_action_chunk(inputs)
    if chunk.device.type != device or tuple(chunk.shape) != (1, 100, 6) or not torch.isfinite(chunk).all().item():
        raise ValueError("Unexpected ACT output")
    elapsed_ms = 1000 * (time.perf_counter() - started)
    return chunk[0].tolist(), round(elapsed_ms, 1)


def reply(**fields):
    print("OMX " + json.dumps(fields, allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path("/model"))
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--dataset", type=Path, default=Path("/data"))
    source.add_argument("--observation", type=Path, help="Directory with a paired Astra JPEG and joint JSON")
    source.add_argument("--stream", action="store_true", help="Read one observation per line over SSH")
    parser.add_argument("--episode", type=int, default=0)
    parser.add_argument("--frame", type=int, default=0)
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    args = parser.parse_args()
    model = load_model(args.model, args.device)
    name = torch.cuda.get_device_name(0) if args.device == "cuda" else "CPU"
    if args.stream:
        reply(ready=True, device=args.device, name=name,
              chunk_size=model.config.chunk_size, n_action_steps=model.config.n_action_steps,
              temporal_ensemble_coeff=model.config.temporal_ensemble_coeff)
        for line in sys.stdin:
            request = json.loads(line)
            jpeg = base64.b64decode(request["jpeg"], validate=True)
            with Image.open(io.BytesIO(jpeg)) as frame:
                if frame.size != (640, 480):
                    raise ValueError("Expected a 640x480 Astra JPEG")
                rgb = np.array(frame.convert("RGB"))
            q = (np.asarray(request["ticks"], dtype=np.float32) - 2048) * (math.tau / 4096)
            actions, ms = predict(model, args.device, rgb, q)
            reply(seq=request["seq"], actions_rad=actions, forward_ms=ms)
        return
    if args.observation is None:
        print(f"Input: recorded episode {args.episode}, frame {args.frame}")
        image, state = recorded_observation(args.dataset, args.episode, args.frame)
    else:
        print(f"Input: paired capture from {args.observation}")
        image, state = captured_observation(args.observation)
    actions, ms = predict(model, args.device, image, state)
    print(f"device={args.device} ({name})  actions=[1, 100, 6]  forward_ms={ms}")
    print("first_action_rad=" + json.dumps(actions[0]))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError) as error:
        sys.exit(str(error))

