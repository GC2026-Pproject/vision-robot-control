"""Read the recorded episodes and run one ACT forward pass without updating weights."""
import argparse
import json
from pathlib import Path

import torch
from torch.utils.data import default_collate

from lerobot.configs.default import DatasetConfig
from lerobot.configs.train import TrainPipelineConfig
from lerobot.datasets.factory import make_dataset
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.factory import make_policy

DATA = Path("/data")
CAMERA = "observation.images.camera1"
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]


def check(device):
    if device == "cuda":
        if not torch.cuda.is_available():
            raise RuntimeError("Docker cannot see CUDA. Check nvidia-smi and NVIDIA Container Toolkit on the GPU host.")
        print(f"CUDA: {torch.cuda.get_device_name(0)} / PyTorch {torch.__version__}")
    torch.set_num_threads(2)
    meta = json.loads((DATA / "meta/info.json").read_text())
    if meta["codebase_version"] != "v2.1" or meta["robot_type"] != "omx_f":
        raise ValueError("Expected the Cyclo OMX-F LeRobot v2.1 dataset")
    for key in ("observation.state", "action"):
        if meta["features"][key]["names"] != JOINTS:
            raise ValueError(f"Unexpected joint order in {key}")

    cfg = TrainPipelineConfig(
        dataset=DatasetConfig(repo_id="omx_team/omx_f_box_to_o_return", root=str(DATA), video_backend="pyav"),
        policy=ACTConfig(device=device, push_to_hub=False, pretrained_backbone_weights=None),
    )
    ds = make_dataset(cfg)
    if (ds.num_episodes, ds.num_frames, ds.fps) != (meta["total_episodes"], meta["total_frames"], meta["fps"]):
        raise ValueError("Loaded data disagrees with meta/info.json")
    first = ds[0]
    for ep in range(ds.num_episodes):
        start = int(ds.episode_data_index["from"][ep])
        end = int(ds.episode_data_index["to"][ep]) - 1
        for idx in (start, end):
            sample = ds[idx]
            if (int(sample["episode_index"]) != ep or tuple(sample[CAMERA].shape) != (3, 480, 640)
                    or tuple(sample["observation.state"].shape) != (6,)
                    or tuple(sample["action"].shape) != (cfg.policy.chunk_size, 6)):
                raise ValueError(f"Unexpected sample at episode {ep}, frame {idx}")
    policy = make_policy(cfg=cfg.policy, ds_meta=ds.meta).eval()
    batch = {k: v.to(device) for k, v in default_collate([first]).items() if isinstance(v, torch.Tensor)}
    with torch.no_grad():
        loss, _ = policy.forward(batch)
    if not torch.isfinite(loss).item():
        raise ValueError("Non-finite result in the ACT forward pass")
    print(f"OK: {ds.num_episodes} episodes, {ds.num_frames} frames, {ds.fps} fps; "
          f"first/last image of every episode decoded, ACT forward on {device}, no weight update.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    check(parser.parse_args().device)
