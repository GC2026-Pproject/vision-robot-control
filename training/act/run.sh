#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: bash training/act/run.sh {check|check-data|train|resume|logs} [run-name]"
  echo "New run options: STEPS=20000 BATCH_SIZE=8 SAVE_FREQ=2000 NUM_WORKERS=2"
}
case ${1:-} in
  check|check-data|train|resume|logs) mode=$1 ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
run=${2:-box-o}
if (( $# > 2 )) || ! [[ $run =~ ^[a-zA-Z0-9][a-zA-Z0-9_-]{0,47}$ ]]; then
  echo "Use a run name of 1–48 letters, digits, underscores or hyphens." >&2
  exit 2
fi
root=$(cd "$(dirname "$0")/../.." && pwd -P)
data="$root/datasets/omx_f_box_to_o_return"
out="$root/outputs/act"
log="$out/logs/$run.log"
name="omx-act-$run"
if [[ $mode == logs ]]; then
  exec tail -n 50 -F "$log"
fi
[[ -s "$data/meta/info.json" ]] || { echo "Missing $data/meta/info.json" >&2; exit 1; }
mkdir -p "$out/logs" "$out/.cache"
image="omx-act-training:cyclo-v1"
docker build -t "$image" "$root/training/act"
opts=(--rm --user "$(id -u):$(id -g)" --shm-size=2g
      -v "$data:/data:ro" -v "$out:/out" -v "$out/.cache:/cache")
if [[ $mode == check-data ]]; then
  exec docker run "${opts[@]}" "$image" /work/check.py --device cpu
fi
# Docker's vendor selection for --gpus all can ask for an AMD CDI spec on an NVIDIA host.
# Probe CUDA with the same image and user before submitting a detached training run.
probe=("$image" -c 'import sys, torch; sys.exit(0 if torch.cuda.is_available() else "PyTorch cannot access CUDA")')
if cdi_error=$(docker run "${opts[@]}" --device=nvidia.com/gpu=all "${probe[@]}" 2>&1); then
  opts+=(--device=nvidia.com/gpu=all)
elif runtime_error=$(docker run "${opts[@]}" --gpus all "${probe[@]}" 2>&1); then
  opts+=(--gpus all)
else
  printf 'NVIDIA CDI (--device=nvidia.com/gpu=all): %s\nDocker GPU runtime (--gpus all): %s\n' \
    "$cdi_error" "$runtime_error" >&2
  echo "On the GPU host, inspect: nvidia-ctk --debug cdi list" >&2
  exit 1
fi
if [[ $mode == check ]]; then
  exec docker run "${opts[@]}" "$image" /work/check.py --device cuda
fi

config="/out/$run/checkpoints/last/pretrained_model/train_config.json"
if [[ $mode == resume ]]; then
  [[ -s "$out/$run/checkpoints/last/pretrained_model/train_config.json" ]] || {
    echo "No saved checkpoint for $run. Check the run name and its log." >&2; exit 1;
  }
  args=("--config_path=$config" --resume=true)
else
  [[ ! -e "$out/$run" ]] || { echo "$out/$run exists. Use resume or a new run name." >&2; exit 1; }
  steps=${STEPS:-20000}
  batch=${BATCH_SIZE:-8}
  save=${SAVE_FREQ:-2000}
  workers=${NUM_WORKERS:-2}
  for value in "$steps" "$batch" "$save"; do
    [[ $value =~ ^[1-9][0-9]*$ ]] || { echo "STEPS, BATCH_SIZE and SAVE_FREQ must be positive integers." >&2; exit 2; }
  done
  [[ $workers =~ ^(0|[1-9][0-9]*)$ ]] || { echo "NUM_WORKERS must be a nonnegative integer." >&2; exit 2; }
  args=(--dataset.repo_id=omx_team/omx_f_box_to_o_return --dataset.root=/data --dataset.video_backend=pyav
        --policy.type=act --policy.device=cuda --policy.push_to_hub=false --wandb.enable=false
        --eval_freq=0 --log_freq=50 "--output_dir=/out/$run" "--steps=$steps"
        "--batch_size=$batch" "--save_freq=$save" "--num_workers=$workers")
fi
# Detached from the editor and SSH. The log survives automatic container removal.
# The GPU guard also prevents LeRobot's automatic fallback to CPU.
docker run -d --name "$name" "${opts[@]}" --entrypoint bash "$image" -c '
  set -o pipefail
  logfile=$1
  shift
  {
    date -u
    python3 -c "import torch, sys; sys.exit(0 if torch.cuda.is_available() else \"CUDA unavailable in container\")" &&
      python3 -m lerobot.scripts.train "$@"
    code=$?
    echo "ACT exit code $code"
    exit "$code"
  } 2>&1 | tee -a "$logfile"
' act "/out/logs/$run.log" "${args[@]}"
echo "Submitted $name. Follow progress: bash training/act/run.sh logs $run"
