#!/usr/bin/env bash
# pi0.5 LoRA fine-tune for GenkiArm.
#
# Uses the low-host-RAM loader by default: the stock pi05 loader materialises
# the 14 GB fp32 checkpoint twice and is OOM-killed on a 15 GB host.  The
# low-memory loader builds on meta, streams tensors, and runs in about 10 s on
# the RTX 4060 Ti with ~9.2 GB VRAM for the base model.
#
# Local:  PI05_STEPS=500 PI05_CGROUP=1 bash python/train_pi05_lora.sh
# Cloud:  PI05_STEPS=5000 PI05_CGROUP=0 bash python/train_pi05_lora.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PI05_TRAIN_BIN:-/home/chen/anaconda3/envs/pi05/bin/lerobot-train}"
PYTHON="${PI05_PYTHON:-/home/chen/anaconda3/envs/pi05/bin/python}"
BASE="${PI05_BASE:-$ROOT/teaching_recordings/pi05_base}"
TOKENIZER="${PI05_TOKENIZER:-$ROOT/teaching_recordings/pi05_tokenizer}"
POLICY="${PI05_POLICY:-$ROOT/teaching_recordings/pi05_base_local}"
DATASET="${PI05_DATASET:-$ROOT/teaching_recordings/lerobot-teleop-curated-20261206}"
OUTPUT="${PI05_OUTPUT:-$ROOT/teaching_recordings/pi05-lora-genkiarm}"
STEPS="${PI05_STEPS:-1000}"
BATCH="${PI05_BATCH:-1}"
LORA_R="${PI05_LORA_R:-16}"
LORA_ALPHA="${PI05_LORA_ALPHA:-32}"
OPTIMIZER_LR="${PI05_OPTIMIZER_LR:-2.5e-5}"
EVAL_STEPS="${PI05_EVAL_STEPS:-0}"
LOWMEM="${PI05_LOWMEM:-1}"
CGROUP="${PI05_CGROUP:-1}"

if [ ! -f "$POLICY/model.safetensors" ]; then
  "$PYTHON" "$ROOT/python/prepare_pi05_local_checkpoint.py" \
    --base "$BASE" --tokenizer "$TOKENIZER" --output "$POLICY"
fi

AVAILABLE_GB="$(free -g | awk 'NR==2{print $7}')"
if [ "${AVAILABLE_GB:-0}" -lt 16 ]; then
  echo "WARNING: only ${AVAILABLE_GB} GB RAM available; use the cgroup wrapper and close memory-heavy apps." >&2
fi

export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1

if [ "$LOWMEM" = "1" ]; then
  CMD=("$PYTHON" "$ROOT/python/train_pi05_lowmem.py")
else
  CMD=("$PY")
fi

ARGS=(
  --policy.path="$POLICY"
  --policy.device=cuda
  --policy.dtype=bfloat16
  --policy.gradient_checkpointing=true
  --policy.freeze_vision_encoder=true
  --policy.train_expert_only=true
  --policy.empty_cameras=1
  --policy.use_amp=false
  --policy.compile_model=false
  --policy.push_to_hub=false
  --accelerator.mixed_precision=bf16
  --dataset.repo_id=local/genkiarm
  --dataset.root="$DATASET"
  --dataset.video_backend=pyav
  --dataset.eval_split=0.1
  --rename_map='{"observation.images.front":"observation.images.base_0_rgb","observation.images.wrist":"observation.images.left_wrist_0_rgb"}'
  --peft.method_type=LORA
  --peft.r="$LORA_R"
  --peft.lora_alpha="$LORA_ALPHA"
  --policy.optimizer_lr="$OPTIMIZER_LR"
  --batch_size="$BATCH"
  --num_workers=0
  --steps="$STEPS"
  --save_freq=500
  --log_freq=10
  --eval_steps="$EVAL_STEPS"
  --trackio.enable=false
  --output_dir="$OUTPUT"
)

if [ "$CGROUP" = "1" ] && command -v systemd-run >/dev/null 2>&1 && systemctl --user show-environment >/dev/null 2>&1; then
  exec systemd-run --user --scope \
    -p MemoryMax="${PI05_MEM_MAX:-14G}" -p MemorySwapMax="${PI05_SWAP_MAX:-4G}" \
    -- "${CMD[@]}" "${ARGS[@]}"
else
  exec "${CMD[@]}" "${ARGS[@]}"
fi
