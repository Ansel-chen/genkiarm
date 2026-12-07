#!/usr/bin/env bash
# pi0.5 LoRA fine-tune for GenkiArm.
#
# The local 16 GB GPU / 15 GB RAM machine can run the LoRA graph, but the stock
# pi05 loader materialises the 14 GB fp32 checkpoint twice during load and is
# OOM-killed here. Run this on a machine with >=24 GB VRAM and >=32 GB RAM
# (64 GB recommended); a 40 GB GPU is the comfortable target.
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

if [ ! -f "$POLICY/model.safetensors" ]; then
  "$PYTHON" "$ROOT/python/prepare_pi05_local_checkpoint.py" \
    --base "$BASE" --tokenizer "$TOKENIZER" --output "$POLICY"
fi

AVAILABLE_GB="$(free -g | awk 'NR==2{print $7}')"
if [ "${AVAILABLE_GB:-0}" -lt 24 ]; then
  echo "WARNING: only ${AVAILABLE_GB} GB RAM available; the stock pi0.5 loader needs roughly 30+ GB during load." >&2
fi

export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
exec "$PY" \
  --policy.path="$POLICY" \
  --policy.device=cuda \
  --policy.dtype=bfloat16 \
  --policy.gradient_checkpointing=true \
  --policy.freeze_vision_encoder=true \
  --policy.train_expert_only=true \
  --policy.empty_cameras=1 \
  --policy.use_amp=false \
  --policy.compile_model=false \
  --dataset.repo_id=local/genkiarm \
  --dataset.root="$DATASET" \
  --dataset.video_backend=pyav \
  --dataset.eval_split=0.1 \
  --rename_map='{"observation.images.front":"observation.images.base_0_rgb","observation.images.wrist":"observation.images.left_wrist_0_rgb"}' \
  --peft.method_type=LORA \
  --peft.r=16 \
  --peft.lora_alpha=32 \
  --batch_size="$BATCH" \
  --num_workers=0 \
  --steps="$STEPS" \
  --save_freq=500 \
  --log_freq=10 \
  --trackio.enable=false \
  --output_dir="$OUTPUT"
