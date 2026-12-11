#!/usr/bin/env bash
# Source from the shell entrypoints; keep all new caches and assets in this module.
PERCEPTION_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PIP_CACHE_DIR="$PERCEPTION_ROOT/cache/pip"
export XDG_CACHE_HOME="$PERCEPTION_ROOT/cache"
export TORCH_HOME="$PERCEPTION_ROOT/cache/torch"
export HF_HOME="$PERCEPTION_ROOT/cache/huggingface"
export YOLO_CONFIG_DIR="$PERCEPTION_ROOT/cache/ultralytics"
export TMPDIR="$PERCEPTION_ROOT/tmp"
export OPENVINO_TELEMETRY_CONSENT=NO
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=2
mkdir -p "$PERCEPTION_ROOT"/{cache,tmp,models,log}
mkdir -p "$YOLO_CONFIG_DIR" "$XDG_CACHE_HOME/Ultralytics" "$TORCH_HOME" "$HF_HOME"
