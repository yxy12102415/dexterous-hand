#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-/data/projects/dexterous-hand}"

if command -v prime-select >/dev/null 2>&1 && [[ "$(prime-select query 2>/dev/null)" == "nvidia" ]]; then
  echo "[stage1] NVIDIA desktop mode detected"
  exec "${REPO_ROOT}/bottle_cap_sim/scripts/launch_isaac_stage1_full_gui.sh" "$@"
fi

echo "[stage1] PRIME on-demand mode detected; GUI may flicker on a hybrid-GPU display" >&2
exec env \
  __NV_PRIME_RENDER_OFFLOAD=1 \
  __NV_PRIME_RENDER_OFFLOAD_PROVIDER=NVIDIA-G0 \
  __GLX_VENDOR_LIBRARY_NAME=nvidia \
  __VK_LAYER_NV_optimus=NVIDIA_only \
  VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
  "${REPO_ROOT}/bottle_cap_sim/scripts/launch_isaac_stage1_full_gui.sh" \
  "$@"
