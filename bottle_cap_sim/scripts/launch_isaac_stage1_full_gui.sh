#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-/data/projects/dexterous-hand}"
EXPERIENCE="${EXPERIENCE:-${REPO_ROOT}/bottle_cap_sim/apps/stage1_gui.kit}"
SAVE_USD="${SAVE_USD:-${REPO_ROOT}/bottle_cap_sim/out/stage1_full_gui.usd}"

exec "${REPO_ROOT}/bottle_cap_sim/scripts/launch_isaac_stage1.sh" \
  --experience "${EXPERIENCE}" \
  --save-usd "${SAVE_USD}" \
  --no-disable-gui-wheel \
  "$@"
