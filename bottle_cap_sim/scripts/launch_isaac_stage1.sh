#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-/data/projects/dexterous-hand}"
SCRIPT="${REPO_ROOT}/bottle_cap_sim/scripts/run_isaac_stage1.py"
SAVE_USD="${SAVE_USD:-${REPO_ROOT}/bottle_cap_sim/out/stage1.usd}"

if [[ -x "${REPO_ROOT}/.venv_isaacsim45/bin/python" ]]; then
  exec env OMNI_KIT_ACCEPT_EULA="${OMNI_KIT_ACCEPT_EULA:-YES}" \
    PYTHONUNBUFFERED=1 \
    "${REPO_ROOT}/.venv_isaacsim45/bin/python" "${SCRIPT}" \
    --repo-root "${REPO_ROOT}" --save-usd "${SAVE_USD}" "$@"
fi

if command -v isaacsim >/dev/null 2>&1; then
  exec isaacsim --python "${SCRIPT}" --repo-root "${REPO_ROOT}" --save-usd "${SAVE_USD}" "$@"
fi

candidate_python_sh=(
  "${ISAAC_SIM_ROOT:-}/python.sh"
  "${HOME}/isaac-sim/python.sh"
  "${HOME}/.local/share/ov/pkg/isaac-sim/python.sh"
  "${HOME}/.local/share/ov/pkg/isaac_sim/python.sh"
  "/opt/isaac-sim/python.sh"
  "/opt/nvidia/isaac-sim/python.sh"
)

for python_sh in "${candidate_python_sh[@]}"; do
  if [[ -n "${python_sh}" && -x "${python_sh}" ]]; then
    exec "${python_sh}" "${SCRIPT}" --repo-root "${REPO_ROOT}" --save-usd "${SAVE_USD}" "$@"
  fi
done

cat >&2 <<EOF
Could not find Isaac Sim.

Tried:
  - ${REPO_ROOT}/.venv_isaacsim45/bin/python
  - isaacsim from PATH
  - \$ISAAC_SIM_ROOT/python.sh
  - ~/isaac-sim/python.sh
  - ~/.local/share/ov/pkg/isaac-sim/python.sh
  - /opt/isaac-sim/python.sh
  - /opt/nvidia/isaac-sim/python.sh

Set ISAAC_SIM_ROOT to your Isaac Sim install directory, then rerun:

  ISAAC_SIM_ROOT=/real/path/to/isaac-sim \\
    ${REPO_ROOT}/bottle_cap_sim/scripts/launch_isaac_stage1.sh
EOF

exit 1
