# Isaac Sim Install Status

Date: 2026-06-23

## Installed In This Project

Virtual environment:

```text
/data/projects/dexterous-hand/.venv_isaacsim45
```

Installed Isaac Sim pip packages:

```text
isaacsim        4.5.0.0
isaacsim-app    4.5.0.0
isaacsim-asset  4.5.0.0
isaacsim-core   4.5.0.0
isaacsim-kernel 4.5.0.0
omniverse-kit   106.5.0.162521
```

EULA was accepted for command-line launches through:

```text
OMNI_KIT_ACCEPT_EULA=YES
```

## Current Blockers

The machine has an NVIDIA RTX 3070 Mobile GPU, but the NVIDIA proprietary/open
driver is not installed or loaded.

Current state:

```text
nvidia-smi: command not found
loaded GPU driver: nouveau
recommended Ubuntu driver: nvidia-driver-595-open
```

Isaac Sim also tried to download many Kit runtime extensions from the Omniverse
registry. The full offline cache package is:

```text
isaacsim-extscache-kit==4.5.0.0
size: about 2.5 GB
```

The network was too slow for this package during setup.

## Next Manual Step

Install the NVIDIA driver from a normal terminal where you can enter the sudo
password:

```bash
sudo apt update
sudo apt install nvidia-driver-595-open nvidia-utils-595
sudo reboot
```

After reboot:

```bash
nvidia-smi
cd /data/projects/dexterous-hand
bottle_cap_sim/scripts/launch_isaac_stage1.sh --headless
```

If Isaac still spends a long time syncing extensions, install the extension
cache when you have a stable network:

```bash
cd /data/projects/dexterous-hand
PIP_CACHE_DIR=/data/projects/dexterous-hand/.pip-cache \
  .venv_isaacsim45/bin/python -m pip install \
  isaacsim-extscache-kit==4.5.0.0 \
  --extra-index-url https://pypi.nvidia.com \
  --retries 50 --timeout 300 --no-deps
```
