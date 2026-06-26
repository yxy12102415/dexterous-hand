#!/usr/bin/env python3
"""Run the phase-1 bottle-cap environment contract without Isaac Sim."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from bottle_cap_sim.stage1_env import LinkerBottleCapStage1Env, Stage1EnvConfig


def main() -> None:
    env = LinkerBottleCapStage1Env(
        Stage1EnvConfig(
            urdf_path=Path("AR5_L25_workstation_urdf/urdf/AR5_L25_workstation.urdf"),
            side="left",
        )
    )
    obs, info = env.reset(seed=1)
    print("obs_shape", obs["state"].shape)
    print("action_shape", env.action_shape)
    print("active_joints", len(info["active_joint_names"]))

    action = np.array([0.8, 0.7, 0.9, 0.9, 0.8, 0.7, 0.5, 1.0], dtype=np.float32)
    total_reward = 0.0
    done = False
    info = {}
    for _ in range(80):
        obs, reward, done, _, info = env.step(action)
        total_reward += reward
        if done:
            break

    print("done", done)
    print("success", info.get("success"))
    print("cap_angle", round(float(obs["state"][-7]), 4))
    print("cap_turns", round(float(info.get("cap_turns", 0.0)), 4))
    print("cap_lift", round(float(info.get("cap_lift", 0.0)), 4))
    print("cap_tilt", round(float(info.get("cap_tilt", 0.0)), 4))
    print("bottle_corotation", round(float(info.get("bottle_corotation", 0.0)), 4))
    print("total_reward", round(float(total_reward), 4))


if __name__ == "__main__":
    main()
