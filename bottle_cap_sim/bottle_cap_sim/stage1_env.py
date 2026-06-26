"""Gym-like phase-1 environment scaffold for the bottle-cap task.

The class in this file is not a substitute for Isaac physics. It is a small,
deterministic harness that keeps the observation/action/reward contract
executable on machines where Isaac Sim is not installed.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .action_mapping import ACTION_NAMES, L25SynergyActionMapper
from .reward import BottleCapRewardConfig, BottleCapRewardModel
from .urdf import load_l25_hand_joints


@dataclass(frozen=True)
class Stage1EnvConfig:
    urdf_path: Path
    side: str = "left"
    seed: int = 0
    max_episode_steps: int = 250
    thread_pitch: float = 0.0025
    max_cap_turns: float = 2.0


class LinkerBottleCapStage1Env:
    """Minimal executable contract for the future Isaac task."""

    metadata = {"render_modes": []}

    def __init__(self, config: Stage1EnvConfig):
        self.config = config
        self.rng = np.random.default_rng(config.seed)
        joints = load_l25_hand_joints(config.urdf_path, side=config.side)
        self.mapper = L25SynergyActionMapper.from_joints(joints)
        self.reward_model = BottleCapRewardModel(
            BottleCapRewardConfig(max_episode_steps=config.max_episode_steps)
        )
        self.step_count = 0
        self.cap_angle = 0.0
        self.cap_velocity = 0.0
        self.cap_lift = 0.0
        self.cap_tilt = 0.0
        self.bottle_corotation = 0.0
        self.last_targets = self.mapper.neutral_targets()

    @property
    def action_shape(self) -> tuple[int, ...]:
        return (len(ACTION_NAMES),)

    @property
    def observation_shape(self) -> tuple[int, ...]:
        return (len(self.mapper.active_joint_names) + 7,)

    def reset(self, seed: int | None = None) -> tuple[dict[str, np.ndarray], dict[str, object]]:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.step_count = 0
        self.cap_angle = 0.0
        self.cap_velocity = 0.0
        self.cap_lift = 0.0
        self.cap_tilt = 0.0
        self.bottle_corotation = 0.0
        self.last_targets = self.mapper.neutral_targets()
        self.reward_model.reset(self.cap_angle, self.cap_lift)
        return self._obs(), {"active_joint_names": self.mapper.active_joint_names}

    def step(
        self, action: np.ndarray
    ) -> tuple[dict[str, np.ndarray], float, bool, bool, dict[str, object]]:
        self.step_count += 1
        action = np.asarray(action, dtype=np.float32)
        targets, wrist_yaw_delta = self.mapper.map_action(action)
        self.last_targets = targets

        contact_count = self._estimate_contact_count(targets)
        slipped = contact_count < 1 and self.step_count > 20
        self._advance_toy_cap_dynamics(wrist_yaw_delta, contact_count)

        reward, done, reward_info = self.reward_model.step(
            cap_angle=self.cap_angle,
            cap_lift=self.cap_lift,
            cap_tilt=self.cap_tilt,
            bottle_corotation=self.bottle_corotation,
            contact_count=contact_count,
            slipped=slipped,
            action=action,
            step_count=self.step_count,
        )
        info: dict[str, object] = {
            **reward_info,
            "cap_lift": self.cap_lift,
            "cap_turns": self.cap_angle / (2.0 * np.pi),
            "cap_tilt": self.cap_tilt,
            "bottle_corotation": self.bottle_corotation,
            "contact_count": contact_count,
            "wrist_yaw_delta": wrist_yaw_delta,
            "joint_targets": targets,
        }
        return self._obs(), reward, done, False, info

    def _obs(self) -> dict[str, np.ndarray]:
        q = np.array(
            [self.last_targets[name] for name in self.mapper.active_joint_names],
            dtype=np.float32,
        )
        task = np.array(
            [
                self.cap_angle,
                self.cap_velocity,
                self.cap_lift,
                self.cap_tilt,
                self.bottle_corotation,
                float(self.step_count),
                1.0,
            ],
            dtype=np.float32,
        )
        return {"state": np.concatenate([q, task])}

    def _estimate_contact_count(self, targets: dict[str, float]) -> int:
        flex_joints = [name for name in targets if name.endswith(("_mcp", "_pip"))]
        flex_values = [targets[name] for name in flex_joints]
        return int(sum(value > 0.45 for value in flex_values))

    def _advance_toy_cap_dynamics(self, wrist_yaw_delta: float, contact_count: int) -> None:
        grip_factor = np.clip((contact_count - 1) / 5.0, 0.0, 1.0)
        self.cap_velocity = max(0.0, wrist_yaw_delta) * grip_factor * 12.0
        self.cap_angle += self.cap_velocity
        max_lift = self.config.thread_pitch * self.config.max_cap_turns
        self.cap_lift = min(self.cap_angle / (2.0 * np.pi) * self.config.thread_pitch, max_lift)
