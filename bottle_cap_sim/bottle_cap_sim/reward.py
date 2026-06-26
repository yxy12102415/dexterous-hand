"""State reward for the stage-1 bottle-cap task."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class BottleCapRewardConfig:
    success_angle: float = 1.57
    success_lift: float = 0.005
    max_episode_steps: int = 250
    rotation_reward_scale: float = 6.0
    lift_reward_scale: float = 500.0
    contact_reward_scale: float = 0.25
    slip_penalty: float = 2.0
    tilt_penalty: float = 2.0
    corotation_penalty: float = 2.0
    tilt_threshold: float = 0.35
    corotation_threshold: float = 0.25
    action_penalty_scale: float = 0.01
    success_bonus: float = 10.0
    min_contact_count: int = 2


class BottleCapRewardModel:
    """Dense reward using simulator-readable state.

    This model is deliberately simple for phase 1. It assumes the simulator can
    report cap angle, contact count, slip/drop state, and policy action.
    """

    def __init__(self, config: BottleCapRewardConfig | None = None):
        self.config = config or BottleCapRewardConfig()
        self._last_cap_angle = 0.0
        self._last_cap_lift = 0.0

    def reset(self, cap_angle: float = 0.0, cap_lift: float = 0.0) -> None:
        self._last_cap_angle = float(cap_angle)
        self._last_cap_lift = float(cap_lift)

    def step(
        self,
        *,
        cap_angle: float,
        cap_lift: float = 0.0,
        cap_tilt: float = 0.0,
        bottle_corotation: float = 0.0,
        contact_count: int,
        slipped: bool,
        action: np.ndarray,
        step_count: int,
    ) -> tuple[float, bool, dict[str, float | bool]]:
        cap_angle = float(cap_angle)
        cap_lift = float(cap_lift)
        cap_tilt = float(cap_tilt)
        bottle_corotation = float(bottle_corotation)
        angle_delta = max(0.0, cap_angle - self._last_cap_angle)
        lift_delta = max(0.0, cap_lift - self._last_cap_lift)
        self._last_cap_angle = cap_angle
        self._last_cap_lift = cap_lift

        stable_contact = contact_count >= self.config.min_contact_count
        action_cost = float(np.mean(np.square(action)))
        success = (
            cap_angle >= self.config.success_angle
            and cap_lift >= self.config.success_lift
            and stable_contact
        )
        tilted = cap_tilt > self.config.tilt_threshold
        corotated = bottle_corotation > self.config.corotation_threshold
        timeout = step_count >= self.config.max_episode_steps
        done = bool(success or slipped or tilted or corotated or timeout)

        reward = self.config.rotation_reward_scale * angle_delta
        reward += self.config.lift_reward_scale * lift_delta
        reward += self.config.contact_reward_scale * min(contact_count, 5)
        reward -= self.config.action_penalty_scale * action_cost
        if slipped:
            reward -= self.config.slip_penalty
        if tilted:
            reward -= self.config.tilt_penalty
        if corotated:
            reward -= self.config.corotation_penalty
        if success:
            reward += self.config.success_bonus

        info = {
            "angle_delta": angle_delta,
            "lift_delta": lift_delta,
            "stable_contact": stable_contact,
            "success": success,
            "timeout": timeout,
            "slipped": slipped,
            "tilted": tilted,
            "corotated": corotated,
            "cap_tilt": cap_tilt,
            "bottle_corotation": bottle_corotation,
            "action_cost": action_cost,
        }
        return float(reward), done, info
