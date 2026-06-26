"""Low-dimensional action mapping for the LinkerHand L25 bottle-cap task."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .urdf import JointLimit


ACTION_NAMES = (
    "thumb_opposition",
    "thumb_flex",
    "index_flex",
    "middle_flex",
    "ring_flex",
    "pinky_flex",
    "finger_spread",
    "wrist_yaw_delta",
)


@dataclass(frozen=True)
class L25SynergyActionMapper:
    """Map an 8D policy action to active L25 joint targets plus wrist yaw.

    The mapper intentionally keeps the first learning problem small. DIP joints
    are excluded because the URDF marks them as mimic joints.
    """

    joint_limits: tuple[JointLimit, ...]
    max_wrist_yaw_delta: float = 0.04

    @classmethod
    def from_joints(
        cls, joints: list[JointLimit], max_wrist_yaw_delta: float = 0.04
    ) -> "L25SynergyActionMapper":
        return cls(tuple(joints), max_wrist_yaw_delta=max_wrist_yaw_delta)

    @property
    def active_joints(self) -> tuple[JointLimit, ...]:
        return tuple(joint for joint in self.joint_limits if not joint.is_mimic)

    @property
    def active_joint_names(self) -> tuple[str, ...]:
        return tuple(joint.name for joint in self.active_joints)

    def neutral_targets(self) -> dict[str, float]:
        return {joint.name: joint.lower for joint in self.active_joints}

    def map_action(self, action: np.ndarray) -> tuple[dict[str, float], float]:
        """Return active joint position targets and wrist-yaw delta.

        Args:
            action: 8D vector in ``[-1, 1]`` using ``ACTION_NAMES`` order.
        """

        action = np.asarray(action, dtype=np.float32)
        if action.shape != (len(ACTION_NAMES),):
            raise ValueError(f"Expected action shape {(len(ACTION_NAMES),)}, got {action.shape}")

        action = np.clip(action, -1.0, 1.0)
        values = {name: float((action[i] + 1.0) * 0.5) for i, name in enumerate(ACTION_NAMES[:-1])}
        wrist_yaw_delta = float(action[-1] * self.max_wrist_yaw_delta)

        targets = self.neutral_targets()
        self._set_thumb_targets(targets, values["thumb_opposition"], values["thumb_flex"])
        self._set_finger_targets(targets, "index", values["index_flex"], values["finger_spread"])
        self._set_finger_targets(targets, "middle", values["middle_flex"], 0.0)
        self._set_finger_targets(targets, "ring", values["ring_flex"], -0.5 * values["finger_spread"])
        self._set_finger_targets(targets, "pinky", values["pinky_flex"], -values["finger_spread"])

        return targets, wrist_yaw_delta

    def _joint(self, targets: dict[str, float], suffix: str) -> str:
        matches = [name for name in targets if name.endswith(suffix)]
        if len(matches) != 1:
            raise KeyError(f"Expected one active joint ending with {suffix!r}, got {matches}")
        return matches[0]

    def _scaled(self, joint_name: str, fraction: float) -> float:
        joint = next(joint for joint in self.active_joints if joint.name == joint_name)
        fraction = float(np.clip(fraction, 0.0, 1.0))
        return joint.lower + fraction * (joint.upper - joint.lower)

    def _signed_scaled(self, joint_name: str, fraction: float) -> float:
        joint = next(joint for joint in self.active_joints if joint.name == joint_name)
        fraction = float(np.clip(fraction, -1.0, 1.0))
        center = 0.5 * (joint.lower + joint.upper)
        half_range = 0.5 * (joint.upper - joint.lower)
        return center + fraction * half_range

    def _set_thumb_targets(self, targets: dict[str, float], opposition: float, flex: float) -> None:
        roll = self._joint(targets, "thumb_cmc_roll")
        yaw = self._joint(targets, "thumb_cmc_yaw")
        pitch = self._joint(targets, "thumb_cmc_pitch")
        mcp = self._joint(targets, "thumb_mcp")

        targets[roll] = self._scaled(roll, 0.25 + 0.65 * opposition)
        targets[yaw] = self._scaled(yaw, 0.20 + 0.70 * opposition)
        targets[pitch] = self._scaled(pitch, 0.20 + 0.65 * flex)
        targets[mcp] = self._scaled(mcp, 0.10 + 0.85 * flex)

    def _set_finger_targets(
        self, targets: dict[str, float], finger: str, flex: float, spread: float
    ) -> None:
        roll = self._joint(targets, f"{finger}_mcp_roll")
        pitch = self._joint(targets, f"{finger}_mcp_pitch")
        pip = self._joint(targets, f"{finger}_pip")

        targets[roll] = self._signed_scaled(roll, 2.0 * spread - 1.0)
        targets[pitch] = self._scaled(pitch, 0.08 + 0.80 * flex)
        targets[pip] = self._scaled(pip, 0.10 + 0.85 * flex)
