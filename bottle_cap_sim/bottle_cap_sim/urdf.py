"""URDF helpers for the AR5 + L25 workstation asset."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET


@dataclass(frozen=True)
class JointLimit:
    """Joint metadata needed by the low-dimensional action mapper."""

    name: str
    lower: float
    upper: float
    effort: float
    velocity: float
    mimic_joint: str | None = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0

    @property
    def is_mimic(self) -> bool:
        return self.mimic_joint is not None


def load_l25_hand_joints(urdf_path: str | Path, side: str = "left") -> list[JointLimit]:
    """Load movable L25 hand joints from the combined workstation URDF.

    Args:
        urdf_path: Path to ``AR5_L25_workstation.urdf``.
        side: ``"left"`` for ``lh_`` joints or ``"right"`` for ``rh_`` joints.

    Returns:
        Joint limits in URDF order.
    """

    prefix = {"left": "lh_", "right": "rh_"}[side]
    root = ET.parse(urdf_path).getroot()
    joints: list[JointLimit] = []

    for joint in root.findall("joint"):
        name = joint.attrib.get("name", "")
        if not name.startswith(prefix) or joint.attrib.get("type") == "fixed":
            continue

        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"Joint {name!r} is missing a <limit> tag")

        mimic = joint.find("mimic")
        joints.append(
            JointLimit(
                name=name,
                lower=float(limit.attrib["lower"]),
                upper=float(limit.attrib["upper"]),
                effort=float(limit.attrib["effort"]),
                velocity=float(limit.attrib["velocity"]),
                mimic_joint=None if mimic is None else mimic.attrib["joint"],
                mimic_multiplier=1.0 if mimic is None else float(mimic.attrib.get("multiplier", 1.0)),
                mimic_offset=0.0 if mimic is None else float(mimic.attrib.get("offset", 0.0)),
            )
        )

    if len(joints) != 21:
        raise ValueError(f"Expected 21 {prefix} L25 joints, got {len(joints)}")

    return joints
