#!/usr/bin/env python3
"""Print L25 active and mimic joints from the workstation URDF."""

from __future__ import annotations

import argparse
from pathlib import Path

from bottle_cap_sim import load_l25_hand_joints


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--urdf",
        type=Path,
        default=Path("AR5_L25_workstation_urdf/urdf/AR5_L25_workstation.urdf"),
    )
    parser.add_argument("--side", choices=("left", "right"), default="left")
    args = parser.parse_args()

    joints = load_l25_hand_joints(args.urdf, side=args.side)
    active = [joint for joint in joints if not joint.is_mimic]
    mimic = [joint for joint in joints if joint.is_mimic]

    print(f"{args.side} hand: {len(active)} active joints, {len(mimic)} mimic joints")
    print("\nActive joints:")
    for joint in active:
        print(
            f"  {joint.name:24s} lower={joint.lower: .3f} upper={joint.upper: .3f} "
            f"effort={joint.effort:g} velocity={joint.velocity:g}"
        )

    print("\nMimic joints:")
    for joint in mimic:
        print(
            f"  {joint.name:24s} <- {joint.mimic_joint} * "
            f"{joint.mimic_multiplier:g} + {joint.mimic_offset:g}"
        )


if __name__ == "__main__":
    main()
