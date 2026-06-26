# AR5 + LinkerHand L25 Dual-Arm Workstation URDF

This folder is a self-contained Isaac Gym asset for the dual AR5 workstation
with left and right LinkerHand L25 hands.

## Contents

```text
AR5_L25_workstation_urdf/
├── README.md
└── urdf/
    ├── AR5_L25_workstation.urdf
    └── meshes/
        ├── workstation.STL
        ├── ar5/
        │   ├── AR5_left_meshes/
        │   └── AR5_right_meshes/
        ├── l25_left/
        └── l25_right/
```

The generated URDF uses relative mesh paths only. The folder can be copied
without retaining the source `AR5_L6_workstation_urdf/` or
`linkerhand-urdf-main/` directories.

## Degrees Of Freedom

The assembled asset has `56` movable joints:

| Component | Movable joints | Active joints | Mimic joints |
| --- | ---: | ---: | ---: |
| Left AR5 arm | 7 | 7 | 0 |
| Right AR5 arm | 7 | 7 | 0 |
| Left LinkerHand L25 | 21 | 16 | 5 |
| Right LinkerHand L25 | 21 | 16 | 5 |
| Total | 56 | 46 | 10 |

Each L25 hand has `21` movable joints. Five joints are coupled:

| Mimic joint | Driver joint | Multiplier |
| --- | --- | ---: |
| `thumb_ip` | `thumb_mcp` | Left: `1.02`, right: `1.03` |
| `index_dip` | `index_pip` | `0.89` |
| `middle_dip` | `middle_pip` | `0.89` |
| `ring_dip` | `ring_pip` | `0.89` |
| `pinky_dip` | `pinky_pip` | `0.89` |

The combined URDF prefixes hand joints and links with `lh_` and `rh_`.

## Rebuild

Run this from the Linkerbot repository root:

```bash
/home/damon/miniconda3/envs/asymdex/bin/python \
  tools/build_ar5_l25_workstation_asset.py
```

The builder reads the original AR5 workstation and the L25 hand assets, then
regenerates this standalone folder.

The hand-to-flange mounting transforms are defined in:

```text
tools/build_ar5_l25_workstation_asset.py
```

Adjust `HAND_ATTACHMENTS` and rebuild when the mounting pose needs tuning.

## Isaac Gym Joint Monkey

Run this from the Linkerbot repository root:

```bash
PYTHONPATH=/home/damon/project/Linkerbot/isaacgym/python \
LD_LIBRARY_PATH=/home/damon/miniconda3/envs/asymdex/lib \
/home/damon/miniconda3/envs/asymdex/bin/python \
  tools/kinova_joint_monkey.py \
  --asset_id=7 \
  --show_axis
```

The monkey animates active joints only. Mimic joints follow their configured
drivers.
