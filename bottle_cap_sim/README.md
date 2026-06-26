# Bottle-Cap Stage 1

This folder contains the first-stage task definition for teaching the LinkerHand
L25 to unscrew a bottle cap.

Stage 1 deliberately does not depend on HIL-SERL or Isaac Sim. It defines the
parts that must be stable before training:

- parse the L25 joints from `AR5_L25_workstation_urdf`
- use the left L25 hand by default
- map an 8D low-level policy action to 16 active hand joint targets
- compute a dense cap-rotation reward from simulator-readable state
- provide a Gym-like smoke environment that can run without Isaac

## Why Left Hand First

The combined URDF currently gives the left hand finger joints `effort=100` and
`velocity=1`, while the right hand uses `effort=1` and `velocity=100`. The first
stage defaults to `lh_` joints to avoid mixing asset-cleanup work with the
learning task.

## Action Space

The policy action is an 8D vector in `[-1, 1]`:

```text
thumb_opposition
thumb_flex
index_flex
middle_flex
ring_flex
pinky_flex
finger_spread
wrist_yaw_delta
```

The first seven values are mapped to L25 active joint position targets. The last
value is a wrist yaw increment that the Isaac task should apply to the fixed
hand frame or robot wrist.

## Smoke Test

Run from `/data/projects/dexterous-hand`:

```bash
PYTHONPATH=bottle_cap_sim python3 bottle_cap_sim/scripts/inspect_l25_asset.py --side left
PYTHONPATH=bottle_cap_sim python3 bottle_cap_sim/scripts/smoke_stage1_env.py
```

Expected shape checks:

```text
active_joints 16
action_shape (8,)
obs_shape (20,)
```

## Isaac Sim Integration Point

In Isaac Sim or Isaac Lab, keep using:

```python
from bottle_cap_sim import L25SynergyActionMapper, BottleCapRewardModel, load_l25_hand_joints
```

The Isaac environment should replace only the toy physics in
`LinkerBottleCapStage1Env.step()`:

1. Apply the returned joint targets to the L25 articulation.
2. Apply `wrist_yaw_delta` to the hand mount or wrist joint target.
3. Step physics for several substeps.
4. Read `cap_angle`, contact count, slip/drop state, and action.
5. Pass those values to `BottleCapRewardModel.step()`.

Minimum first Isaac milestone:

```text
M1: load one L25 hand and a fixed bottle with revolute cap
M2: scripted close action gives at least two fingertip contacts
M3: positive wrist_yaw_delta rotates cap_angle upward
M4: reward becomes positive and success triggers at cap_angle >= 1.57
```

## Isaac Standalone Smoke Script

Run the Isaac script with Isaac Sim's own Python, not `/usr/bin/python3`:

```bash
cd /path/to/isaac-sim
./python.sh /data/projects/dexterous-hand/bottle_cap_sim/scripts/run_isaac_stage1.py \
  --repo-root /data/projects/dexterous-hand \
  --save-usd /data/projects/dexterous-hand/bottle_cap_sim/out/stage1.usd
```

or, for Isaac Sim installs that expose the launcher command:

```bash
isaacsim --python /data/projects/dexterous-hand/bottle_cap_sim/scripts/run_isaac_stage1.py \
  --repo-root /data/projects/dexterous-hand
```

The first Isaac script imports the workstation URDF, creates a fixed bottle and
a revolute cap, closes the left L25 fingers, and increments
`AR5_5_07L_W4C4A2_joint_7` as the temporary wrist yaw joint.
