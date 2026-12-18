# XHAND1 Pro Tactile Simulation Integration Guide

[English](XHAND1Pro_Integration_EN.md) | [中文](XHAND1Pro_Integration_CN.md)

Applies to: XdTactiSim 1.2.1 · XHAND1 Pro official URDF V1.1 (2026-07-07)

This guide explains how to load the XHAND1 Pro **left / right hand** with Tashan tactile sensors in Isaac Lab, control the fingers, and read the tactile data.

---

## 1. Contents

| File | Description |
|---|---|
| `model/xhand1pro/xhand1pro_right_ts.urdf` | XHAND1 Pro right hand (official URDF V1.1) + Tashan tactile modules |
| `model/xhand1pro/xhand1pro_left_ts.urdf` | XHAND1 Pro left hand (official URDF V1.1) + Tashan tactile modules |
| `model/xhand1pro/meshes/` | Hand meshes (`left/`, `right/`) and tactile pad meshes (`tactile/`) |
| `model/xhand.py` | Isaac Lab configs: `XHAND1PRO_RIGHT_CFG`, `XHAND1PRO_LEFT_CFG` |
| `tactile_demo_xhand1pro.py` | Left / right / both-hands demo: falling plate + finger open/close + tactile printout |
| `tools/build_xhand1pro_ts.py` | Regenerates the two URDFs above from the official URDF |
| `tools/check_pad_poses.py` | Checks pad positions (right matches the original model, left mirrors the right) |
| `tools/data/tashan_right_ts_reference.urdf` | Tashan's original right-hand model, used only as the pad-layout reference by the build / check scripts; not loaded in simulation |

Each hand: 21 actuated joints and 130 tactile pads in 15 tactile modules (3 per finger).

## 2. Requirements

- Ubuntu (Linux x86-64) with an NVIDIA GPU
- Isaac Sim 4.5.0 + Isaac Lab (the release matching Isaac Sim 4.5)
- Python 3.10 (the tactile library `ts_sensor_lib/register_sensor.so` is compiled for Linux / Python 3.10 only; Windows, macOS and other Python versions are not supported)

## 3. Quick start

```bash
cd <your_workspace>
# unzip or clone XdTactiSim here
conda activate env_isaaclab

python XdTactiSim/tactile_demo_xhand1pro.py                 # both hands
python XdTactiSim/tactile_demo_xhand1pro.py --hand left     # left hand only
python XdTactiSim/tactile_demo_xhand1pro.py --hand right    # right hand only
python XdTactiSim/tactile_demo_xhand1pro.py --fingers index thumb --print_every 50
```

On the first run Isaac Lab converts the URDF to USD and caches it, so start-up is slower.

## 4. Using it in your own scene

### 4.1 Loading the hands

```python
from model import XHAND1PRO_LEFT_CFG, XHAND1PRO_RIGHT_CFG

@configclass
class MySceneCfg(InteractiveSceneCfg):
    right_hand = XHAND1PRO_RIGHT_CFG.replace(prim_path="{ENV_REGEX_NS}/RightHand")
    left_hand = XHAND1PRO_LEFT_CFG.replace(prim_path="{ENV_REGEX_NS}/LeftHand")
```

Key settings (already set in `model/xhand.py`):

- `merge_fixed_joints=False`: **must stay off**, otherwise the pads are merged into the finger links and the contact sensors have nothing to attach to.
- `activate_contact_sensors=True`: enables contact sensing.
- `fix_base=True`: the palm base is fixed. To mount the hand on an arm, attach the hand URDF to the arm's end effector and set `fix_base=False`.

### 4.2 Controlling the joints

Joint naming: `<side>_hand_<finger>_<joint>_joint`

- `<side>`: `left` / `right`
- `<finger>`: `thumb`, `index`, `mid`, `ring`, `pinky`
- `<joint>`: `mcp0`, `mcp1`, `pip`, `dip`
- plus the palm joint `<side>_hand_ltspalm_joint`

21 joints in total; joint limits come from the official URDF V1.1.

```python
robot = scene["right_hand"]
target = robot.data.default_joint_pos.clone()      # (num_envs, 21)
idx = robot.find_joints("right_hand_index_.*")[0]
target[:, idx] = 0.8                                # radians
robot.set_joint_position_target(target)
scene.write_data_to_sim()
sim.step()
scene.update(sim.get_physics_dt())
```

### 4.3 Reading the tactile data

Each finger has 3 tactile modules. Pad names are the same on both hands; the hand's own prim path tells them apart:

| Module | Location | Pad prim names (thumb / other fingers) | Output |
|---|---|---|---|
| TS-F-B (`tsf`) | fingertip, `dip` segment | `<finger>_tsf_pad01` … `pad06` | 12-dim |
| TS-M-XD (`tsm1`) | proximal finger pad, `mcp1` segment | `<finger>_tsm1_pad0` … `pad9` | 20-dim |
| TS-M-XD (`tsm2`) | middle finger pad, `pip` segment | thumb `thumb_tsmb_pad0…9`; others `<finger>_tsm2_pad0…9` | 20-dim |

```python
from isaaclab.sensors import ContactSensorCfg

# in the scene config: right index fingertip
right_index_tsf = ContactSensorCfg(
    prim_path="{ENV_REGEX_NS}/RightHand/index_tsf_pad0[1-6]",
    update_period=0.0, track_pose=True, history_length=6,
)

# in the simulation loop
from ts_sensor_lib import TSsensor
features = TSsensor(scene["right_index_tsf"])
```

Output channels:

- **TS-F-B (12-dim)**: proximity [0]; 2D force [1–2] (normal force, tangential force along the up-down direction); 3D force [3–5] (normal force, tangential force, tangential force direction 0–359°, fingertip direction = 0°); raw capacitance [6–11]
- **TS-M-XD (20-dim)**: normal force of 10 channels [0–9]; raw capacitance of 10 channels [10–19]

`finger_modules()` in `tactile_demo_xhand1pro.py` lists the paths of all 30 modules (both hands) and can be used as a reference.

## 5. Notes on the left-hand model

- The left hand's structure, meshes and joint limits all come from the official XHAND1 Pro left-hand URDF V1.1.
- Index, middle, ring and little fingers: every finger segment has exactly the same local frame on both hands, so the pads are mounted at the same poses as on the right hand.
- Thumb: the official left-thumb frames are the right-thumb frames mirrored across the local XZ plane. The left thumb carries the **same (unmirrored) sensor**, so every pad pose is rotated 180° about the segment's Z axis: pad normals still point outward and the sensor runs along the left thumb.
- Check results (`python tools/check_pad_poses.py`):
  - right-hand pads match Tashan's original right-hand model exactly (0.000 mm);
  - left-hand pads deviate at most 0.86 mm from the mirrored right-hand positions. This is expected: the pad array of the same sensor is not perfectly symmetric.

> Both hand models (including the left-thumb sensor layout) have been verified in Isaac Sim by TashanTec.

## 6. Differences from the official URDF

To mount the Tashan pads, the build script removes the cover and sensor links that overlap the pad locations (the same approach as Tashan's original right-hand model):

- `*_mcp1_cos_link`, `*_pip_cos_link`, `*_top_cos_link`
- `*_mcp1_sensor_link`, `*_pip_sensor_link`, `*_dip_sensor_link`
- `*_thumb_top_link`

All other links, joints, inertias and limits are identical to the official V1.1.

## 7. Regenerating the models

When the official URDF is updated, regenerate with:

```bash
python tools/build_xhand1pro_ts.py --official <path>/era_urdf-XHAND1Pro/xhand1_pro --out model/xhand1pro
python tools/check_pad_poses.py
```

## 8. Deployment self-check

This release has been run and verified in Isaac Sim by TashanTec. After deploying on a new machine, you can quickly self-check that:

1. `python tactile_demo_xhand1pro.py --hand both` starts and shows both hands with green pads.
2. After the plate lands on the fingertips, the fingertip modules give non-zero output; the finger-pad modules also respond when the fingers close.
3. When the fingers open and close, both hands move symmetrically with no interpenetration or jitter.
4. The tangential force direction of the left thumb fingertip (TS-F-B channel 5) is consistent with the right hand.
5. If a sensor prim cannot be found, check the actual pad path in the Stage panel (e.g. `/World/envs/env_0/LeftHand/index_tsf_pad01`) and adjust `prim_path` accordingly.

## 9. FAQ

- **`ts_sensor_lib` not found**: run from the directory above `XdTactiSim`, or add `XdTactiSim` to `PYTHONPATH`.
- **`register_sensor.so` fails to load**: make sure you are on Linux x86-64 with Python 3.10.
