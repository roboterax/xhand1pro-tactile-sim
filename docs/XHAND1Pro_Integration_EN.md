# XHAND1 Pro Tactile Simulation Integration Guide

[English](XHAND1Pro_Integration_EN.md) | [中文](XHAND1Pro_Integration_CN.md)

Applies to: XdTactiSim 1.3.0 · XHAND1 Pro official URDF V1.1 (2026-07-07)

This guide explains how to load the XHAND1 Pro **left / right hand** with Tashan tactile sensors in Isaac Lab, control the fingers, and read the tactile data.

---

## 1. Contents

| File | Description |
|---|---|
| `model/xhand1pro/xhand1pro_right_ts.urdf` | XHAND1 Pro right hand (official URDF V1.1) + Tashan tactile modules |
| `model/xhand1pro/xhand1pro_left_ts.urdf` | XHAND1 Pro left hand (official URDF V1.1) + Tashan tactile modules |
| `model/xhand1pro/meshes/` | Hand meshes (`left/`, `right/`) and tactile pad meshes (`tactile/`; right-hand palm meshes are in `tactile/right/`) |
| `model/xhand.py` | Isaac Lab configs: `XHAND1PRO_RIGHT_CFG`, `XHAND1PRO_LEFT_CFG` |
| `tactile_demo_palm_a.py` | Current demo: two-stage palm demo. Stage 1 drops a thin plate onto the fingertips and closes the fingers; stage 2 places a palm plate on the palm and closes the fingers again. Contact debug markers are off by default |
| `palm_demo_common.py` | Shared helpers for the two-stage palm demo. Palm sensor names stay `xd3` / `xd4` / `xd5` |
| `tactile_demo_xhand1pro.py` | Original fingertip-plate demo: thin plate on the fingertips + finger open/close + finger and palm tactile printout |
| `tools/build_xhand1pro_ts.py` | Regenerates the two URDFs above from the official URDF and keeps the finger pads plus the 25 palm pads |
| `tools/check_pad_poses.py` | Checks finger-pad positions, and checks 25 palm links, mesh files and mesh file names on the reference and both hands |
| `tools/data/tashan_right_ts_reference.urdf` | Tashan right-hand pad-layout reference, including finger pads and 25 palm links; used only by the build / check scripts and not loaded in simulation |

Each hand: 21 actuated joints and 155 tactile pads in 18 tactile modules (3 per finger + 3 palm modules).

## 2. Requirements

- Ubuntu (Linux x86-64) with an NVIDIA GPU
- Isaac Sim 4.5.0 + Isaac Lab (the release matching Isaac Sim 4.5)
- Python 3.10 (the tactile library `ts_sensor_lib/register_sensor.so` is compiled for Linux / Python 3.10 only; Windows, macOS and other Python versions are not supported)

## 3. Quick start

The current demo is two-stage: first the fingertips, then the palm. The run command is `tactile_demo_palm_a.py`. Contact debug markers are off by default; pass `--debug_vis` to show them. The original `tactile_demo_xhand1pro.py` is kept as the original fingertip-plate demo.

```bash
cd <your_workspace>
# unzip or clone XdTactiSim here
conda activate env_isaaclab

python XdTactiSim/tactile_demo_palm_a.py                 # two-stage palm demo, both hands
python XdTactiSim/tactile_demo_palm_a.py --hand left     # left hand only
python XdTactiSim/tactile_demo_palm_a.py --hand right    # right hand only
python XdTactiSim/tactile_demo_palm_a.py --fingers index thumb --print_every 50
python XdTactiSim/tactile_demo_palm_a.py --debug_vis     # show contact debug markers
```

Original fingertip-plate demo:

```bash
python XdTactiSim/tactile_demo_xhand1pro.py                 # original fingertip-plate demo, both hands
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

- `merge_fixed_joints=False`: **must stay off**, otherwise the pads are merged into the finger / palm links and the contact sensors have nothing to attach to.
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

Each finger has 3 tactile modules, and each palm has 3 more. All 18 module names are the same on both hands (fingers by finger name, palm as `xd3` / `xd4` / `xd5`); they are told apart by the hand's prim path:

| Module | Location | Pad prim names (thumb / other fingers) | Output |
|---|---|---|---|
| TS-F-B (`tsf`) | fingertip, `dip` segment | `<finger>_tsf_pad01` … `pad06` | 12-dim |
| TS-M-XD (`tsm1`) | proximal finger pad, `mcp1` segment | `<finger>_tsm1_pad0` … `pad9` | 20-dim |
| TS-M-XD (`tsm2`) | middle finger pad, `pip` segment | thumb `thumb_tsmb_pad0…9`; others `<finger>_tsm2_pad0…9` | 20-dim |
| TS-M-XD (palm, `xd3` / `xd4`) | palm, `palm_link` | left `left_hand_palm_ts_xd3_0…9_link`, `xd4_0…9_link`; right `right_hand_palm_ts_xd3_0…9_link`, `xd4_0…9_link` | 20-dim |
| TS-M-XD (thenar, `xd5`) | thenar, `ltspalm_link` | left `left_hand_ltspalm_ts_xd5_0…4_link`; right `right_hand_ltspalm_ts_xd5_0…4_link` | 10-dim |

Palm mesh file names match the link names: left `meshes/tactile/ts_xd3_*.stl`, `ts_xd4_*.stl`, `ts_xd5_*.stl`; right `meshes/tactile/right/ts_xd3_*.stl`, `ts_xd4_*.stl`, `ts_xd5_*.stl`. Link names and sensor module names stay `xd3` / `xd4` / `xd5`.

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
- **TS-M-XD (5-channel thenar module, 10-dim)**: normal force of 5 channels [0–4]; raw capacitance of 5 channels [5–9]
  - Note: `tsm` outputs `2 × body_nums` channels, so the 5-pad `xd5` module can be passed to `TSsensor` directly.

`finger_modules()` in `tactile_demo_palm_a.py` and in the original `tactile_demo_xhand1pro.py` lists the paths of all 36 modules (both hands, including `palm`) and can be used as a reference. Palm sensor names stay `xd3` / `xd4` / `xd5`.

## 5. Notes on the left-hand model

- The left hand's structure, meshes and joint limits all come from the official XHAND1 Pro left-hand URDF V1.1.
- Index, middle, ring and little fingers: every finger segment has exactly the same local frame on both hands, so the pads are mounted at the same poses as on the right hand.
- Thumb: the official left-thumb frames are the right-thumb frames mirrored across the local XZ plane. The left thumb carries the **same (unmirrored) sensor**, so every pad pose is rotated 180° about the segment's Z axis: pad normals still point outward and the sensor runs along the left thumb.
- Palm tactile pads: the palm modules `xd3` / `xd4` sit on `palm_link` and the thenar module `xd5` on `ltspalm_link`; both hands use the same names with a mirrored layout.
- Check results (`python tools/check_pad_poses.py`):
  - right-hand finger pads match the Tashan right-hand reference exactly (0.000 mm);
  - left-hand finger pads deviate at most 0.86 mm from the mirrored right-hand positions. This is expected: the pad array of the same sensor is not perfectly symmetric.
  - the reference and both hand URDFs each have 25 palm links; both hands have the palm mesh files, and the file names match `xd3` / `xd4` / `xd5` in the link names. Missing palm links or mismatched meshes fail the check and do not print OK.

> Both hand models (including the left-thumb sensor layout) have been verified in Isaac Sim by TashanTec.

## 6. Differences from the official URDF

To mount the Tashan pads, the build script removes the cover and sensor links that overlap the pad locations (the same approach as Tashan's original right-hand model):

- `*_mcp1_cos_link`, `*_pip_cos_link`, `*_top_cos_link`
- `*_mcp1_sensor_link`, `*_pip_sensor_link`, `*_dip_sensor_link`
- `*_thumb_top_link`

In addition, Tashan palm tactile pad links are added to both hands:
- Left hand: `left_hand_palm_ts_xd3_*`, `left_hand_palm_ts_xd4_*`, `left_hand_ltspalm_ts_xd5_*`
- Right hand: `right_hand_palm_ts_xd3_*`, `right_hand_palm_ts_xd4_*`, `right_hand_ltspalm_ts_xd5_*`

All other links, joints, inertias and limits are identical to the official V1.1.

## 7. Regenerating the models

When the official URDF is updated, regenerate with:

```bash
python tools/build_xhand1pro_ts.py --official <path>/era_urdf-XHAND1Pro/xhand1_pro --out model/xhand1pro
python tools/check_pad_poses.py
```

The build script copies the finger pads and the 25 palm pads from `tools/data/tashan_right_ts_reference.urdf`. A rebuild keeps the palm layout. The check script verifies the 25 palm links, the mesh files, and that the mesh file names match `xd3` / `xd4` / `xd5`.

## 8. Deployment self-check

This release has been run and verified in Isaac Sim by TashanTec. After deploying on a new machine, you can quickly self-check that:

1. `python tactile_demo_palm_a.py --hand both` starts and shows both hands. The current demo is two-stage: first the fingertips, then the palm. Contact debug markers are off by default; pass `--debug_vis` to show them.
2. Stage 1: after the thin plate lands on the fingertips, the fingertip modules give non-zero output; the finger-pad modules also respond when the fingers close. Palm output may be zero in this stage. Every palm module (`left_palm_xd3/xd4/xd5`, `right_palm_xd3/xd4/xd5`) still prints data.
3. Stage 2: after the palm plate is placed on the palm, palm output should appear.
4. Known limits: after stage 1 closes, the thin plate may stand up; in both-hands mode the right-hand palm force may be weaker than the left hand; in the first half of stage 2, `xd4` / `xd5` may still be 0.
5. When the fingers open and close, both hands move symmetrically with no interpenetration or jitter.
6. The tangential force direction of the left thumb fingertip (TS-F-B channel 5) is consistent with the right hand.
7. If a sensor prim cannot be found, check the actual pad path in the Stage panel (e.g. `/World/envs/env_0/LeftHand/index_tsf_pad01`) and adjust `prim_path` accordingly.
8. The original `tactile_demo_xhand1pro.py` can still be run as the original fingertip-plate demo. That original demo drops a thin plate onto the fingertips; use the current two-stage demo for the palm check.

## 9. FAQ

- **`ts_sensor_lib` not found**: run from the directory above `XdTactiSim`, or add `XdTactiSim` to `PYTHONPATH`.
- **`register_sensor.so` fails to load**: make sure you are on Linux x86-64 with Python 3.10.
