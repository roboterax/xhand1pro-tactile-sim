# XdTactiSim

[English](README_EN.md) | [中文](README.md)

**Version: 1.3.0** (based on upstream commit `b2724aa`; see [CHANGELOG.md](CHANGELOG.md))

An Isaac Sim simulation environment for tactile sensors on the **XHAND1 Pro** dexterous hand (left / right). The following Tashan tactile modules are mounted:

- Fingertip tactile sensor **TS-F-B**, which outputs 12 feature channels:
    - Proximity [0];

    - 2D force [1–2]: normal force and tangential force along the up-down direction;

    - 3D force [3–5]: normal force, tangential force, and tangential force direction (0–359°, where the fingertip direction is 0°);

    - Raw capacitance [6–11]: raw capacitance values of the 6 pressure channels.

- Finger-pad tactile sensor **TS-M-XD**, which outputs 20 feature channels:
    - Normal force [0–9]: normal force of the 10 channels;

    - Raw capacitance [10–19]: raw capacitance values of the 10 pressure channels.

- Palm tactile sensor **TS-M-XD** (same names on both hands):
    - Palm modules `xd3`, `xd4` (10 channels each) and thenar module `xd5` (5 channels).
    - The 10-channel modules output 20 dims (normal force [0–9] + raw capacitance [10–19]); the 5-channel thenar module outputs 10 dims (normal force [0–4] + raw capacitance [5–9]).

![XHAND1 Pro simulation preview](docs/xhand_ok.jpg)


## Installation

- The project is based on Isaac Sim 4.5.0: [Download Isaac Sim 4.5.0](https://docs.isaacsim.omniverse.nvidia.com/4.5.0/installation/download.html);
- Install Isaac Lab: [Isaac Lab Installation](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/binaries_installation.html).

## XHAND1 Pro Left / Right Hand Models

Based on the official XHAND1 Pro URDF V1.1, with both finger and palm Tashan tactile modules mounted on both hands, loaded directly from URDF in Isaac Lab:

```bash
./model/xhand1pro/xhand1pro_right_ts.urdf   # right hand
./model/xhand1pro/xhand1pro_left_ts.urdf    # left hand
```

```python
from model import XHAND1PRO_LEFT_CFG, XHAND1PRO_RIGHT_CFG
```

See the **[XHAND1 Pro Integration Guide](docs/XHAND1Pro_Integration_EN.md)** for joint control, pad naming and reading tactile data.

Tactile feature library (Linux / Python 3.10):

```bash
./ts_sensor_lib/register_sensor.so
```

## Demo

The current demo is two-stage: first a thin plate drops onto the fingertips and the fingers close; then a palm plate is placed on the palm and the fingers close again. Contact debug markers are off by default; pass `--debug_vis` to show them.

The original `tactile_demo_xhand1pro.py` is kept as the original fingertip-plate demo.

- Dexterous-hand tactile modules:
```bash
cd <your_workspace>
git clone https://github.com/roboterax/xhand1pro-tactile-sim.git XdTactiSim
conda activate env_isaaclab     # activate the Isaac Lab environment
python XdTactiSim/tactile_demo_palm_a.py                # two-stage palm demo, both hands
python XdTactiSim/tactile_demo_palm_a.py --hand left    # left hand only
python XdTactiSim/tactile_demo_palm_a.py --fingers palm # print palm module data only
python XdTactiSim/tactile_demo_palm_a.py --debug_vis    # show contact debug markers
```

Original fingertip-plate demo:

```bash
python XdTactiSim/tactile_demo_xhand1pro.py                # original fingertip-plate demo, both hands
```

## License

The tactile sensor models and simulation library are developed and provided by **Tashan**; the XHAND1 Pro integration is maintained by RobotEra.

Licensed under the Apache License 2.0. Copyright 2026 Tashan.
