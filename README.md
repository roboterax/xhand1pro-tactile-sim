# XdTactiSim

[English](README_EN.md) | [中文](README.md)

**版本：1.2.2**（基于原始仓库 commit `b2724aa`，更新记录见 [CHANGELOG.md](CHANGELOG.md)）

灵巧手 **XHAND1 Pro**（左手 / 右手）触觉传感器 Isaacsim 仿真环境，提供以下2种触觉模组：

- 指尖触觉传感器 TS-F-B，输出 12维特征通道：
    - 接近觉[0]；

    - 二维力[1~2]: 法向力、上下方向切向力 ；

    - 三维力[3~5]: 法向力、切向力、切向力方向（0-359度，指尖方向为0）；

    - 原始电容值[6~11]: 6个压力通道原始电容值。

- 指腹触觉传感器 TS-M-XD，输出 20维特征通道：
    - 法向力[0~9]；10通道法向力

    - 原始电容值[10~19]: 10个压力通道原始电容值。

![XHAND1 Pro 仿真预览](docs/xhand_ok.jpg)


## 安装

- 项目基于isaac sim 4.5.0版本，下载 [Download Isaac Sim 4.5.0](https://docs.isaacsim.omniverse.nvidia.com/4.5.0/installation/download.html)；
- isaaclab安装 [Isaac Lab Installation](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/binaries_installation.html)；

## XHAND1 Pro 左右手模型

基于 XHAND1 Pro 官方 URDF V1.1，左右手均已装好 Tashan 触觉模组，在 Isaac Lab 中直接从 URDF 加载：

```bash
./model/xhand1pro/xhand1pro_right_ts.urdf   # 右手
./model/xhand1pro/xhand1pro_left_ts.urdf    # 左手
```

```python
from model import XHAND1PRO_LEFT_CFG, XHAND1PRO_RIGHT_CFG
```

关节控制、触点命名、触觉读取方法见 **[XHAND1 Pro 集成说明](docs/XHAND1Pro_Integration_CN.md)**。

触觉特征算法库（Linux / Python 3.10）：

```bash
./ts_sensor_lib/register_sensor.so
```

## 测试场景

- 灵巧手触觉模组：
```bash
cd <your_workspace>
git clone https://github.com/roboterax/xhand1pro-tactile-sim.git XdTactiSim
conda activate env_isaaclab     # 激活 isaaclab 环境
python XdTactiSim/tactile_demo_xhand1pro.py                # XHAND1 Pro 双手
python XdTactiSim/tactile_demo_xhand1pro.py --hand left    # 只加载左手
```

## License

触觉传感器模型与仿真库由 **Tashan** 开发并提供，XHAND1 Pro 集成由 RobotEra 维护。

基于 Apache License 2.0 授权，Copyright 2026 Tashan。