# XHAND1 Pro 触觉仿真集成说明

[English](XHAND1Pro_Integration_EN.md) | [中文](XHAND1Pro_Integration_CN.md)

适用版本：XdTactiSim 1.2.1 · XHAND1 Pro 官方 URDF V1.1（2026.7.7）

本文说明如何在 Isaac Lab 中加载带 Tashan 触觉传感器的 XHAND1 Pro **左手 / 右手**，控制手指，并读取触觉数据。

---

## 1. 内容概览

| 文件 | 说明 |
|---|---|
| `model/xhand1pro/xhand1pro_right_ts.urdf` | XHAND1 Pro 右手（官方 URDF V1.1）+ Tashan 触觉模组 |
| `model/xhand1pro/xhand1pro_left_ts.urdf` | XHAND1 Pro 左手（官方 URDF V1.1）+ Tashan 触觉模组 |
| `model/xhand1pro/meshes/` | 左右手网格（`left/`、`right/`）和触觉模组网格（`tactile/`） |
| `model/xhand.py` | Isaac Lab 配置：`XHAND1PRO_RIGHT_CFG`、`XHAND1PRO_LEFT_CFG` |
| `tactile_demo_xhand1pro.py` | 左手 / 右手 / 双手示例：落板 + 手指开合 + 打印触觉数据 |
| `tools/build_xhand1pro_ts.py` | 由官方 URDF 重新生成上面两个 URDF 的脚本 |
| `tools/check_pad_poses.py` | 检查触点位置的脚本（右手与原始模型一致、左手与右手镜像一致） |
| `tools/data/tashan_right_ts_reference.urdf` | Tashan 原始右手模型，仅作为生成和检查脚本的触点布局参考，仿真中不加载 |

每只手：21 个主动关节，130 个触点，分为 15 个触觉模组（每根手指 3 个）。

## 2. 运行环境

- Ubuntu（Linux x86-64）+ NVIDIA 显卡
- Isaac Sim 4.5.0 + Isaac Lab（对应 Isaac Sim 4.5 的版本）
- Python 3.10（触觉算法库 `ts_sensor_lib/register_sensor.so` 是 Linux / Python 3.10 的编译库，不支持 Windows、macOS 和其他 Python 版本）

## 3. 快速开始

```bash
cd <your_workspace>
# 解压或克隆 XdTactiSim 到这里
conda activate env_isaaclab

python XdTactiSim/tactile_demo_xhand1pro.py                 # 双手
python XdTactiSim/tactile_demo_xhand1pro.py --hand left     # 只加载左手
python XdTactiSim/tactile_demo_xhand1pro.py --hand right    # 只加载右手
python XdTactiSim/tactile_demo_xhand1pro.py --fingers index thumb --print_every 50
```

第一次运行时，Isaac Lab 会把 URDF 自动转换成 USD 并缓存，所以会慢一些。

## 4. 在自己的场景中使用

### 4.1 加载手

```python
from model import XHAND1PRO_LEFT_CFG, XHAND1PRO_RIGHT_CFG

@configclass
class MySceneCfg(InteractiveSceneCfg):
    right_hand = XHAND1PRO_RIGHT_CFG.replace(prim_path="{ENV_REGEX_NS}/RightHand")
    left_hand = XHAND1PRO_LEFT_CFG.replace(prim_path="{ENV_REGEX_NS}/LeftHand")
```

配置要点（已在 `model/xhand.py` 里设好）：

- `merge_fixed_joints=False`：**必须保持关闭**，否则触点会被合并进手指 link，接触传感器就读不到了。
- `activate_contact_sensors=True`：打开接触传感器。
- `fix_base=True`：手掌底座固定。要装到机械臂上时，把手的 URDF 接到机械臂末端，并改为 `fix_base=False`。

### 4.2 控制关节

关节名规则：`<side>_hand_<finger>_<joint>_joint`

- `<side>`：`left` / `right`
- `<finger>`：`thumb`（拇指）、`index`（食指）、`mid`（中指）、`ring`（无名指）、`pinky`（小指）
- `<joint>`：`mcp0`、`mcp1`、`pip`、`dip`
- 另有手掌关节 `<side>_hand_ltspalm_joint`

共 21 个关节，关节限位来自官方 URDF V1.1。

```python
robot = scene["right_hand"]
target = robot.data.default_joint_pos.clone()      # (num_envs, 21)
idx = robot.find_joints("right_hand_index_.*")[0]
target[:, idx] = 0.8                                # 弧度
robot.set_joint_position_target(target)
scene.write_data_to_sim()
sim.step()
scene.update(sim.get_physics_dt())
```

### 4.3 读取触觉

每根手指有 3 个触觉模组。左右手的触点名称相同，用各自手的 prim 路径区分：

| 模组 | 位置 | 触点 prim 名称（拇指 / 其他手指） | 输出 |
|---|---|---|---|
| TS-F-B（`tsf`） | 指尖，`dip` 节 | `<finger>_tsf_pad01` … `pad06` | 12 维 |
| TS-M-XD（`tsm1`） | 近节指腹，`mcp1` 节 | `<finger>_tsm1_pad0` … `pad9` | 20 维 |
| TS-M-XD（`tsm2`） | 中节指腹，`pip` 节 | 拇指 `thumb_tsmb_pad0…9`；其他 `<finger>_tsm2_pad0…9` | 20 维 |

```python
from isaaclab.sensors import ContactSensorCfg

# 在场景配置中：右手食指指尖
right_index_tsf = ContactSensorCfg(
    prim_path="{ENV_REGEX_NS}/RightHand/index_tsf_pad0[1-6]",
    update_period=0.0, track_pose=True, history_length=6,
)

# 仿真循环中
from ts_sensor_lib import TSsensor
features = TSsensor(scene["right_index_tsf"])
```

输出通道含义：

- **TS-F-B（12 维）**：接近觉 [0]；二维力 [1–2]（法向力、上下方向切向力）；三维力 [3–5]（法向力、切向力、切向力方向 0–359°，指尖方向为 0°）；原始电容值 [6–11]
- **TS-M-XD（20 维）**：10 通道法向力 [0–9]；10 通道原始电容值 [10–19]

`tactile_demo_xhand1pro.py` 里的 `finger_modules()` 已经列出了全部 30 个模组（双手）的路径，可以直接参考。

## 5. 左手模型说明

- 左手的手部结构、网格和关节限位全部来自 XHAND1 Pro 官方左手 URDF V1.1。
- 食指、中指、无名指、小指：左右手每节手指的局部坐标系完全相同，触点安装位置照搬右手。
- 拇指：官方左手拇指的坐标系是右手拇指沿局部 XZ 平面的镜像。左手拇指上装的是**同一款（非镜像）传感器**，因此每个触点的位姿绕该节 Z 轴旋转了 180°：触点法向保持朝外，传感器方向顺着左手拇指。
- 检查结果（`python tools/check_pad_poses.py`）：
  - 右手触点位置与 Tashan 原始右手模型完全一致（偏差 0.000 mm）；
  - 左手触点与右手镜像位置的最大偏差为 0.86 mm。这是因为同一款传感器的触点阵列并非严格左右对称，属于预期结果。

> 左右手模型（包括左手拇指的传感器布置）已由 TashanTec 在 Isaac Sim 中验证。

## 6. 与官方 URDF 的差异

为了安装 Tashan 触点，生成脚本从官方 URDF 中去掉了与触点位置重叠的外壳和传感器 link（与 Tashan 原始右手模型的做法一致）：

- `*_mcp1_cos_link`、`*_pip_cos_link`、`*_top_cos_link`
- `*_mcp1_sensor_link`、`*_pip_sensor_link`、`*_dip_sensor_link`
- `*_thumb_top_link`

其余 link、关节、惯量和限位均与官方 V1.1 相同。

## 7. 重新生成模型

官方 URDF 更新后，用下面的命令重新生成：

```bash
python tools/build_xhand1pro_ts.py --official <path>/era_urdf-XHAND1Pro/xhand1_pro --out model/xhand1pro
python tools/check_pad_poses.py
```

## 8. 部署自检清单

本版本已由 TashanTec 在 Isaac Sim 中运行验证。在新机器上部署后，可以按下面几项快速自检：

1. `python tactile_demo_xhand1pro.py --hand both` 能正常启动，左右手都显示，触点为绿色。
2. 平板落在指尖上后，指尖模组有非零输出；手指合拢时指腹模组也有输出。
3. 手指开合时，左右手动作对称，无穿模或抖动。
4. 左手拇指指尖的切向力方向（TS-F-B 通道 5）与右手方向一致。
5. 如果提示找不到传感器 prim，在 Stage 面板中查看触点实际路径（例如 `/World/envs/env_0/LeftHand/index_tsf_pad01`），并相应调整 `prim_path`。

## 9. 常见问题

- **报错找不到 `ts_sensor_lib`**：在 `XdTactiSim` 的上一级目录运行，或把 `XdTactiSim` 加入 `PYTHONPATH`。
- **`register_sensor.so` 无法加载**：确认是 Linux x86-64 + Python 3.10。
