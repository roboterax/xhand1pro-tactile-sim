# XHAND1 Pro 触觉仿真集成说明

[English](XHAND1Pro_Integration_EN.md) | [中文](XHAND1Pro_Integration_CN.md)

适用版本：XdTactiSim 1.3.0 · XHAND1 Pro 官方 URDF V1.1（2026.7.7）

本文说明如何在 Isaac Lab 中加载带 Tashan 触觉传感器的 XHAND1 Pro **左手 / 右手**，控制手指，并读取触觉数据。

---

## 1. 内容概览

| 文件 | 说明 |
|---|---|
| `model/xhand1pro/xhand1pro_right_ts.urdf` | XHAND1 Pro 右手（官方 URDF V1.1）+ Tashan 触觉模组 |
| `model/xhand1pro/xhand1pro_left_ts.urdf` | XHAND1 Pro 左手（官方 URDF V1.1）+ Tashan 触觉模组 |
| `model/xhand1pro/meshes/` | 左右手网格（`left/`、`right/`）和触觉模组网格（`tactile/`；右手掌心网格在 `tactile/right/`） |
| `model/xhand.py` | Isaac Lab 配置：`XHAND1PRO_RIGHT_CFG`、`XHAND1PRO_LEFT_CFG` |
| `tactile_demo_palm_a.py` | 当前示例：两段式掌心示例。第一段薄板落到指尖，手指合拢；第二段掌心板放到掌心，手指再合拢。默认不显示接触调试红球 |
| `palm_demo_common.py` | 两段式掌心示例的共用辅助函数。掌心传感器名仍为 `xd3` / `xd4` / `xd5` |
| `tactile_demo_xhand1pro.py` | 原来的指尖落板示例：薄板落到指尖 + 手指开合 + 打印手指与掌心触觉数据 |
| `tools/build_xhand1pro_ts.py` | 由官方 URDF 重新生成上面两个 URDF 的脚本；重生后保留手指触点和 25 个掌心触点 |
| `tools/check_pad_poses.py` | 检查手指触点位置，并检查参考模型与左右手各 25 个掌心 link、网格文件和网格文件名 |
| `tools/data/tashan_right_ts_reference.urdf` | Tashan 右手触点布局参考，含手指 pad 和 25 个掌心 link，仅供生成和检查脚本使用，仿真中不加载 |

每只手：21 个主动关节，155 个触点，分为 18 个触觉模组（每根手指 3 个 + 掌心 3 个）。

## 2. 运行环境

- Ubuntu（Linux x86-64）+ NVIDIA 显卡
- Isaac Sim 4.5.0 + Isaac Lab（对应 Isaac Sim 4.5 的版本）
- Python 3.10（触觉算法库 `ts_sensor_lib/register_sensor.so` 是 Linux / Python 3.10 的编译库，不支持 Windows、macOS 和其他 Python 版本）

## 3. 快速开始

当前示例是两段式掌心示例：先指尖，再掌心。运行命令是 `tactile_demo_palm_a.py`。默认不显示接触调试红球；需要时加 `--debug_vis`。原来的 `tactile_demo_xhand1pro.py` 仍保留，作为原来的指尖落板示例。

```bash
cd <your_workspace>
# 解压或克隆 XdTactiSim 到这里
conda activate env_isaaclab

python XdTactiSim/tactile_demo_palm_a.py                 # 两段式掌心示例，双手
python XdTactiSim/tactile_demo_palm_a.py --hand left     # 只加载左手
python XdTactiSim/tactile_demo_palm_a.py --hand right    # 只加载右手
python XdTactiSim/tactile_demo_palm_a.py --fingers index thumb --print_every 50
python XdTactiSim/tactile_demo_palm_a.py --debug_vis     # 显示接触调试红球
```

原来的指尖落板示例：

```bash
python XdTactiSim/tactile_demo_xhand1pro.py                 # 原来的指尖落板示例，双手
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

- `merge_fixed_joints=False`：**必须保持关闭**，否则触点会被合并进手指 / 手掌 link，接触传感器就读不到了。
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

每根手指有 3 个触觉模组，每只手掌心另有 3 个触觉模组。全部 18 个模组的名称左右手相同（手指按手指名区分，掌心为 `xd3` / `xd4` / `xd5`），用各自手的 prim 路径区分：

| 模组 | 位置 | 触点 prim 名称（拇指 / 其他手指） | 输出 |
|---|---|---|---|
| TS-F-B（`tsf`） | 指尖，`dip` 节 | `<finger>_tsf_pad01` … `pad06` | 12 维 |
| TS-M-XD（`tsm1`） | 近节指腹，`mcp1` 节 | `<finger>_tsm1_pad0` … `pad9` | 20 维 |
| TS-M-XD（`tsm2`） | 中节指腹，`pip` 节 | 拇指 `thumb_tsmb_pad0…9`；其他 `<finger>_tsm2_pad0…9` | 20 维 |
| TS-M-XD（掌心，`xd3` / `xd4`） | 掌面，`palm_link` | 左 `left_hand_palm_ts_xd3_0…9_link`、`xd4_0…9_link`；右 `right_hand_palm_ts_xd3_0…9_link`、`xd4_0…9_link` | 20 维 |
| TS-M-XD（虎口，`xd5`） | 虎口，`ltspalm_link` | 左 `left_hand_ltspalm_ts_xd5_0…4_link`；右 `right_hand_ltspalm_ts_xd5_0…4_link` | 10 维 |

掌心网格文件名与 link 名对齐：左手 `meshes/tactile/ts_xd3_*.stl`、`ts_xd4_*.stl`、`ts_xd5_*.stl`；右手 `meshes/tactile/right/ts_xd3_*.stl`、`ts_xd4_*.stl`、`ts_xd5_*.stl`。link 名和传感器模组名仍是 `xd3` / `xd4` / `xd5`。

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
- **TS-M-XD（虎口 5 通道模组，10 维）**：5 通道法向力 [0–4]；5 通道原始电容值 [5–9]
  - 说明：`tsm` 按实际 body 数输出（`2 × body_nums`），5 通道的 `xd5` 可直接传入 `TSsensor`。

`tactile_demo_palm_a.py` 和原来的 `tactile_demo_xhand1pro.py` 里的 `finger_modules()` 都列出了全部 36 个模组（双手，含掌心 `palm`）的路径，可以直接参考。掌心传感器名保持 `xd3` / `xd4` / `xd5`。

## 5. 左手模型说明

- 左手的手部结构、网格和关节限位全部来自 XHAND1 Pro 官方左手 URDF V1.1。
- 食指、中指、无名指、小指：左右手每节手指的局部坐标系完全相同，触点安装位置照搬右手。
- 拇指：官方左手拇指的坐标系是右手拇指沿局部 XZ 平面的镜像。左手拇指上装的是**同一款（非镜像）传感器**，因此每个触点的位姿绕该节 Z 轴旋转了 180°：触点法向保持朝外，传感器方向顺着左手拇指。
- 掌心触觉：掌心模组 `xd3` / `xd4` 贴在 `palm_link`、虎口模组 `xd5` 贴在 `ltspalm_link`，左右手镜像对称、命名相同。
- 检查结果（`python tools/check_pad_poses.py`）：
  - 右手手指触点位置与 Tashan 参考右手模型完全一致（偏差 0.000 mm）；
  - 左手手指触点与右手镜像位置的最大偏差为 0.86 mm。这是因为同一款传感器的触点阵列并非严格左右对称，属于预期结果。
  - 参考模型和左右手 URDF 各有 25 个掌心 link；左右手掌心网格文件存在，且文件名与 link 名中的 `xd3` / `xd4` / `xd5` 一致。缺掌心或网格对不上时检查失败，不会打印 OK。

> 左右手模型（包括左手拇指的传感器布置）已由 TashanTec 在 Isaac Sim 中验证。

## 6. 与官方 URDF 的差异

为了安装 Tashan 触点，生成脚本从官方 URDF 中去掉了与触点位置重叠的外壳和传感器 link（与 Tashan 原始右手模型的做法一致）：

- `*_mcp1_cos_link`、`*_pip_cos_link`、`*_top_cos_link`
- `*_mcp1_sensor_link`、`*_pip_sensor_link`、`*_dip_sensor_link`
- `*_thumb_top_link`

此外，左右手掌心新增了 Tashan 掌心触觉 pad link：
- 左手：`left_hand_palm_ts_xd3_*`、`left_hand_palm_ts_xd4_*`、`left_hand_ltspalm_ts_xd5_*`
- 右手：`right_hand_palm_ts_xd3_*`、`right_hand_palm_ts_xd4_*`、`right_hand_ltspalm_ts_xd5_*`

其余 link、关节、惯量和限位均与官方 V1.1 相同。

## 7. 重新生成模型

官方 URDF 更新后，用下面的命令重新生成：

```bash
python tools/build_xhand1pro_ts.py --official <path>/era_urdf-XHAND1Pro/xhand1_pro --out model/xhand1pro
python tools/check_pad_poses.py
```

生成脚本会从 `tools/data/tashan_right_ts_reference.urdf` 复制手指触点和 25 个掌心触点。重新生成后的模型仍包含掌心布局。检查脚本会核对掌心 25 个 link、网格文件，以及网格文件名是否与 `xd3` / `xd4` / `xd5` 对齐。

## 8. 部署自检清单

本版本已由 TashanTec 在 Isaac Sim 中运行验证。在新机器上部署后，可以按下面几项快速自检：

1. `python tactile_demo_palm_a.py --hand both` 能正常启动，左右手都显示。当前示例是两段式：先指尖，再掌心。默认不显示接触调试红球；需要看红球时加 `--debug_vis`。
2. 第一段：薄板落到指尖后，指尖模组有非零输出；手指合拢时指腹模组也有输出。这一段掌心可以为 0。掌心模组（`left_palm_xd3/xd4/xd5`、`right_palm_xd3/xd4/xd5`）仍会打印数据。
3. 第二段：掌心板放到掌心后，应出现掌心输出。
4. 已知限制：第一段合拢后薄板可能立起；双手模式右手掌心受力可能弱于左手；第二段前半段 `xd4` / `xd5` 可能仍为 0。
5. 手指开合时，左右手动作对称，无穿模或抖动。
6. 左手拇指指尖的切向力方向（TS-F-B 通道 5）与右手方向一致。
7. 如果提示找不到传感器 prim，在 Stage 面板中查看触点实际路径（例如 `/World/envs/env_0/LeftHand/index_tsf_pad01`），并相应调整 `prim_path`。
8. 原来的 `tactile_demo_xhand1pro.py` 仍可运行，作为原来的指尖落板示例。该原示例只把薄板落到指尖，掌心检查以当前两段式示例为准。

## 9. 常见问题

- **报错找不到 `ts_sensor_lib`**：在 `XdTactiSim` 的上一级目录运行，或把 `XdTactiSim` 加入 `PYTHONPATH`。
- **`register_sensor.so` 无法加载**：确认是 Linux x86-64 + Python 3.10。
