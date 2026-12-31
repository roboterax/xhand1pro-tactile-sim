# Changelog / 更新记录

Version format / 版本号格式: `MAJOR.MINOR.PATCH`

- **MAJOR / 主版本**: aligned with the upstream [TashanTec/XdTactiSim](https://github.com/TashanTec/XdTactiSim) release. Upstream has no version number yet, so its current code is treated as 1.
  与原始仓库对齐。原始仓库目前没有版本号，当前代码视为 1。
- **MINOR / 次版本**: our own feature changes. 我们自己的功能修改。
- **PATCH / 修订号**: our own bug fixes. 我们自己的 bug 修复。

## 1.3.0 — 2026-12-30

Based on upstream commit / 基于原始仓库 commit: `b2724aa` (Add simulation preview image)

- Added palm tactile modules to both hand URDFs: palm modules `xd3` / `xd4` and thenar module `xd5` on each hand (25 pads per hand). Each hand now has 18 tactile modules. Link names and sensor module names are `xd3` / `xd4` / `xd5` on both hands.
  左右手 URDF 新增掌心触觉模组：每只手掌心模组 `xd3` / `xd4`、虎口模组 `xd5`（25 个触点）。每只手现为 18 个触觉模组。左右手 link 名和传感器模组名均为 `xd3` / `xd4` / `xd5`。
- Updated `tactile_demo_xhand1pro.py` so it prints palm modules. `--fingers` now accepts `palm`. `xd5` (5 pads) outputs 10 channels (5 normal forces + 5 raw capacitance).
  更新 `tactile_demo_xhand1pro.py`：打印掌心模组。`--fingers` 新增 `palm`。`xd5`（5 个 pad）输出 10 维（5 路法向力 + 5 路原始电容）。
- Updated README / README_EN and the integration guides for the palm tactile modules.
  更新中英文 README 与集成说明，补充掌心触觉模组说明。
- Updated `tools/check_pad_poses.py` so it checks the 25 palm links on each hand. Missing palm links, missing mesh files, or mesh names that do not match the palm link names now fail the check.
  更新 `tools/check_pad_poses.py`：检查每只手 25 个掌心 link。缺掌心、缺网格，或网格文件名与掌心 link 名不一致时，检查失败。
- Updated `tools/build_xhand1pro_ts.py` and `tools/data/tashan_right_ts_reference.urdf` so a rebuild keeps the palm layout. The script copies the 25 palm links from the reference URDF.
  更新 `tools/build_xhand1pro_ts.py` 与 `tools/data/tashan_right_ts_reference.urdf`：重新生成后保留掌心布局。脚本从参考 URDF 复制 25 个掌心 link。
- Right-hand palm mesh file names match the right-hand link names: `ts_xd3_*.stl`, `ts_xd4_*.stl`, `ts_xd5_*.stl`. Because both hands share one tactile mesh folder and the left/right palm STL files are mirrored copies, the right-hand files are stored in `meshes/tactile/right/`.
  右手掌心网格文件名与右手 link 名对齐为 `ts_xd3_*.stl`、`ts_xd4_*.stl`、`ts_xd5_*.stl`。左右手共用一个触觉网格目录，且左右掌心 STL 是镜像文件，因此右手文件放在 `meshes/tactile/right/`。
- Updated `ts_sensor_lib/register_sensor.so` so the 5-pad thenar module `xd5` can be read. The 1.2.2 library accepts 10-pad TS-M-XD modules and cannot output `xd5`.
  更新 `ts_sensor_lib/register_sensor.so`，使 5 通道虎口模组 `xd5` 可以读取。1.2.2 的库按 10 通道 TS-M-XD 输出，无法给出 `xd5` 的结果。
- `VERSION`, README and README_EN are 1.3.0.
  `VERSION`、README 和 README_EN 改为 1.3.0。
- Added the two-stage palm demo `tactile_demo_palm_a.py` and shared helpers `palm_demo_common.py`. The current demo first drops a thin plate onto the fingertips and closes the fingers, then places a palm plate onto the palm and closes the fingers again. Contact debug markers are off by default; pass `--debug_vis` to show them. Palm sensor names stay `xd3` / `xd4` / `xd5`. The original `tactile_demo_xhand1pro.py` fingertip-plate demo is kept unchanged.
  新增两段式掌心示例 `tactile_demo_palm_a.py` 和共用辅助文件 `palm_demo_common.py`。当前示例先把薄板落到指尖并合拢手指，再把掌心板放到掌心并再次合拢手指。默认不显示接触调试红球，需要时加 `--debug_vis`。掌心传感器名仍为 `xd3` / `xd4` / `xd5`。原来的 `tactile_demo_xhand1pro.py` 指尖落板示例保持不变。
- Updated README / README_EN and the integration guides so the current demo command is `tactile_demo_palm_a.py`. The palm self-check now matches the two-stage demo: stage 1 palm output may be zero; after the palm plate is placed in stage 2, palm output should appear. Known limits are recorded: after stage 1 the thin plate may stand up; in both-hands mode the right-hand palm force may be weaker than the left hand; in the first half of stage 2, `xd4` / `xd5` may still be 0.
  更新中英文 README 与集成说明，当前示例命令改为 `tactile_demo_palm_a.py`。掌心自检改为与两段式示例一致：第一段掌心可以为 0；第二段掌心板放到掌心后应出现掌心输出。已知限制一并写明：第一段合拢后薄板可能立起；双手模式右手掌心受力可能弱于左手；第二段前半段 `xd4` / `xd5` 可能仍为 0。

## 1.2.2 — 2026-12-19

Based on upstream commit / 基于原始仓库 commit: `b2724aa` (Add simulation preview image)

- Added the simulation preview image to the README; updated `ts_sensor_lib/register_sensor.so` from upstream.
  README 加入仿真预览图；`register_sensor.so` 更新为上游新版本。
- Added Tashan attribution: LICENSE copyright line, NOTICE file and README credits.
  加入 Tashan 署名：LICENSE 版权行、NOTICE 文件和 README 说明。
- Install instructions now clone `roboterax/xhand1pro-tactile-sim`.
  安装说明改为克隆 `roboterax/xhand1pro-tactile-sim`。

## 1.2.1 — 2026-12-03

Based on upstream commit / 基于原始仓库 commit: `60d9804` (add xhand1pro_left_ts)

- Fixed `tools/build_xhand1pro_ts.py` and `tools/check_pad_poses.py`, which failed after the legacy model was removed; the Tashan pad-layout reference now lives in `tools/data/`.
  修复 `tools/build_xhand1pro_ts.py`、`tools/check_pad_poses.py` 在移除旧版模型后无法运行的问题；Tashan 触点布局参考文件移到 `tools/data/`。
- Integration guide: marked as verified by TashanTec, removed the open left-thumb question, updated the self-check list for the new demo.
  集成说明：标注已由 TashanTec 验证，去掉左手拇指待确认事项，按新示例更新自检清单。
- Removed leftover references to the legacy `XHAND_CFG` / USD in `model/xhand.py`.
  清理 `model/xhand.py` 中残留的旧版 `XHAND_CFG` / USD 注释。

## 1.2.0 — 2026-12-03

Based on upstream commit / 基于原始仓库 commit: `9427ed7` (update register_sensor)

- Added XHAND1 Pro left and right hand models (official URDF V1.1) with Tashan tactile pads: `model/xhand1pro/`.
  新增 XHAND1 Pro 左手、右手模型（官方 URDF V1.1）并装好 Tashan 触觉模组：`model/xhand1pro/`。
- Added Isaac Lab configs `XHAND1PRO_LEFT_CFG` / `XHAND1PRO_RIGHT_CFG` and the demo `tactile_demo_xhand1pro.py` (left / right / both hands, finger control, all 15 tactile modules per hand).
  新增 Isaac Lab 配置 `XHAND1PRO_LEFT_CFG` / `XHAND1PRO_RIGHT_CFG` 和示例 `tactile_demo_xhand1pro.py`（左手 / 右手 / 双手、手指控制、每只手 15 个触觉模组）。
- Added integration guide (`docs/XHAND1Pro_Integration_CN.md` / `_EN.md`) and model build / check scripts (`tools/`).
  新增集成说明（`docs/XHAND1Pro_Integration_CN.md` / `_EN.md`）和模型生成 / 检查脚本（`tools/`）。
- Removed the legacy right-hand model (`model/urdf`, `model/usd`, `model/meshes`, `XHAND_CFG`) and its demo `tactile_demo.py`.
  移除旧版右手模型（`model/urdf`、`model/usd`、`model/meshes`、`XHAND_CFG`）及其示例 `tactile_demo.py`。
- Fixed the "Shadow Hand" docstring in `model/xhand.py`.
  修正 `model/xhand.py` 中误写的 "Shadow Hand" 注释。
- Updated tactile library `register_sensor.so` and demo (plate on fingertips, smoother finger motion, `--no_debug_vis`); added joint velocity limits.
  更新触觉算法库 `register_sensor.so` 和示例（平板落在指尖、手指动作更平滑、`--no_debug_vis`）；增加关节速度限制。
- Verified in Isaac Sim by TashanTec.
  已由 TashanTec 在 Isaac Sim 中验证。

## 1.1.0 — 2026-12-03

Based on upstream commit / 基于原始仓库 commit: `9427ed7` (update register_sensor)

- Added English README (`README_EN.md`) with an English / 中文 language switch.
  新增英文 README（`README_EN.md`），中英文 README 可互相切换。
- Added `VERSION` file and this changelog.
  新增 `VERSION` 文件和本更新记录。
