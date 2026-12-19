# Changelog / 更新记录

Version format / 版本号格式: `MAJOR.MINOR.PATCH`

- **MAJOR / 主版本**: aligned with the upstream [TashanTec/XdTactiSim](https://github.com/TashanTec/XdTactiSim) release. Upstream has no version number yet, so its current code is treated as 1.
  与原始仓库对齐。原始仓库目前没有版本号，当前代码视为 1。
- **MINOR / 次版本**: our own feature changes. 我们自己的功能修改。
- **PATCH / 修订号**: our own bug fixes. 我们自己的 bug 修复。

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
