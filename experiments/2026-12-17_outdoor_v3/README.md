# 2026-12-17 室外实车：关闭 GNSS 位姿修正后的五段直达 + 一段脱困对照

> 平台：LubanCat-4 / RK3588（Ubuntu 22.04，ROS 2 Humble）
> 代码：`v3-board @ ce7075c`（含 `gnss_correct: false`、`gnss_psi_auto: false`、`use_odom_twist: false`、
> `GnssFixFilter` 门控、履带 raw delta 的 IMU 短窗校验、PC 侧 GNSS 跳变门控）
> 定位：纯履带里程计（编码器 + 陀螺，经 IMU 短窗校验）+ 启动朝向协议
> （每次启动前人工把车头对齐正北 ⇒ `initial_psi = +90°`）。**导航不再用 GNSS 修位姿**
> （依据见 `V3上实车GAP与部署方案.md` §17.8 与 `bags/a3d_20261217_144814`）。
> 传感器：Livox Mid-360（10 Hz 点云 + 200 Hz IMU）、ATGM336H（1 Hz，仅用于 ENU 原点）、STM32F407 履带。

## 1. 结论（一页）

- **4 段有目标的运行全部到达**（`state=ARRIVED`，末距目标 0.85–0.90 m），全程 0 帧 ESCAPE / 0 帧 SCAN；
  轨迹 7.3–13.4 m，净位移≈轨迹长（没有原地打转）。
- 早一段 `a3d_20261217_135801`（改动前、GNSS 仍在修正位姿）**未达目标**：ESCAPE 301 帧、SCAN 145 帧，
  轨迹 15.3 m 净位移只有 2.7 m——**原地绕圈**，作对照图。
- GNSS 自报质量一直很好（23–25 星、hdop 0.7–0.8），但它每 5 s 的位移观测只有履带里程计的 1/5–1/10
  （`a3d_20261217_144814` 实测），把它关掉后位姿就稳了（§17.8）。

## 2. 数据资产

原始 bag **不进 git**（体积大，按本仓库约定只记录路径 + sha256）。

| bag | 时长 | 大小 | 结果 | `bag_0.db3` sha256 |
| --- | ---: | ---: | --- | --- |
| `a3d_20261217_151444` | 98.4 s | 572 MB | **ARRIVED**（0.85 m）**主图** | `1c1b2311dcee26e3bc369432f7bd63ead025cd7698a13a41bfecc5aebf748713` |
| `a3d_20261217_151258` | 84.0 s | 488 MB | ARRIVED（0.90 m） | `1b061c22325b1b01bbcc24823e5f1ff72df5b813aafe25118496bcb6910b66cb` |
| `a3d_20261217_151731` | 66.1 s | 383 MB | ARRIVED（0.87 m） | `e2c76db0e2368c30cfc859924f11d11e44e2206e5ef4972fdebbddc422076ceb` |
| `a3d_20261217_152202` | 57.6 s | 325 MB | ARRIVED（0.86 m） | `9f8c092294b0a41aa07b317314eae1e46e66bf9fb9f40a50f87af80b550a0e2e` |
| `a3d_20261217_135801` | 85.5 s | 499 MB | **未到**（8.59 m）ESCAPE/SCAN 对照 | `69f30dfced3ed1ebe48988e7cb904edb630ca7a7249785c836a5984ebe815d1b` |

- 打包：板子 `~/work_space_A3DE/bags/experiment_data.zip`（1.29 GB，含上面 5 段 + 12-10 的两段），
  sha256 `7aa200b589d62b6e77bf9aa1db8dccfc1727c1ef44afd23d40389cb49192f01f`（`unzip -t` 通过）。
- 未进 zip 的现场包（留在板子 `bags/`）：`a3d_20261217_144814`（GNSS 干预里程计那轮，§17.8 证据）、
  `a3d_20261217_142500`（台架）、`a3d_20261217_140117`、`a3d_20261217_144308`。
- 本目录（进 git，~3 MB）：`README.md`、`analysis/`、`data/`、`figures/`。

## 3. 指标（`data/summary.json|md`，脚本自算）

| bag | 时长 | 目标 ENU (m) | 到点距离 | 状态分布 | 轨迹长 / 净位移 | ESCAPE/SCAN 帧 | GNSS fix | 星 / hdop |
| --- | ---: | --- | ---: | --- | --- | --- | ---: | --- |
| a3d_20261217_135801 | 85.5 s | (10.43, −2.30) | 8.59 m | NAVIGATE 710 / SCAN 145 | 15.25 / 2.65 m | 301 / 145 | 81 | 23 / 0.7 |
| a3d_20261217_151258 | 84.0 s | (8.19, 1.74) | 0.90 m | NAVIGATE 513 / ARRIVED 327 | 7.47 / 7.41 m | 0 / 0 | 84 | 25 / 0.7 |
| a3d_20261217_151444 | 98.4 s | (12.65, 5.64) | 0.85 m | NAVIGATE 930 / ARRIVED 54 | 13.37 / 13.06 m | 0 / 0 | 99 | 25 / 0.7 |
| a3d_20261217_151731 | 66.1 s | (−7.43, 2.30) | 0.87 m | NAVIGATE 532 / LOW_FORCE 1 / ARRIVED 118 | 7.26 / 7.11 m | 0 / 0 | 67 | 24 / 0.8 |
| a3d_20261217_152202 | 57.6 s | (2.64, 6.16) | 0.86 m | NAVIGATE 447 / WARMUP 38 / ARRIVED 88 | 8.27 / 4.52 m | 0 / 0 | 58 | 23 / 0.8 |

## 4. 图（`figures/<bag>/{main,low,top}.png`，白底 1335×908）

由 `tools/a3de_selftest/shot_rviz.py` 自动生成（bag 回放 → rviz2 → 按"高饱和内容像素占比/居中偏移"
闭环迭代相机 → xwd 截取渲染窗）；图元说明、相机参数与图注草稿见 [`figures/README.md`](figures/README.md)，
每个 bag 的 `manifest_bag.json` 里有相机参数 + 场景包围盒（图注直接引用）。

**复现**（在 `~/work_space_A3DE`，先 `source env_a3de.sh`）：

```bash
for b in a3d_20261217_151444 a3d_20261217_151258 a3d_20261217_151731 \
         a3d_20261217_152202 a3d_20261217_135801; do
  python3 A3D-E_navigation/tools/a3de_selftest/shot_rviz.py \
      bags/$b experiments/2026-12-17_outdoor_v3/figures/$b \
      --views main,low,top --bg light --rate 2.0
done
```

## 5. 重算指标

```bash
source /opt/ros/humble/setup.bash
python3 experiments/2026-12-17_outdoor_v3/analysis/summarize.py   # → data/summary.json|md
```
（只读 `bags/a3d_20261217_*`，不需要起节点；`rclpy` 只用来反序列化 `/a3d/status` 的 JSON 串。）

## 6. 图注草稿

- **Fig. main**：`a3d_20261217_151444`（98 s）。2.5D 高程局部图（按高度着色，显示裁剪 z∈[−1,4] m、
  半径 25 m）叠加机器人、6 m 势场环带与 24 扇区 TFSH 直方条；绿线为轨迹，黄色为 ENU 目标 (12.65, 5.64) m。
  全程 13.4 m，终点距目标 0.85 m，`state=ARRIVED`。定位为编码器+陀螺里程计（GNSS 仅用于 ENU 原点）。
- **Fig. top / low**：同上场景的俯视 / 低视角。
- **Fig. escape**：`a3d_20261217_135801`（85 s，未达目标）：ESCAPE 301 帧、SCAN 145 帧，
  轨迹 15.3 m 但净位移仅 2.65 m —— 与四段直达形成对照。
