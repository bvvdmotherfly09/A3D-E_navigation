# 2026-11-29 室外实车测试：分析与数据

> 目的：查清"导航跑一段 → 车原地不动 → 清图后又跑一段 → 又停"的原因。
> 结论写在 [`ANALYSIS.md`](ANALYSIS.md)，这里是数据与可复现脚本。

## 1. 测试条件

| 项 | 值 |
|---|---|
| 平台 | LubanCat-4 / RK3588，Ubuntu 22.04，ROS 2 Humble |
| 代码 | `integration-final` @ `d3d688a`（本次修复前的版本） |
| 参数 | `src/a3d_nav/config/a3d_params.yaml`（`/**`：N=24, r=1–6 m, cell=1.0 m, 20/12/10°, flatness 0.92, `icp_mode: none`, `use_odom_twist: false`, 看门狗 10 s/0.5 m） |
| 传感器 | Livox Mid-360（安装高 195 mm、前倾 5°），ATGM336H GNSS（1 Hz），STM32 履带底盘 |
| 场景 | 室外空旷地面，多段换场地，中途手动下发目标 / 解锁底盘 / 清空地图 |
| 时间 | 2026-11-29 19:32–20:06（6 段录制，共约 282 s） |

## 2. 结论（详细论证见 ANALYSIS.md）

1. **不是点云拼接糊了**：`flatness` 中位数 0.996、6 段里 0 帧低于 0.92；SS-Map 表面密度
   均匀 ≈44 点/m²（=0.15 m 网格满格值），1–9 m 无空洞。
2. **GNSS 门控被一次大位移永久锁死**（当时的实现 bug）：记录里有 4 次
   3.5 / 18.7 / 13.7 / 6.9 m 的单步跳变（换场地），第一跳之后 `used` 冻结在 151、
   `jumps` 累计 292 帧、状态永久 `degraded` → 位姿失去绝对校正。
3. **A3D 只有约 1/4 的 cell 可用**：地面被雷达按"环"采样（环半径约
   1.1/1.35/1.77/2.5/4.5 m，与 1 m cell 同量级），每个 cell"要么几百点、要么 0 点"；
   `valid_cells` 28–46/120、`h` 中位数 0、`candidates` 7–13/24。可用方向太少 →
   规划方向在少数扇区之间跳变 → **看门狗判"振荡" → 永久 FAILED**（4 次
   `NAVIGATION FAILED: oscillation: 5–11 heading flips / 10s`）。
4. 现场"点清空地图又能跑"是因为 `_on_clear_map` 顺手复位了 `failed`，不是地图像素的问题。

> 后续：[`../2026-11-29_outdoor_run2/`](../2026-11-29_outdoor_run2/) 的第 2 场测试查出
> **真正让"拼接错乱"成立的原因** —— Livox Mid-360 的 IMU 不提供姿态
> （`orientation` 恒为单位四元数），而 `a3d_node` 拿它当航向，导致地图 yaw
> 全程 0、转弯时点云按"没转"插入。已修（`yaw_source: auto` 退回 `/odom`）。

已在后续提交（`1e337f4`）修复：GNSS 门控改**新息 + 重锚**、看门狗改成**可自愈**
（停车 → 清图 → 原地转一圈补图 → 重试），详见 `ANALYSIS.md` 第五节。

## 3. 数据

原始 bag **1.7 GB**（`/livox/lidar` 1.46 GB、`/a3d/ssmap` 110 MB、`/a3d/markers` 30 MB），
超过 GitHub 单文件 100 MB 的限制，因此本目录只放**诊断子集**：

```
data/
├── csv/                              # 每个 bag 的完整诊断信号（2.2 MB，可直接用 pandas 读）
│   ├── a3d_<ts>_status.csv           # state/dist/theta/v_ratio/候选数/位姿/恢复计数
│   ├── a3d_<ts>_status_h.csv         # 24 个扇区的 h（逐帧）
│   ├── a3d_<ts>_status_flatness.csv  # 24 个扇区的 flatness（逐帧）
│   ├── a3d_<ts>_odom_status.csv      # GNSS 门控 state/sats/hdop/used/rejected/jumps/innov/reanchors
│   │                                 #   + 指令 vs IMU 二重确认 blocked/acc_lp/jitter
│   ├── a3d_<ts>_odom.csv             # /odom 位姿与 twist（50 Hz）
│   ├── a3d_<ts>_setpoint.csv         # /a3d/motion_setpoint（指令 v/w）
│   ├── a3d_<ts>_gnss.csv             # 经纬度 + 该 bag 内的 ENU + sats/hdop
│   ├── a3d_<ts>_ssmap_cells.csv      # SS-Map 观测格数（2 Hz）
│   ├── a3d_<ts>_events.csv           # /a3d/map_cleared 事件
│   ├── a3d_<ts>_meta.json            # 时长 / 行数 / 起止 unix 时间
│   ├── index.json  summary.json  summary.md        # 汇总
│   └── gnss_cross_bag.json           # 跨 bag 的缺口与跳变（关键证据）
└── slim/                             # 同样的 bag 只保留低带宽话题（3.9 MB，可 ros2 bag play）
    └── a3d_<ts>/{bag_0.db3,metadata.yaml}
```

**瘦包包含**：`/a3d/status`、`/odom/status`、`/a3d/motion_setpoint`、`/a3d/sectors`、
`/a3d/theta`、`/a3d/v_ratio`、`/a3d/map_cleared`、`/gnss/fix`、`/gnss/status`。
**未包含**：`/livox/lidar`、`/livox/imu`、`/a3d/ssmap`、`/a3d/markers`、`/tf`、`/odom`（后者已进 CSV）。

## 4. 复现

```bash
# 0) 环境（反序列化需要 ROS 2；纯看 CSV 的脚本不需要）
source /opt/ros/humble/setup.bash

# 1) 从原始 bag 导出 CSV（原始 bag 不在仓库里，需要现场机器上的 bags/）
python3 analysis/export_csv.py ~/work_space_A3DE/bags data/csv

# 2) 每 bag 摘要 + 跨 bag GNSS 连续性
python3 analysis/summarize_bags.py data/csv data/

# 3) 出图
python3 analysis/make_figures.py data/csv figures

# 4) 门控行为对比（旧：对上次接受的 fix 判跳变；新：新息 + 重锚）
python3 analysis/replay_gate.py data/csv --out data/gate_replay.json
```

`replay_gate.py` 的实际输出（即 `data/gate_replay.json`）：

| 行为 | used | rejected | jumps | 重锚 | 末状态 |
|---|---:|---:|---:|---:|---|
| 旧（当时实现） | 40 | 236 | 236 | 0 | **degraded（锁死）** |
| 新（新息 + 重锚） | 240 | 40 | 40 | 4 | **ok** |

坐标说明：离线没有真实推算位姿，`replay_gate.py` 用"被接受的 fix 按 15% 拉回"近似
当时 `a3d_odom` 的行为，只用于演示"旧实现会被一次大位移锁死、新实现能重锚"，
不是精度评估。

## 5. 图

- `figures/fig1_state_timeline.png`：6 段录制的时间线（状态底色 / 目标距离 / 指令速度），
  能直接看到 `NAVIGATE` 只占 ~20%，其余全是 `FAILED`。
- `figures/fig2_gnss_gate.png`：左 = 门控累计 `used`/`rejected`/`jumps`
  （`used` 冻结在 151 而 `rejected` 一路涨 = 锁死特征）；右 = 原始 GNSS 轨迹，
  红箭头标出 >2 m 的单步跳变（换场地）。

## 6. 数据缺口与限制

- 原始点云 / SS-Map 未上传（体积原因）。若需要，可在现场机器上用
  `ros2 bag convert` 自行导出，或在 GitHub Release 里放压缩包（单个 < 2 GB）。
- 本次录制**没有** `/a3d/map_cleared` 事件：两次人工清图发生在录制段之间，
  所以 `events.csv` 为空；清图效果只能从状态机从 `FAILED` 跳回 `NAVIGATE` 看出。
- 底盘 `/lower/cmd`、`/lower/reply` 未进 bag（当时的录制话题表里没有这两条），
  因此无法从数据侧核对"指令是否真的送达底盘"。
