# 2026-11-30 试车（第 1 场）：数据与可复现脚本

> 目的：查清这一轮"车跑到离目标 4 m 就再也不靠近、`dist` 钉在 15 m、最后 `NAVIGATION FAILED`"的原因。
> 结论写在 [`ANALYSIS.md`](ANALYSIS.md)。

## 1. 测试条件

| 项 | 值 |
|---|---|
| 平台 | LubanCat-4 / RK3588，Ubuntu 22.04，ROS 2 Humble |
| 代码 | `integration-final` @ `95bb7eb`（板上 `~/work_space_A3DE/a3de_host/src/a3d_nav` 与之逐字节相同）|
| 参数 | `src/a3d_nav/config/a3d_params.yaml`（N=24, r=1–6 m, cell=1.0 m, 20/12/10°, flatness 0.92, `icp_mode: none`, `use_odom_twist: false`, 看门狗 10 s/0.5 m, `recover_max=3`）|
| 传感器 | Livox Mid-360（安装高 195 mm、前倾 5°），ATGM336H GNSS（1 Hz，实测 sats 19–26 / hdop 0.7），STM32 履带 |
| 场景 | 室外空旷地面；目标 `(-13.47, -7.38)` m；中途点了 4 次「清空地图」 |
| 录制 | `bags/a3d_20261130_122621`（144.4 s / 835 MB）、`bags/a3d_20261130_122925`（151.1 s / 873 MB）|
| 日志 | `~/.a3d_run/{a3d,lower,odom,gnss,webui,tf,bridge}.log` |

## 2. 结论（三条，详细论证见 ANALYSIS.md）

1. **根因①（代码 bug）**：`self.pose` 与 `self.map.pose` 是同一个 ndarray，
   而 `_start_recovery()` / `_on_clear_map()` 都是**先 `map.clear()` 再读 `self.pose`** →
   位姿被清成 `(0,0)`。bag1 在 `t=51.37 s` 从 `(-9.48,-8.09)` 跳到 `(0.00,0.00)`，
   `dist` 由 **4.05 m 平移到 15.36 m**（= `|goal|`），之后再也没能靠近目标。
2. **根因②（实车链路）**：启动 360° 自转第一段 `L,90` 就被下位机回 `ERR`，
   `lower_bridge` 直接 `_finish_spin()` 宣布完成 → **初始全景地图一张都没建**。
3. **根因③（算法层）**：91% 的扇区被"截断"逻辑砍掉，其中 34% 在第 0 个 cell 就被砍
   → 该扇区 `h=0`。主因不是坡度（`flatness` 中位 0.983、0 帧低于 0.92）、也不是 DBSCAN，
   而是 **`max_cell_height_range=0.45 m` 的 z 极差判据**（38% 的远端 cell 被误判成"立面"）
   加 **`h` 要求 `n_usable>=2`**（只剩 1 格的扇区直接算 0 分）。

> 11-29 的三个修复（`yaw_source: auto` 退回 `/odom`、GNSS 新息+重锚、看门狗可自愈）
> **本轮都确认生效**，不是这一轮的病因。

## 3. 数据

原始 bag 1.7 GB，本目录只放诊断子集（2.4 MB）：

```
data/csv/
├── a3d_<ts>_status.csv            # state/dist/theta/v_ratio/候选数/位姿/恢复计数
├── a3d_<ts>_status_h.csv          # 24 个扇区的 h（逐帧）
├── a3d_<ts>_status_flatness.csv   # 24 个扇区的 flatness（逐帧）
├── a3d_<ts>_odom_status.csv       # GNSS 门控 + 指令 vs IMU 二重确认
├── a3d_<ts>_odom.csv              # /odom 位姿与 twist（50 Hz）
├── a3d_<ts>_setpoint.csv          # /a3d/motion_setpoint
├── a3d_<ts>_gnss.csv              # 经纬度 + ENU + sats/hdop
├── a3d_<ts>_ssmap_cells.csv       # SS-Map 观测格数（2 Hz）
├── a3d_<ts>_events.csv            # /a3d/map_cleared
├── a3d_<ts>_meta.json             # 时长 / 行数 / 起止 unix
└── index.json  summary.json  summary.md  gnss_cross_bag.json
```

## 4. 脚本（`analysis/`，只需 ROS 2 humble 环境，不需要雷达、不动车）

| 脚本 | 作用 |
|---|---|
| `export_csv.py` | bag → 诊断 CSV |
| `summarize_bags.py` | CSV → 每包摘要 |
| `replay_eval.py` | 把 `/a3d/ssmap` 转回车体系、喂回**部署版 `a3d_core.evaluate`**，复算 `valid_cells`（与 bag 记录基本一致，验证离线复算可信）|
| `diag_truncation.py` | 拆开 24 个扇区，统计"为什么被截断"（z 极差 / 坡度 / 点数不足）|
| `sweep_params.py` | 扫参：`max_cell_height_range` / `min_points` / `dbscan` / `min_path_cells` / `cell_size` |
| `sweep_variants.py` | 扫算法变体：`h` 的 `n_usable>=2 → >=1` 等 |

```bash
source /opt/ros/humble/setup.bash
cd <repo>/experiments/2026-11-30_outdoor
python3 analysis/replay_eval.py    ../../../bags/a3d_20261130_122621/bag/bag_0.db3
python3 analysis/diag_truncation.py ../../../bags/a3d_20261130_122621/bag/bag_0.db3
```
