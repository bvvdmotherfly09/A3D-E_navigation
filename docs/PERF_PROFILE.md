# 含 FAST-LIO2 的推理链路：实测时间/内存开销与优化清单

> 实测日期：2026-12-01　分支：`Host_Computer_fastlio` @ `970f1ec`
> 场景：`obst_field`（平地短任务）与 `a3d_course`（坡面 + 停滞工况）
> 机器：8 核 / 4.3 GB / 无 GPU（llvmpipe 软件渲染）的 VM
> 数据：`/tmp/perf/{field_base,course,field_noscan,field_pf4}/`（原始 CSV、console）

---

## 0. 结论（TL;DR）

1. **整机稳态 ≈ 3.2–3.5 个核（323–346% / 800%）**，实时因子 **0.96–0.98**；
   其中 Gazebo 物理+渲染约 82–99%，A3D-E 约 92–94%，FAST-LIO 仅 24–27%（均为单核百分比）。
2. **算法侧最大的开销不是 LIO，而是 A3D 的 20 Hz 重规划**：每周期 40–52 ms，
   p95 53–66 ms，已经贴住 20 Hz 的 50 ms 预算；`course` 上实际只跑到 **16.5 Hz**。
3. **FAST-LIO 本体很轻**：单帧 mapping 8.9–12.2 ms（其中 ICP 7.3–10.3 ms），
   但它每帧发布 2 路无人订阅的点云、并让 ikd-Tree 无界增长：
   **RSS +10–13 MB/min**，长跑 1 小时约 +0.6–0.8 GB，是 4 GB 机器的主要内存风险。
4. **控制链（`lower_bridge` 36% + `lower_emulator` 45%）比 LIO 还贵**，
   仿真里这 81% 的 CPU 只是把 20 Hz setpoint 转成 50 Hz `/cmd_vel`。
5. **两次 A/B 都是负结果**：关掉未使用的 `/lio/cloud_registered*`、把
   `point_filter_num` 2→4，CPU 与 ICP 时间都在噪声内（<1%）。真正有效的是
   **降 `filter_size_surf/map`、规划降频、减少 `/clock` 回调**（见 §6）。

---

## 1. 测试口径

- 采样：`/proc/<pid>/stat` 的 CPU tick + `VmRSS`，0.5 s 一次；CPU 为"单核百分比"
  （100% = 1 核，800% = 8 核）。
- 话题：自写 `rclpy` 探针按秒统计频率、`header.stamp` 相对仿真时的年龄、payload 大小。
  点云话题单独短跑测量（带点云订阅的探针自身约 30% CPU，会污染主测量）。
- 内存：结束时一次性读 `smaps_rollup` 的 PSS（共享页只算一次）+ `VmHWM`。
- 不改动被测代码：只把 `runtime_pos_log_enable` 通过独立参数文件打开，
  用 FAST-LIO 自带的分段计时器取 mapping 内部耗时。
- 每个场景先 `kill_stack.sh` 清残留，`headless:=true`、`rviz:=false`、
  `startup_spin:=false`、`drive_mode=angle`，与归档实验口径一致。

---

## 2. 架构与数据流

### 2.1 进程与话题

```
gz-sim-main (物理 + 渲染, 500 Hz 步长 2 ms)
  └─ /livox/lidar/points_raw ── livox_clean ── /livox/lidar/points  (10 Hz, 56 KB/帧, 仅有效回波)
  └─ /livox/imu (200 Hz)   /gnss/fix (10 Hz)   /clock (≈480 Hz)
        │
        └─ parameter_bridge ──┬─ fastlio_mapping ── /lio/odometry (10 Hz, 时延 ≈17 ms)
                              │                    /lio/local_map (≈4 Hz, 0.5–0.7 MB)
                              │                    /lio/cloud_registered{,_body} (10 Hz, 无人订阅)
                              ├─ a3d_e_node ── /a3d/motion_setpoint (20 Hz)
                              └─ lower_bridge (30 Hz, "V,l,r") ── lower_emulator (50 Hz) ── /cmd_vel
```

- `/clock` ≈ 480–500 Hz：直接来自 `max_step_size=0.002` 的物理步长，
  10 个 `use_sim_time` 节点每秒各处理 500 次时钟回调。
- `odom_tf` 只发 `/odom_true`（50 Hz），不参与规划。

### 2.2 FAST-LIO2 内部（每帧 10 Hz）

1. 预处理：`blind=0.40 m`、`max_range=15 m`、`point_filter_num=2`；
2. iEKF：`max_iteration=4`，`gyr_cov=1e-6`、`acc_cov=1e-3`；
3. `map_incremental()` 把降采样点插入 ikd-Tree（0.2 m 体素）；
4. `update_local_map_cloud()`：追加当前帧，每 1 s 或 ≥60k 点时整表裁剪 + 0.2 m 体素化；
5. `prune_tree_cube()`：`prune_tree_enable=false`，直接返回（树无界）；
6. 5 Hz 定时器把 ≤15 m 球发布成 `/lio/local_map`；
7. 每帧还发布 `/lio/cloud_registered`、`/lio/cloud_registered_body`（≈56 KB/帧，**无订阅者**）。

---

## 3. 时间开销

### 3.1 端到端

| 指标 | 实测 | 说明 |
| --- | --- | --- |
| 实时因子 RTF | 0.96–0.98（稳态）<br>0.86–0.88（含启动 12 s 的 75 s 窗口） | `course` 0.97 |
| `/livox/lidar/points` | 9.8 Hz，56 KB/帧 | 640×32 射线；无效回波由 livox_clean 丢弃 |
| `/lio/odometry` | 9.7–9.8 Hz，**时延 17–20 ms**（max 30–34 ms） | 含 LIO 处理 + 传输 |
| `/lio/local_map` | **3.9–4.0 Hz**（配置 5 Hz），0.5–0.7 MB/帧 | 15 m 球，约 2–3 万点（PCL XYZI 32 B/点） |
| `/a3d/motion_setpoint` | 19.5–20 Hz | 与规划周期同步 |
| `/odom_true` | 48–50 Hz | 真值记录 |
| A3D 控制环 | 20.0 Hz（field）/ **16.5 Hz**（course） | 目标 20 Hz |
| 传感器→指令（估算） | ≈ 60 ms | 17 ms 位姿 + 40–52 ms 规划 |

### 3.2 进程 CPU（稳态，t>20 s，单核百分比）

| 进程 | obst_field | a3d_course | 占比（field） |
| --- | ---: | ---: | ---: |
| `gz-sim-main`（物理+渲染） | 82.0 | 98.8 | 25% |
| `a3d_e_node` | 92.2 | 94.4 | 28% |
| `lower_emulator` | 45.2 | 44.4 | 14% |
| `lower_bridge` | 36.1 | 36.1 | 11% |
| `parameter_bridge` | 29.6 | 28.8 | 9% |
| `fastlio_mapping` | 23.8 | 26.6 | 7% |
| `livox_clean` | 6.8 | 6.6 | 2% |
| `robot_state_publisher` + `static_tf` | 12.7 | 12.4 | 4% |
| **合计** | **323.7** | **346.0** | 100% |

> 分块看：Gazebo 侧 37%、A3D 28%、控制链 25%、LIO 7%。
> 线程数：Python 节点 25 线程、`fastlio` 20、`gz` 43（Fast-DDS + OpenMP 默认池）。

### 3.3 阶段耗时

| 阶段 | obst_field | a3d_course | 备注 |
| --- | ---: | ---: | --- |
| LIO 预处理+降采样 | 0.79 ms | 0.75 ms | 每帧 |
| LIO ICP（match+solve） | 7.27 ms | 10.33 ms | 每帧，p95 13.8 / 18.1 ms |
| LIO 地图增量 | 0.84 ms | 1.07 ms | 每帧 |
| **LIO 单帧合计** | **8.90 ms** | **12.15 ms** | max 20.8 / 28.0 ms |
| A3D `_body_cloud`+规划+发布 | 40.8 ms（p50 40.9, p95 53.4） | 52.4 ms（p50 51.7, p95 65.5） | 每周期 |

注意：LIO 每帧 CPU 实测 23.8% @10 Hz ≈ 23.8 ms **CPU**，而墙钟只有 8.9 ms →
OpenMP 把 ICP 摊到约 2.5 个核上；单核受限的 RK3588 上这段会更接近 9–15 ms 墙钟。

### 3.4 最坏工况（`a3d_course`）

- 坡面 + 停滞判定阶段，A3D 周期从 40 ms 涨到 **52–66 ms**，控制环掉到 **16.5 Hz**；
- LIO ICP 从 7.3 ms 涨到 10.3 ms（地图点更多：15 m 内约 2–3 万点）；
- Gazebo 从 82% 涨到 99%（坡面几何 + 更多可见面）；
- 此时 20 Hz 的 50 ms 预算已被击穿，绕障转向会滞后。

---

## 4. 内存开销

结束时 PSS / RSS（`obst_field`，75 s）：

| 进程 | PSS | RSS | VmHWM |
| --- | ---: | ---: | ---: |
| `gz-sim-main` | 378 MB | 402 MB | 640 MB |
| `fastlio_mapping` | 157 MB | 184 MB | 184 MB |
| `a3d_e_node` | 66 MB | 102 MB | 102 MB |
| `lower_emulator` | 47 MB | 83 MB | 83 MB |
| `lower_bridge` | 45 MB | 80 MB | 80 MB |
| `parameter_bridge` | 36 MB | 63 MB | 63 MB |
| `livox_clean` / `rsp` / `static_tf` | 14 / 15 / 13 MB | 37 / 39 / 36 MB | 37 / 39 / 36 MB |
| `ros2 launch` | 40 MB | 61 MB | 61 MB |
| **合计** | **809 MB** | ≈ 1.09 GB | — |

- 系统 `MemAvailable` 最低 **1.25–1.39 GB**，未触发 swap（swap 空闲 2.4 GB）。
- **增长**（t>20 s 线性拟合）：
  - `fastlio_mapping` **+9.8 ~ +13.3 MB/min** → 约 **0.6–0.8 GB/h**（ikd-Tree 无界）；
  - `a3d_e_node` **+4.8 ~ +5.1 MB/min**（150 s 内 97→107 MB，未见平台期）；
  - `gz`、`lower_bridge`、`lower_emulator` 基本持平（±0.1 MB/min）。

![内存](perf/perf_memory.png)

> 4 GB 机器上跑 1 小时长任务，仅这两项就 +0.9–1.1 GB；`MemAvailable` 只剩 1.3 GB 时，
> 叠加 Gazebo 的 640 MB 峰值，长跑 OOM 风险是真实的。

---

## 5. 瓶颈定位

| # | 现象 | 证据 | 判断 |
| --- | --- | --- | --- |
| B1 | A3D 每 20 Hz 都对同一幅 ~4 Hz 的地图重算全图变换 + 体素 + 24 扇区规划 | 92% CPU、40–52 ms/周期，p95 超 50 ms | **算法侧第一瓶颈** |
| B2 | A3D 的 `_body_cloud` 每 tick 变换 2–4 万点再裁 6 m | `map_to_level_body` 全量、20 Hz | 与 B1 同源，可缓存 |
| B3 | `/clock` 500 Hz 驱动 10 个节点 | 480–500 Hz；`max_step_size=2 ms` | 隐性固定开销 |
| B4 | 控制链 81% CPU 只为 20→50 Hz 转换 | emulator 45% + bridge 36% | 仿真专用开销 |
| B5 | ikd-Tree 无界 + 两路无人订阅的点云 | RSS +10–13 MB/min；`scan_publish_en=true` | 内存风险 |
| B6 | LIO ICP 占 LIO 的 82% | 7.3–10.3 ms / 8.9–12.2 ms | 可降采样换速度 |

---

## 6. 优化清单

### P0（先做，收益最大，改动小）

1. **规划与地图更新解耦**（预计 A3D CPU ↓60–75%，总 CPU ↓15–20%）
   `a3d_node` 现状是 20 Hz 定时器每次都 `evaluate_planning()`；而 `/lio/local_map`
   只有 ~4 Hz。改为：地图回调里重算 `A3DResult` 并缓存，20 Hz 控制环只跑
   `_drive()` 与 D1–D4 计数器（用缓存结果）。控制频率不变，规划量降到 1/5。
2. **`_body_cloud` 按地图频率缓存**（预计再省 15–20% A3D）
   把 15 m→6 m 的坐标变换、半径滤波、体素化移到地图回调（4 Hz），
   20 Hz 环只读缓存数组。
3. **限制 A3D 的体素/DBSCAN 成本**
   - `np.unique(keys, axis=0)` → 打包成 int64 一维键再 `np.unique`（快 2–4×）；
   - `dbscan_2d` 是 O(n²) + Python 栈循环，扇区内点数 >300 时改网格聚类，
     或先按 0.35 m 体素抽稀再聚类。
4. **打开树裁剪**：`prune_tree_enable: true`（已有 `Delete_Point_Boxes` 安全路径），
   把 RSS 增速从 +10 MB/min 压到常数级；配合 `local_map_radius=15` 的球裁剪
   （`Delete_Point_Boxes` 本身有 CPU 成本，需实测增量）。
5. **`local_map_hz` 5→2**：A3D 4 Hz 已经够用，少发约 60% 的 0.6 MB 点云；
   同时把 `scan_publish_en: false`（无订阅者）。

### P1（需要标定，收益中等）

6. **LIO 降采样换速度**：`filter_size_surf/map` 0.20→0.30、`max_iteration` 4→3，
   预计 ICP 7–10 ms → 4–6 ms、LIO CPU 24%→15%。代价是 15 m 图变稀（0.57 m 走廊
   仍够，但近场坡度会抖），需要重跑 `boulder/corridor/field` 确认。
7. **`/clock` 降频**：480 Hz → 100–200 Hz（提高 `max_step_size` 或加一个 100 Hz
   clock 中继）。每个节点少 300–400 次/秒回调，预计整体省 5–10%；
   代价是物理步长变大，需要重新确认履带接触稳定性。
8. **控制链合并**：仿真里 `lower_emulator` 只是把 `V,l,r` 转 `/cmd_vel`，
   可由 `lower_bridge` 直接发 `/cmd_vel`（或把 `control_mode=direct` 的 emulator
   去掉），省约 45%。实车链路保持不动。

### P2（锦上添花 / 已验证不划算）

9. **降低 Gazebo 传感器开销**：640×32 @10 Hz 的渲染在 llvmpipe 上占 82–99%；
   批处理实验可降到 320×24 或 8 Hz，但会改变算法输入，只用于加速回归。
10. **`OMP_NUM_THREADS=1` / `OPENBLAS_NUM_THREADS=1`**：A3D 的 numpy 都是小矩阵，
    8 线程池反而增加调度；`fastlio` 的 ICP 是 8 线程，限制到 2–4 线程可能降低争用。
    未实测，建议在 RK3588 上先试。
11. **已验证的负结果（不要做）**：
    - `scan_publish_en=false`：fastlio CPU 21.1→21.6%，总 CPU 288.6→288.3%（噪声内）；
    - `point_filter_num` 2→4：ICP 7.27→7.53 ms（噪声内）——因为 0.2 m 体素
      `filter_size_surf` 才是决定匹配点数的环节，输入端抽稀不影响 ICP。

### A/B 原始数据（同一场景、同样 75 s 窗口）

| 配置 | fastlio CPU | ICP/帧 | 总 CPU | RTF |
| --- | ---: | ---: | ---: | ---: |
| 基线 | 21.1% | 7.27 ms | 288.6% | 0.88 |
| `scan_publish_en=false` | 21.6% | 7.68 ms | 288.3% | 0.86 |
| `point_filter_num=4` | 21.6% | 7.53 ms | 288.3% | 0.88 |

> 短窗口 RTF 含 12 s 启动，不能与 105 s 的 0.96 直接比；表内只用于横向比较。

---

## 7. 复现

```bash
# 采样脚本：runs/perf/（proc_sampler.py / topic_probe.py / snapshot.py / run_profile.sh）
runs/perf/run_profile.sh field 105           # obst_field，轻量探针
runs/perf/run_profile.sh course 150          # a3d_course
runs/perf/run_profile.sh field 35 --with-clouds   # 点云话题频率/体积
python3 runs/perf/analyze.py /tmp/perf/field_base
```

`runs/perf/run_profile.sh` 只覆盖 `lio_config`（打开 `runtime_pos_log_enable`）与
`log_csv/escape_csv`，不改动仓库代码；输出在 `/tmp/perf/<scenario>/`。

---

## 8. 注意事项

- 本机是 **4 GB + llvmpipe 的 VM**，CPU 数字比 RK3588 悲观；但**相对占比**
  （Gazebo > A3D > 控制链 > LIO）对移植有参考价值。
- `gz` 的 RSS 在启动 10–12 s 会冲到 578–640 MB 再回落到 400 MB，
  是 heightmap/资源加载的峰值，不要按稳态值规划内存。
- A3D 的 `proc_ms` 包含 CSV 写入与 marker 发布；`debug_dir` 打开快照会额外增加
  10–30 ms/次，本实验已关闭（`dump_max=0`）。
- 归档数据 `runs/fastlio_eval/` 未参与本次测量，未改动。
- 顺带观察：`a3d_course` 在这版 LIO-GNSS 构建上 134 s 仿真时已推进到目标 1.3 m
  （归档 run 停在 12 m），150 s 截断前未确认 ARRIVED；说明 course 的失败结论
  可能已被这版修正，建议单独复跑确认。

![CPU](perf/perf_cpu_field.png)
![时序](perf/perf_timing.png)
