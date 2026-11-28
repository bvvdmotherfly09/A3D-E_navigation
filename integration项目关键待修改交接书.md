# integration-final 关键待修改交接书

> **适用分支**：`integration-final`（远程 `origin/integration-final`）
> **审计基线**：`1aba616`（2026-11-21，`feat(record): PC 页面「录制 / 停止录制」`）
> **算法对照主线**：`Host_Computer` `2c4246a`（2026-11-22，V1.5/V1.6）
> **编写日期**：2026-11-28
> **本轮约束**：只做**上位机算法与仿真**改进；**本轮不修改实车部署代码**。
> 本文档只登记 `integration-final` 后续必须处理的修改项、合并顺序与验收标准，
> 不代表这些修改已经完成。

---

## 0. 先看这 6 条

| # | 问题 | 影响 | 优先级 |
|---|---|---|---|
| 1 | **A3D-E 完全未合入**：没有 `a3d_e_core.py` / `a3d_e_node.py` / `scan.py` / `a3d_e_params.yaml` | 实车没有 D1–D4 脱困、侧面点链、分级逃逸；pocket 类死路只能靠 A3D 自己 | P0 |
| 2 | **angle 模式下 `/odom` 的平移速度恒为 0**：`a3d_odom` 只从 `/cmd_vel` 和 `/a3d/odom_cmd` 取平移，但 angle 模式不发 `/cmd_vel`，`lower_bridge` 也不发 `/a3d/odom_cmd` | A3D 在 `use_odom_twist=true` 下积分不到位移，规划位姿可能长期停在原点（需现场用 `/odom` 复核） | P0（安全） |
| 3 | **默认目标仍是 22 m**：`a3d_params.yaml` 的 `goal_x: 22.0`，且节点没有“收到 `/goal_pose` 才允许起步”的门控 | 没下发目标时，车可能自己往 22 m 外开 | P0（安全） |
| 4 | **稳定域/门控还是旧参数**：对称 `r_pitch_deg=20`、`r_roll_deg=20`、`flatness 0.93` | 与实车稳定域（仰 20°/俯 12°/滚转 ±10°）和主线 0.92 不一致；陡下坡/侧倾会被误判可通行 | P0 |
| 5 | **启动自转可能做两遍**：`startup_spin: true` 让 `lower_bridge` 先 `L,90×N`，而主线节点级 `SCAN` 也会转 360° | 移植 `scan.py` 时若不同时关掉 bridge 自转，会转两圈、浪费 30 s 并让定位漂移 | P0（合并时） |
| 6 | **`a3d_params.yaml` 用精确键 `a3d_node:`** | 当前只跑 `a3d_node` 可用；一旦加入 `a3d_e_node`，该文件对 A3D-E **完全不生效**，A3D-E 会退回代码默认 10°/5°/5°、0.93 | P0（合并时） |

> 第 2、3 条建议在下次上车前先用 5 分钟做一次台架/架空复核；第 1、4、5、6 条是算法合并的阻塞项。

---

## 1. 基线与主线差异审计

### 1.1 功能差异

| 能力 | `integration-final`（1aba616） | `Host_Computer`（2c4246a / V1.5） |
|---|---|---|
| A3D 七模块 | ✅ | ✅ |
| 20 Hz 规划、6 m 缓存 | ✅ | ✅ |
| 非对称稳定域 20/12/10 | ❌ 对称 20/20 | ✅ |
| flatness 门控 | 0.93 | **0.92** |
| 路径截断（首个 TI=0 起截断） | ✅（旧实现） | ✅ |
| best-path 选路（非 F_R 方向） | ✅ | ✅ |
| A3D-E（D1–D4 / ESCAPE） | ❌ | ✅ |
| 侧面点链 / 切向取点 / 侧向选择 | ❌ | ✅ |
| 分级逃逸 L1/L2/restart | ❌ | ✅ |
| 节点级 360° scan | ❌（靠 bridge `L,90×N`） | ✅ |
| 距离窗口 SSLAM（10 m） | ❌ 只有 40 s 时间窗 | ✅ |
| 导航失效看门狗（A3D 基线） | ❌ 未实现 | ✅ |
| `a3d_odom` / `gnss_fix` | ✅ | ❌（在 `a3de_deploy`） |
| `/a3d/ssmap`、`sector_publish_hz`、`map_frame` | ✅ | ❌ |
| PC 网页 / ROSBAG 录制 / `run_a3d.sh` | ✅ | ❌ |
| V1.6 96 组实验数据 | ❌ | ✅ |
| 单元测试（a3d_nav） | 仅 `test_a3d_core.py` | 25+16+4 = **45 项** |

**结论**：`integration-final` 是“实车链路最全、算法内核较旧”的分支；`Host_Computer` 是“算法最新、实车链路较旧”的分支。**不能整分支 merge**，否则会丢掉 `a3d_odom`、`/a3d/ssmap`、PC/ROSBAG 等实车独有能力；应按第 5 节做文件级移植。

### 1.2 参数差异

| 参数 | `integration-final` | `Host_Computer` | 备注 |
|---|---:|---:|---|
| `r_pitch_deg` / `r_pitch_up_deg` | 20 / — | 20 / 20 | 主线拆成上下坡 |
| `r_pitch_down_deg` | —（对称） | **12** | 实车俯角稳定域 |
| `r_roll_deg` | 20 | **10** | 实车滚转稳定域 |
| `flatness_threshold` | 0.93 | **0.92** | 保留完整 20/12/10 包络 |
| `map_window` | 40 s（time） | 40 s（仅 time 模式） | 主线默认 distance |
| `map_window_mode` | — | **distance** | |
| `map_window_dist` | — | **10 m** | 静止不清图 |
| `goal_x` | **22.0** | 22.0（launch）/ 代码默认 0 | 见 P0-3 |
| `startup_spin` | true | false | 主线改用节点 SCAN |
| `scan_enabled` | — | true | 0.6 rad/s，45 s 超时 |
| `dbscan_enabled` | true | true | |
| `icp_mode` | none | none | 实车 `robot.yaml` 用 z |
| `max_escape_time` | — | 300 s（sim）/ 420 s（robot） | 需要统一口径 |

### 1.3 参数键名（重要）

`integration-final` 的 `src/a3d_nav/config/a3d_params.yaml` 顶层是：

```yaml
a3d_node:
  ros__parameters:
    ...
```

当前只启动 `a3d_node` 时没问题；但 A3D-E 的节点名是 `a3d_e_node`，**精确键不会匹配**。合并 A3D-E 时必须改成：

```yaml
/**:
  ros__parameters:
    ...
```

并保留 `a3d_e_params.yaml` 的 `/**`。验收方式不是“看文件”，而是启动后：

```bash
ros2 param get /a3d_e_node r_pitch_down_deg   # 必须是 12.0
ros2 param get /a3d_e_node r_roll_deg         # 必须是 10.0
ros2 param get /a3d_e_node flatness_threshold # 必须是 0.92
ros2 param get /a3d_e_node escape_selector    # 必须是 sa
```

> 补充：主线曾记录过“launch 覆盖被精确块压过”的现象，但本机 Lyrical 实测是**按文件顺序后者生效**（launch 的 `/**` 临时文件在 yaml 之后，覆盖成功）。因此不要只改键名就认为万事大吉，**必须用 `ros2 param dump` 验收**。

---

## 2. P0：合并/上车前必须解决

### P0-1 A3D-E 与 V1.5 执行层未合入

**现状**：`integration-final` 没有以下文件/能力：

- `src/a3d_nav/a3d_nav/a3d_e_core.py`（D1–D4、虚拟点、SA、分层逃逸）
- `src/a3d_nav/a3d_nav/a3d_e_node.py`（继承 `A3DNode`，覆盖 `evaluate_planning`）
- `src/a3d_nav/a3d_nav/scan.py`（节点级 360° scan）
- `src/a3d_nav/config/a3d_e_params.yaml`
- `src/a3d_nav/launch/a3d_e_demo.launch.py`
- `test/test_a3d_e_core.py`、`test/test_scan.py`

**为什么必须合**：V1.6 户外 6 世界 × 2 任务 × 4 次（96 组）中，A3D-E 为 44/48，A3D 为 40/48；收益集中在 pocket（U 形死路）4/8 → 8/8。实车若只跑 A3D，pocket 类场景没有脱困手段。

**合并时不要照搬整份 `a3d_node.py`**：`integration-final` 的 `a3d_node.py` 独有 `/a3d/ssmap`、`sector_publish_hz`、`map_frame`、ROSBAG 相关发布；主线 `a3d_node.py` 没有这些。正确做法是**把主线的能力移植进 `integration-final` 的节点**，而不是反向覆盖。

**验收**：`a3d_e_node` 启动后 `/a3d_e/status` 有 `mode/reason/virtual_sector/escape_level`；`escape.csv` 有 `level` 列；sim 的 `a3d_trap.sdf` 3 seeds 能到达。

### P0-2 angle 模式定位链路断点（需现场复核）

**代码事实**：

- `a3d_node._publish_motion()`：只有 `drive_mode != 'angle'` 时才发 `/cmd_vel`；angle 模式只发 `/a3d/motion_setpoint`。
- `a3d_odom` 的平移输入只有：
  - `/cmd_vel`（`on_cmd`）
  - `/a3d/odom_cmd`（`on_wheel`，`Float64MultiArray [d_m, d_theta_rad]`）
- `lower_bridge` 没有发布 `/a3d/odom_cmd`（它只有 `/lower/cmd`、`/a3d/startup_spin_done` 两个 publisher）。

**推论**：angle 模式下 `/odom.twist.twist.linear.x` 可能恒为 0；而 `a3d_node` 默认 `use_odom_twist: true`，会用该 twist 积分 `odom_xy`。若属实，A3D 的规划位姿在 x/y 上不会前进（`icp_mode=none/z` 也不修正 x/y）。

**现场 5 分钟复核**：

```bash
# 1) 让车低速直行（或架空看指令）
ros2 topic echo /odom --field twist.twist.linear.x
# 2) 同时看 A3D 的 dist 是否真的下降
ros2 topic echo /a3d/status
```

若 `linear.x` 长期为 0：

- **快速规避**：`a3d_params.yaml` 设 `use_odom_twist: false`，让 A3D 直接使用 `/odom.pose`（GNSS 15% 拉回的位置）；这只治标。
- **正确修法**：让 `a3d_odom` 订阅 `/a3d/motion_setpoint`（或让 `lower_bridge` 发布真实履带位移 `/a3d/odom_cmd`），再用 `T` 遥测/编码器闭环修正 `v_scale`。
- **长期**：接 `robot_localization` EKF，融合 `/odom`、`/livox/imu`、`/gnss/fix`。

**验收**：直行 2 m，`/odom.pose.x` 增加约 2 m，`/odom.twist.linear.x` 非零，A3D 的 `dist` 单调下降。

### P0-3 默认目标 22 m（安全）

`a3d_params.yaml` 的 `goal_x: 22.0` 会覆盖节点代码默认的 0.0；`a3d_node` 没有 `goal_received` 门控，`/goal_pose` 只是覆盖目标。因此：

- 如果 PC 端没有及时下发 `/goal_pose`，车会以 22 m 为目标直接起步；
- `run_a3d.sh` 启动 `a3d_node` 时也没有传 `goal_x:=0`。

**建议**：

1. YAML 改 `goal_x: 0.0`、`goal_y: 0.0`；或
2. 增加参数 `require_goal: true`：未收到 `/goal_pose` 前状态为 `WAIT_GOAL`，只发布零速度；
3. `run_a3d.sh` 显式传 `-p goal_x:=0.0 -p goal_y:=0.0`，目标只由 PC 下发。

**验收**：启动后不发 `/goal_pose`，车 30 s 内位移 < 0.1 m；发目标后才进入 NAVIGATE。

### P0-4 稳定域与门控仍是旧参数

`integration-final` 的 `a3d_core.A3DParams` 只有对称 `r_pitch_deg` / `r_roll_deg`，`tfsi()` 也是对称实现；主线已改为：

- `r_pitch_up_deg = 20°`、`r_pitch_down_deg = 12°`、`r_roll_deg = 10°`；
- `flatness_threshold = 0.92`；
- 任一路径第一个 `TI=0` cell 起截断，截断后有效 cell < 2 才不候选。

**风险**：实车下坡 15° 时，旧参数会认为可通行（对称 20°），但实车稳定域只允许 12°；侧倾 15° 也会被旧参数放行。这属于安全边界，不是“调参偏好”。

**合并方式**：`a3d_core.py` 用主线版本；`A3DParams` 字段改名后，`a3d_node.py` 的参数声明、`a3d_e_core.py` 的构造、`_stability_margin`、`plot_debug.py` 都要同步。

### P0-5 启动自转双份

`integration-final`：

- `a3d_params.yaml`：`startup_spin: true`；
- `lower_bridge`：`startup_spin_deg=360`，`startup_spin_chunk_deg=180`（默认）；
- `a3d_node`：`spin_done = not (drive_mode == 'angle' and startup_spin)`，等 bridge 的 `/a3d/startup_spin_done`。

主线：

- `startup_spin: false`；
- 节点级 `scan.py`：`scan_rate=0.6 rad/s`、`scan_angle_deg=360`、`scan_timeout=45 s`；
- 启动前一次、每次 ESCAPE 进入/重启一次。

**合并时必须同时改**：

```yaml
startup_spin: false
scan_enabled: true
scan_before_escape: true
```

并让 `lower_bridge` 的 `startup_spin_deg:=0`（或 launch 覆盖）。否则会出现“bridge 转 360° + 节点再转 360°”，约多 10–30 s，且 `a3d_odom` 的 yaw 漂移更大。

### P0-6 看门狗与 A3D-E 的失效语义

`integration-final` **没有** A3D 基线的 `failure_watchdog`（`failure_window`、`failure_displacement`、`failure_osc_*` 均未实现）。主线：

- A3D 基线：`failure_watchdog=true`，10 s 窗口位移 <0.5 m 或 3 次 >90° 反转 → `FAILED`，停车；
- A3D-E：`failure_watchdog=false`，由 D1–D4/ESCAPE/ABORT 接管。

合并时不要只加 `a3d_e` 而保留旧的“无看门狗”行为；否则 A3D 基线和 A3D-E 的失效语义都不完整。建议：

- `a3d_node` 增加看门狗（默认 true）；
- `a3d_e_params.yaml` 设 `failure_watchdog: false`；
- `/a3d_e/status` 里区分 `FAILED`（基线）与 `ABORT`（逃逸超限）。

---

## 3. P1：实车稳定性与场景短板

### 3.1 窄门（gate）场景是 A3D-E 的已知短板

V1.6 结果：

| 场景/任务 | A3D | A3D-E |
|---|---:|---:|
| gate / A（偏置 1.6 m 门洞，正后方目标） | 1/4 | **0/4** |
| gate / B | 4/4 | 4/4 |
| pocket / A（U 形死路） | 0/4 | **4/4** |
| pocket / B | 4/4 | 4/4 |

原因：gate A 的逃逸虚拟点会把车带离门口，之后进入 wall-follow；A3D 的终点误差均值反而更小（约 4.6 m）。**不要**为了 gate 把 `phase_stop_deg` 或 `vp_dist_max` 全局改小，否则 pocket 的收益会回退。建议增加“门口附近抑制逃逸”的判据（例如目标扇区 ±2 的 `h` 在 1 m 内连续改善时，ESCAPE 进入冷却），并在 `obst_gate.sdf` 上做 4 seeds 回归。

### 3.2 地图保持：40 s 时间窗 → 距离窗

`integration-final` 仍用 `map_window: 40.0`（时间窗），`local_map` 没有 `window_mode= distance`。主线实测：静止 40 s 会把地图“老化”清空，卡住时越等越糟。建议移植：

- `map_window_mode: distance`
- `map_window_dist: 10.0`
- `map_window_ticks: 400`（仅 ticks 模式）

实车速度慢，10 m 窗口比 40 s 更稳；但要注意长时间原地扫描时地图不老化，需配合 `prune()` 的半径裁剪。

### 3.3 GNSS / 里程融合

`a3d_odom` 当前是：

- yaw：IMU 陀螺积分（启动 1 s 零偏校准）；
- 位置：GNSS 局部 ENU，每次 fix 以 **15%** 拉回 `x/y`；
- 无 GNSS：IMU 加速度弱补偿 + 履带/`cmd_vel` 推算（但见 P0-2，平移输入可能断）。

建议：

1. 先修 P0-2，保证有平移输入；
2. 给 `/odom` 的 `pose.covariance` / `twist.covariance` 填可信值（现在 x/y 是 0.05，过于乐观）；
3. GNSS 丢失时把拉回权重降为 0，并发布 `gnss_alive=false` 状态；
4. 后续接 EKF，而不是继续加启发式。

### 3.4 20 Hz 与 RK3588 热约束

主线实测 A3D 单帧中位数 28.9 ms（N=24，x86），20 Hz 有余量；RK3588 上要复测：

- `control_rate_hz=20`、`a3d_voxel=0.20` 保持不变；
- 上板后先跑 `ros2 topic hz /a3d/motion_setpoint`（注意 RUNBOOK 说不要频繁 topic 探测，只在短时间测）；
- 温度 80–84°C 时降 `scan_rate` 或把 `control_rate_hz` 降到 15，不要降 `r_max`（会改变算法语义）。

### 3.5 QoS / 仿真时间

- 点云用 `BEST_EFFORT` + `KEEP_LAST(5)`；实车 Livox 驱动也是 BEST_EFFORT，保持一致；
- IMU 队列 100、odom 20；
- `use_sim_time`：仿真 true，实车 false；
- `/a3d/startup_spin_done` 是 `TRANSIENT_LOCAL`，实车若重启 bridge，节点要能重新收到。

---

## 4. P2：文档与运维

| 项 | 现状 | 建议 |
|---|---|---|
| `README.md` | 仍是仿真 README，没有实车 1aba616 的 A3D 栈说明 | 增加“实车分支”入口，指向 `tools/A3D_RUNBOOK.md` |
| `run_a3d.sh` | 硬编码 `/home/cat/work_space_A3DE` | 改为 `$(dirname "$0")` 或 `$HOME`；换用户/换板子会直接失败 |
| `docs/SIM_CONFIG.md` | 不在 `integration-final` | 合并算法时从主线带入，并同步 20/12/10、0.92、`w_rear=2.5`、`max_escape_time=300/420` |
| `docs/A3D_E.md` | 不在 `integration-final` | 合并 A3D-E 时一并带入 |
| `tools/SLAM_NAV.md` | 已标注“部分过时”，但仍描述 Nav2 链路 | 明确“Nav2 已移除，A3D 为唯一导航器” |
| ROSBAG 话题 | 已录 `/a3d/ssmap`、`/a3d/status`、`/a3d/sectors` 等 | 合并后确认 `/a3d_e/status`、`escape.csv` 也进 bag 或旁路记录 |
| 单元测试 | 仅 `test_a3d_core.py` | 带入 `test_a3d_e_core.py`、`test_scan.py`，并加一个 `test_odom_twist.py` 回归 P0-2 |

---

## 5. 建议的合并方案（后续执行，不在本轮）

### 5.1 分支与提交

```bash
# 从 integration-final 拉工作分支，不要直接改 integration-final
git switch -c merge/a3de-v15 origin/integration-final
```

建议先给 `integration-final` 打一个保护 tag（或在远程保留 `1aba616` 作为回滚点）。

### 5.2 文件级移植清单

| 目标文件 | 来源 | 方式 | 注意 |
|---|---|---|---|
| `src/a3d_nav/a3d_nav/a3d_core.py` | `Host_Computer` | 覆盖 | 非对称 `tfsi`、截断、best-path；同步字段改名 |
| `src/a3d_nav/a3d_nav/a3d_e_core.py` | `Host_Computer` | 新增 | 依赖新 `A3DParams` / `A3DResult` |
| `src/a3d_nav/a3d_nav/a3d_e_node.py` | `Host_Computer` | 新增 | 继承 `A3DNode`，保留 `ssmap`/`sector` |
| `src/a3d_nav/a3d_nav/scan.py` | `Host_Computer` | 新增 | 纯算法，无 ROS 依赖 |
| `src/a3d_nav/a3d_nav/a3d_node.py` | 两边 | **三方合并** | 保留 `map_frame`、`ssmap_publish_hz`、`sector_publish_hz`、bag；移植 hook/scan/20 Hz/看门狗/`motion_command` |
| `src/a3d_nav/a3d_nav/local_map.py` | 两边 | 合并 | 保留 `surface()`（`/a3d/ssmap` 依赖）；加 distance window |
| `src/a3d_nav/config/a3d_params.yaml` | 两边 | 合并 | 改 `/**`；20/12/10、0.92、distance 10 m、`scan_*`、`failure_*` |
| `src/a3d_nav/config/a3d_e_params.yaml` | `Host_Computer` | 新增 | `/**`；`w_rear=2.5`、`phase_stop_deg=30`、`nested_escape` |
| `src/a3d_nav/launch/a3d_e_demo.launch.py` | `Host_Computer` | 新增 | 仿真用；实车用 `ros2 run a3d_e_node` |
| `src/a3d_nav/test/test_a3d_e_core.py` | `Host_Computer` | 新增 | 16 项 |
| `src/a3d_nav/test/test_scan.py` | `Host_Computer` | 新增 | 4 项 |
| `src/ugv_gazebo/launch/sim.launch.py` | `Host_Computer` | 视需要 | `spawn_z:=auto`、`steering_efficiency=1.0` |
| `src/ugv_description/urdf/ugv.urdf.xacro` | 两边 | 核对 | `steering_efficiency` 必须 1.0；`track_contact_l=0.13` |

**不要整文件覆盖的**：`a3d_node.py`、`local_map.py`、`a3d_params.yaml`、`a3d_demo.launch.py`。

### 5.3 明确保留的 `integration-final` 独有能力

- `a3d_odom.py` / `gnss_fix.py`（含 `/gnss/status`）
- `a3d_bringup/`（`livox_bridge_tx.py`、`cmd_vel_uart.py`、`save_cloud.py`）
- `pc/`（Windows 监视器、网页、急停、ROSBAG 按钮）
- `tools/`（`run_a3d.sh`、`bridge_tx.sh`、`web_ui.py`、`A3D_RUNBOOK.md`）
- `a3d_node` 的 `/a3d/ssmap`、`sector_publish_hz`、`map_frame`
- `lower_bridge` 的急停闩锁、`direct V` 心跳

### 5.4 合并顺序（建议）

1. **先参数与核心算法**：`a3d_core.py` + `a3d_params.yaml`（改 `/**`），跑 `test_a3d_core.py`。
2. **再加 scan + A3D-E**：`scan.py`、`a3d_e_core.py`、`a3d_e_node.py`、`a3d_e_params.yaml`，跑 45 项单测。
3. **再改 `a3d_node.py`**：hook、20 Hz、看门狗、`motion_command`、scan 状态机；保留 ssmap/sector/bag。
4. **最后动 `local_map.py`**：distance window + `surface()` 兼容。
5. **仿真回归**：`a3d_trap` 3 seeds、`a3d_concave` 3 seeds、`a3d_valley` auto、`obst_pocket`/`obst_gate` 各 2 seeds。
6. **实车链路回归**（本轮不做）：`/odom` twist、`/goal_pose` 门控、`/a3d/ssmap`、ROSBAG。

### 5.5 验收清单

- [ ] `colcon build --packages-select a3d_nav` 通过
- [ ] `colcon test --packages-select a3d_nav`：25+16+4 = **45 项全过**
- [ ] `ros2 param get /a3d_e_node r_pitch_down_deg` = 12.0
- [ ] `ros2 param get /a3d_e_node r_roll_deg` = 10.0
- [ ] `ros2 param get /a3d_e_node flatness_threshold` = 0.92
- [ ] `ros2 param get /a3d_e_node escape_selector` = sa
- [ ] `a3d_trap.sdf` 3 seeds 至少 3/3 ARRIVED（V1.5 基线）
- [ ] `a3d_concave.sdf` 3 seeds 至少 2/3 ARRIVED
- [ ] `a3d_valley.sdf` `spawn_z:=auto` ARRIVED（0.44 m 级别）
- [ ] 不发 `/goal_pose` 时车不动（P0-3）
- [ ] 直行 2 m，`/odom` 平移非零、A3D `dist` 下降（P0-2）
- [ ] `/a3d/ssmap`、`/a3d/status`、`/a3d/sectors` 仍正常发布（不丢 bag）
- [ ] `run_a3d.sh` 不再含 `/home/cat` 硬编码

---

## 6. 风险与回滚

| 风险 | 说明 | 回滚 |
|---|---|---|
| 参数键名改动导致旧行为变化 | `/**` 会让 `a3d_node` 也走同一套；若有节点级覆盖，需重新核对 | 保留 `a3d_params_legacy.yaml`，launch 可切 |
| 非对称稳定域使可通行区域变小 | 下坡 12° 比 20° 严格，某些旧路线会判不可通行 | 用 `r_pitch_down_deg` 单参数回退到 20 做 A/B |
| scan 与 bridge 自转叠加 | 转两圈、地图重复、yaw 漂移 | `startup_spin:=false` + `startup_spin_deg:=0` 立即回退 |
| 看门狗误触发 | 低速/粗糙地形可能 10 s 位移 <0.5 m | `failure_grace` / `failure_window` 调大，或 A3D-E 关闭 |
| `a3d_odom` 改动影响定位 | 平移源从 `/cmd_vel` 改为 setpoint，尺度需标定 | `v_scale`/`w_scale` 参数化，bench_turn 复标 |
| 整分支 merge 丢实车功能 | 已避免；用文件级移植 | 保留 `1aba616` tag，`git revert` 单提交 |

---

## 7. 附录

### A. 关键提交（`Host_Computer`，仅供参考，不建议直接 cherry-pick）

| 提交 | 内容 |
|---|---|
| `7f0dfff` | 20 Hz 解耦规划 + 6 m 缓存 |
| `c3a3e50` | 硬可通行门控 |
| `dd79368` | 20/12/10 稳定域、后半球逃逸 |
| `717ac11` | D3/D4 进度门控 |
| `de9040a` | 随机后侧点 + 距离窗口 SSLAM |
| `7070241` | 同侧 waypoint 链 |
| `2fa312f` | 切向取点 |
| `51da259` | 侧向选择 + 目标扇区自由退出 |
| `6643042` | `goal_envelope` 接线、虚拟点避开 0/180 |
| `f0af60a` | D4 只看 0° path |
| `cb38bd3` | 参数文件改 `/**` |
| `5adf545` | auto 出生高度 + 分级逃逸 |
| `717d256` | 节点级 360° scan + 绕圈兜底 |
| `f5c2c65` | 转向增益 1.0 + emulator 零速修复 |
| `a65cca7` | V1.5 发布 |
| `e35afa6` | V1.6 96 组户外数据 |

### B. 话题对照（实车）

| 话题 | 方向 | 备注 |
|---|---|---|
| `/livox/lidar` | 雷达 → A3D | `PointCloud2`，实车驱动 |
| `/livox/imu` | 雷达 → A3D/odom | 200 Hz |
| `/gnss/fix`、`/gnss/status` | GNSS → odom | `gnss_fix.py` |
| `/odom` | `a3d_odom` → A3D | 需修 P0-2 |
| `/a3d/motion_setpoint` | A3D → bridge | `Twist` |
| `/a3d/status`、`/a3d/sectors`、`/a3d/ssmap` | A3D → PC/bag | `ssmap` 2 Hz |
| `/a3d_e/status` | A3D-E → PC | 合并后新增 |
| `/a3d/startup_spin_done` | bridge → A3D | `TRANSIENT_LOCAL` |
| `/lower/cmd`、`/lower/reply` | bridge ↔ 仿真 | ASCII |
| `/cmd_vel` | 仅 velocity 模式 | angle 模式无发布者 |

### C. 复现命令（仿真，合并后验收）

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash

# 单元测试
colcon test --packages-select a3d_nav --event-handlers console_direct+

# trap：A3D-E 3 seeds
for s in 1 2 3; do
  ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
    world:=a3d_trap.sdf goal_x:=22 goal_y:=0 spawn_z:=2.4 \
    escape_selector:=sa sa_seed:=$s \
    log_csv:=$HOME/.ros/handover_trap_$s.csv
done

# valley：auto 出生
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_valley.sdf goal_x:=32 goal_y:=0 spawn_z:=auto \
  log_csv:=$HOME/.ros/handover_valley.csv
```

---

## 8. 交接结论

`integration-final` 的**实车链路**（GNSS/odom/PC/ROSBAG/runbook）是资产，**算法内核**落后主线一个版本。下一步不是“把 Host_Computer merge 过来”，而是：

1. 先修 P0-2 / P0-3 两个安全项（可在不动算法的情况下完成）；
2. 再按第 5 节把 V1.5 的 A3D-E、scan、非对称稳定域、distance window 移植进来；
3. 用第 5.5 节验收，再上车。

本轮（2026-11-28）只做上位机算法与仿真改进，**不修改本分支的实车部署代码**；本文档作为后续 integration 工作的入口和检查表。
