# integration-final 关键待修改交接书

> **适用分支**：`integration-final`（远程 `origin/integration-final`）
> **审计基线**：`1aba616`（2026-11-21，`feat(record): PC 页面「录制 / 停止录制」`）
> **算法对照主线**：`Host_Computer` `2c4246a`（2026-11-22，V1.5/V1.6）
> **编写日期**：2026-11-28
> **修订**：2026-11-28 v2 —— **P0-7 实车定位拉扯（现场已遇到）升级为最高优先**；
> 新增 **P0-8 PC 端手动清空 local-map**。
> **本轮约束**：只做**上位机算法与仿真**改进；**本轮不修改实车部署代码**。
> 本文档只登记 `integration-final` 后续必须处理的修改项、合并顺序与验收标准，
> 不代表这些修改已经完成。

---

## 0. 先看这 8 条

| # | 问题 | 影响 | 优先级 |
|---|---|---|---|
| 1 | **A3D-E 完全未合入**：没有 `a3d_e_core.py` / `a3d_e_node.py` / `scan.py` / `a3d_e_params.yaml`；且 `a3d_params.yaml` 仍是 `a3d_node:` 精确键 | 实车没有 D1–D4 脱困、侧面点链、分级逃逸；即使加入 A3D-E，A3D 参数也不会继承（会退回 10/5/5、0.93） | P0 |
| 2 | **angle 模式下 `/odom` 的平移速度恒为 0**：`a3d_odom` 只从 `/cmd_vel` 和 `/a3d/odom_cmd` 取平移，但 angle 模式不发 `/cmd_vel`，`lower_bridge` 也不发 `/a3d/odom_cmd` | A3D 在 `use_odom_twist=true` 下积分不到位移，规划位姿可能长期停在原点（需现场用 `/odom` 复核） | P0（安全） |
| 3 | **默认目标仍是 22 m**：`a3d_params.yaml` 的 `goal_x: 22.0`，且节点没有“收到 `/goal_pose` 才允许起步”的门控 | 没下发目标时，车可能自己往 22 m 外开 | P0（安全） |
| 4 | **稳定域/门控还是旧参数**：对称 `r_pitch_deg=20`、`r_roll_deg=20`、`flatness 0.93` | 与实车稳定域（仰 20°/俯 12°/滚转 ±10°）和主线 0.92 不一致；陡下坡/侧倾会被误判可通行 | P0 |
| 5 | **启动自转可能做两遍**：`startup_spin: true` 让 `lower_bridge` 先 `L,90×N`，而主线节点级 `SCAN` 也会转 360° | 移植 `scan.py` 时若不同时关掉 bridge 自转，会转两圈、浪费 30 s 并让定位漂移 | P0（合并时） |
| 6 | **看门狗与 A3D-E 失效语义不完整**：`integration-final` 没有 A3D 基线 `failure_watchdog` | 卡住时没有 `FAILED`，A3D-E 也没有正确的 `ABORT` 边界 | P0（合并时） |
| 7 | **实车定位是“GNSS 15% 硬拉回 + IMU 陀螺 + 履带推算”，不是 EKF；GNSS 多径/丢星时与履带推算互相拉扯（现场已遇到）** | 位姿台阶/回拉、`theta_R` 抖、画龙、树下/墙边反复修正；丢星后 x/y 几乎不动，恢复后一次性跳回 | **P0（已复现）** |
| 8 | **PC 端没有手动清空 local-map 的入口**：搬运机器人后旧点云残留，没有 ROS 接口可清 | 幽灵障碍、ICP 拉偏、A3D 误触发 D4/ESCAPE、`/a3d/ssmap` 与 ROSBAG 被污染 | **P0（现场流程）** |

> **P0-7 已在实车现场遇到，是本轮最优先。** P0-8 是搬运机器人流程的必备功能。
> P0-2/P0-3 建议下次上车前先用 5 分钟台架/架空复核；P0-1/P0-4/P0-5/P0-6 是算法合并的阻塞项。
> 编号只为引用，不表示处理顺序。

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
| 定位融合 | **GNSS 15% 硬拉回 + IMU 陀螺 + 履带，非 EKF**（现场已出现拉扯，见 P0-7） | `a3de_deploy` 指令级 `a3d_odom`，同样朴素 |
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

### P0-7 实车定位：GNSS 多径/丢星与履带推算互相拉扯（现场已遇到）

> **这是现场已经发生的问题，不是理论风险。** 在 GNSS 遮挡、多径或丢星时，
> `/odom` 的位置会在“GNSS 硬拉回”和“IMU/履带推算”之间来回，A3D 的
> `dist` / `goal_bearing` 抖动，表现为画龙、反复修正、在树下/墙边/门口来回摆；
> 丢星后 x/y 几乎不动，恢复后一次性跳回。根本原因不是某一个参数，而是
> **`a3d_odom` 本身是一个朴素互补器，不是 EKF**。

#### 现场记录（建议每次复现都填，便于回归）

| 日期 | 地点/天气 | fix / sats / HDOP | 现象（画龙/跳变/丢星） | rosbag | 处理 |
|---|---|---|---|---|---|
|  |  |  |  |  |  |

#### 代码根因（`src/a3d_nav/a3d_nav/a3d_odom.py`）

1. **GNSS 位置是硬拉回**：每个 fix 执行 `self.x += (de - self.x) * 0.15`、
   `self.y += (dn - self.y) * 0.15`。没有新息门控、没有跳变拒绝、没有协方差、
   没有延迟补偿；多径造成 3–5 m 跳变时，几帧内就把位姿拽走。
2. **GNSS 质量没有进入融合**：`on_gnss` 只判断 `status >= STATUS_FIX`；
   `/gnss/status` 里的 `sats`、`hdop`、`fix` 没有参与权重或拒绝逻辑。
3. **航向只有陀螺积分**：启动静止 1 s 求零偏，之后
   `yaw += (gz - bias_z) * dt`；QMI8658 / Mid-360 内置 IMU **无磁力计**，
   没有 GNSS course、双天线或 LIO 航向；长时间必然漂移。
4. **“履带推算”可能没有真正接入**：见 P0-2。angle 模式下
   `/cmd_vel` 没有发布者，`lower_bridge` 也不发 `/a3d/odom_cmd`，
   `on_cmd` / `on_wheel` 都可能收不到；平移只剩 GNSS 拉回 + 很弱的
   `v += ax*dt*0.05`。
5. **不是 EKF**：没有状态协方差、过程/观测噪声、卡方门控、ZUPT、
   倾斜补偿，也没有独立的 `map->odom` 校正；`/odom` 的
   `pose.covariance` 还被写成 0.05（过度乐观）。
6. **`use_odom_twist=true` 的语义冲突**：A3D 用 `/odom.twist` 积分
   `odom_xy`，而 `a3d_odom` 的 `twist.linear.x` 在 angle 模式下可能恒 0；
   GNSS 跳变只改 `pose`，不改 `twist`，两者会长期不一致。

#### 典型表现（现场判断用）

- 直线行驶时 `/odom` 的 x/y 出现“台阶”，A3D 的 `theta` 随之突变；
- 树荫/楼角/金属墙附近，车在同一个地方反复左右修正（GNSS 多径）；
- 丢星后 `dist` 不变或变慢，恢复瞬间 `dist` 跳变，转向猛打；
- 搬运后（P0-8）旧点云与新 GNSS 位置不一致，A3D 看到幽灵墙。

#### 修改方案

**A. 立即（不改架构，1–2 天可完成）**

- GNSS 门控：`fix >= 0`、`sats >= 8`、`hdop <= 1.5`；单帧位置跳变
  `> max_gnss_jump`（建议 2.0 m）拒绝；连续拒绝 5 帧 →
  `gnss_degraded=true`，**停止拉回**，只靠履带/IMU 短时推算。
- 拉回改成“按质量/年龄的互补滤波”，不要固定 0.15；GNSS 丢失时权重 → 0。
- 修 P0-2：让 `/a3d/motion_setpoint` 或真实履带位移进入 `a3d_odom`。
- `/odom` 协方差按质量填写；`/gnss/status` 增加 `used/rejected/jump` 计数。
- 录 `/odom /gnss/fix /gnss/status /livox/imu /a3d/status /tf` 的 bag，
  作为每次定位问题的证据。

**B. 中期（推荐，替换启发式）**

- 接 `robot_localization` EKF（2D）：
  - 输入：履带 twist（`/a3d/motion_setpoint` 经尺度标定，或
    `/a3d/odom_cmd`）、`/livox/imu`、`/gnss/fix`；
  - 输出：`/odom_filtered` + `map->odom`；
  - `two_d_mode: true`；GNSS 只给 x/y，IMU 给 yaw/yaw_rate，履带给 vx；
  - 关键：**不要拿 EKF 的输出再喂回 EKF**，避免闭环。
- 在 EKF 之前，可先做 1D 互补 + 门控作为过渡，保持接口不变。

**C. 长期**

- FAST-LIO / LIO 的 `cloud_registered` + GNSS 因子（factor graph），
  或 `a3d_odom` 与 LIO 松耦合；这样航向和位置都有外部观测，不再纯积分。

#### 验收

- 静态 5 min：位置最大跳变 < 0.2 m，yaw 漂移 < 2°。
- GNSS 断开 30 s、0.3 m/s：位置误差 < 1.0 m（有履带输入时）。
- 注入 5 m / 2 s 多径：位姿偏差 < 0.5 m，`theta_R` 不出现 >45° 的反转。
- 搬运 10 m 后按 P0-8 清图：无幽灵障碍，A3D 不误触发 D4/ESCAPE。

### P0-8 PC 端手动清空 local-map（搬运防污染）

#### 为什么必须加

- 搬运 / 推行 / 上电挪车时轮子不转，`/odom` 不动；`local_map` 仍保留
  **旧位置**的点云。等 GNSS 把 `a3d_odom` 拉到新位置后，新旧点云叠加：
  - A3D 看到幽灵墙/幽灵台阶 → D4/ESCAPE 误触发；
  - 高度 ICP 用旧图匹配新扫描 → 位姿被拉偏；
  - `/a3d/ssmap` 与 ROSBAG 录进污染地图，后续离线分析失真。
- 现有 `LocalMap.clear()` 只是 Python 方法（`local_map.py`），**没有 ROS 接口**；
  PC 端现在只能重启节点，会丢 `/odom`、目标、录制状态。
- 现场流程里“搬完车先清图”应该像“急停”一样是一键操作，而不是改代码/重启。

#### 功能定义（最小可用）

- PC 网页一个 **“清空地图”** 按钮（危险色 + 二次确认），放在“急停 / 录制”同一排，
  不要藏进二级菜单；现场操作时应当一眼能看到。
- 只在静止时允许：`|v| < 0.05 m/s` 且 `|w| < 0.05 rad/s` 持续 1 s；
  否则返回 409 `moving`，不执行。
- 清空范围：
  - 板端 `local_map`：`cnt/sum_z/last_stamp/pose`（`LocalMap.clear()`）；
  - A3D 的 `theta_filt`、`low_v_count`；
  - A3D-E 的 `virtual_point/virtual_sector/escape_level/chain/fail_counts`
    （`exit_all_escapes()` + 失败记忆清零）；
  - PC 端显示缓存（点云数组/体素/`/a3d/ssmap` 显示）。
- **不清**：`/odom`、GNSS 原点、`/goal_pose`、ROSBAG 文件、下位机状态。
- 事件：发布 `/a3d/map_cleared`（`std_msgs/String` JSON：
  `{"t":..., "cells_before":N, "source":"pc"}`），并写入 bag；
  网页返回 `cells_before/cells_after`。
- 搬运流程：
  `停车 → 搬运 → 就位/上电 → 等 GNSS fix → PC 点“清空地图” → 原地 360 scan → 导航`。

#### 实现要点

- **板端 `a3d_node.py`**：`create_service(Empty, '/a3d/clear_map', ...)`；
  `package.xml` / `CMakeLists.txt` 增加 `std_srvs` 依赖；
  回调里先检查 `self.map` 是否启用、`getattr(self, 'scan', None)` 是否在扫描、
  以及静止门控（用 `/odom.twist` 或最近 setpoint 的速度）；记录 `cells_before`；
  `self.map.clear()` 后**必须恢复位姿**（`clear()` 会把 `map.pose` 清零）：
  `self.pose = [odom_x, odom_y, 0, imu_yaw]`，`self.map.pose = self.pose`，
  `self.map.last_odom = odom_xy`；再清 `theta_filt` / `low_v_count`；
  A3D-E 存在时调 `exit_all_escapes()` 并清零 `fail_counts`。
- **板端 `tools/web_ui.py`**：`do_POST` 增加 `/map/clear`；
  复用 `lidar_watch` 的 ROS 节点建 `std_srvs/Empty` client（或仿照
  `GOAL_PUB` 的常驻对象），2 s 超时；失败返回 503；成功返回 JSON。
  `--no-lidar` 时 ROS 节点未起，清图接口应明确返回“ROS 不可用”，不要静默成功。
- **PC `pc/a3d_pc_win.py`**：仿照 `/record`、`/estop` 的 `forward_*`，
  增加 `forward_clear_map()` → `POST /map/clear`；按钮加 `confirm()`；
  成功后清空 `CLOUD`/体素缓存并提示“已清空 N cells”。
- **文档**：`tools/A3D_RUNBOOK.md` 增加“搬运/清图”步骤；
  `tools/web_ui.py` 的 bag 话题表加 `/a3d/map_cleared`。
- **可选**：自动检测搬运（GNSS 跳变 >5 m 且轮式位移 <0.5 m）→ 网页弹
  “疑似搬运，是否清空？”，**只提示，不自动清**，避免误清。

#### 验收

- 搬运 10 m 后点击：`cells_before > 0`，`cells_after = 0`；2 帧内新点云重新填充；
  RViz/PC 无幽灵障碍。
- 行驶中点击：返回 409，地图不变，车不停（或按需先停车）。
- 录制中点击：bag 继续，`/a3d/map_cleared` 在 bag 内。
- 清图后 `/odom` 连续、无跳变；`/goal_pose` 不变；A3D 不误触发 D4。

> **范围说明**：P0-7 / P0-8 属于实车定位与 PC 端功能，本轮不改代码；
> 这里只登记改法、接口和验收，作为后续 integration 工作的输入。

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

### 3.3 GNSS / 里程融合（已升级为 P0-7）

**现场已遇到 GNSS 多径/丢星与履带推算互相拉扯，详见 P0-7。** 本节不再重复根因，只保留三条补充：

1. 先修 P0-2，保证平移输入真的存在，再谈融合权重；
2. 给 `/odom` 的 `pose.covariance` / `twist.covariance` 填可信值（现在 x/y 是 0.05，过于乐观）；
3. GNSS 丢失时把拉回权重降为 0，并发布 `gnss_alive=false` / `gnss_degraded=true` 状态；
   后续接 EKF，而不是继续加启发式。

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

**P0-7 定位修复、P0-8 清图功能都不属于 V1.5 算法合并**，建议各自单独提交，便于单独回滚：

| 独立提交 | 涉及文件 | 内容 |
|---|---|---|
| `fix/odom-gnss-gating` | `a3d_odom.py`、`gnss_fix.py`、`config/robot.yaml` | GNSS 门控、协方差、EKF 接口（P0-7） |
| `feat/pc-clear-map` | `a3d_node.py`、`tools/web_ui.py`、`pc/a3d_pc_win.py`、`tools/A3D_RUNBOOK.md` | `/a3d/clear_map`、`/map/clear`、按钮 + 确认 + 清显示缓存（P0-8） |

不要和 `a3d_core` / `a3d_e` 的合并混在一个 commit。

### 5.3 明确保留的 `integration-final` 独有能力

- `a3d_odom.py` / `gnss_fix.py`（含 `/gnss/status`）
- `a3d_bringup/`（`livox_bridge_tx.py`、`cmd_vel_uart.py`、`save_cloud.py`）
- `pc/`（Windows 监视器、网页、急停、ROSBAG 按钮）
- `tools/`（`run_a3d.sh`、`bridge_tx.sh`、`web_ui.py`、`A3D_RUNBOOK.md`）
- `a3d_node` 的 `/a3d/ssmap`、`sector_publish_hz`、`map_frame`
- `lower_bridge` 的急停闩锁、`direct V` 心跳

### 5.4 合并顺序（建议）

0. **先独立修 P0-7 / P0-8**（各自分支/commit），不要混进 V1.5 算法合并；先让“车不自己跑、定位不拉扯、搬完能清图”成立，再谈脱困。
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
- [ ] **定位**：静态 5 min 位置跳变 <0.2 m、yaw 漂移 <2°（P0-7）
- [ ] **定位**：GNSS 断开 30 s、0.3 m/s，位置误差 <1.0 m（P0-7）
- [ ] **定位**：注入 5 m/2 s 多径，位姿偏差 <0.5 m、`theta_R` 无 >45° 反转（P0-7）
- [ ] **清图**：搬运 10 m 后点击，`cells_before>0`、`cells_after=0`、无幽灵障碍（P0-8）
- [ ] **清图**：行驶中点击返回 409；录制中点击 bag 继续且含 `/a3d/map_cleared`（P0-8）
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
| GNSS 门控误拒 | 树荫/城市峡谷下 `sats/hdop` 阈值可能过严，长时间不拉回 | 阈值参数化；连续拒绝后降级而非永久拒绝；保留原始 `/gnss/fix` 供离线分析 |
| 清图误触/时机不对 | 行驶中清图会丢当前障碍记忆；录制中清图会让 bag 里出现“地图消失” | 静止门控 + 二次确认；清图事件写 bag；必要时先停车再清 |
| 清图后 A3D-E 状态残留 | 只清 `local_map` 不清 `escape`，会继续朝旧虚拟点走 | 清图回调里同时 `exit_all_escapes()` + `fail_counts` 清零 + 复位 `theta_filt` |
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
| `/odom` | `a3d_odom` → A3D | 需修 P0-2 / P0-7 |
| `/a3d/motion_setpoint` | A3D → bridge | `Twist` |
| `/a3d/status`、`/a3d/sectors`、`/a3d/ssmap` | A3D → PC/bag | `ssmap` 2 Hz |
| `/a3d_e/status` | A3D-E → PC | 合并后新增 |
| `/a3d/clear_map` | PC/bridge → A3D | `std_srvs/Empty` service（P0-8） |
| `/a3d/map_cleared` | A3D → PC/bag | `std_msgs/String` JSON 事件（P0-8） |
| `POST /map/clear` | PC → 板端 `web_ui` | HTTP，转发到 `/a3d/clear_map`（P0-8） |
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

`integration-final` 的**实车链路**（GNSS/odom/PC/ROSBAG/runbook）是资产，**算法内核**落后主线一个版本，**定位与搬运流程**还有两个现场级缺口。下一步不是“把 Host_Computer merge 过来”，而是：

1. **先修 P0-7（定位拉扯，现场已遇到）+ P0-2（angle 模式平移断点）+ P0-3（默认 22 m 目标）**：这三项决定车“能不能稳定地知道自己在哪里、会不会自己跑”；
2. **再加 P0-8（PC 端清空 local-map）**：把“搬完车先清图”变成一键流程，避免幽灵障碍污染 A3D 与 ROSBAG；
3. 最后按第 5 节把 V1.5 的 A3D-E、scan、非对称稳定域、distance window 移植进来；
4. 用第 5.5 节验收，再上车。

本轮（2026-11-28）只做上位机算法与仿真改进，**不修改本分支的实车部署代码**；本文档作为后续 integration 工作的入口和检查表。
