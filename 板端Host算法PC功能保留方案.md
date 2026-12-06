# 板端跑 Host_Computer 最新整套算法 + PC 遥测/目标功能全保留

> 2026-12-05　机器：LubanCat-4 / RK3588 / ROS 2 Humble
> 目标分支：`origin/Host_Computer` @ `d2cca09`（= tag `v2.0-deploy-ready`）
> 可执行代码：本仓库 `src/a3d_board_io/` + `tools/run_a3de.sh` + `tools/env_a3de.sh`
> + `tools/apply_host_patches.sh` + `tools/a3de_selftest/`
> 本文所有"实测"都是在本机真跑出来的：编译、bag 回放、端到端自检、门控单测。

---

## 0. 一页结论

### 0.1 目标架构

```
                    ┌──────────────────── 板端：Host_Computer 最新整套 ────────────────────┐
Livox MID-360 ──────┤ /livox/lidar (PointCloud2, 20064 点/帧, 10 Hz)                        │
                    │ /livox/imu   (200 Hz, 加速度是 g 单位)                                │
GNSS ATGM336H ──────┤                                                                       │
                    ▼                                                                       │
            a3d_imu_si ── /livox/imu_si (×9.80665)                                          │
                    ▼                                                                       │
            fast_lio (FAST-LIO2 iEKF) ──► TF map→lio_body→base_link                         │
                │                          /lio/odometry 10 Hz                             │
                │                          /lio/local_map 5 Hz（15 m 球，重力对齐）           │
                ▼                                                                           │
            a3d_e_node（A3D-E，算法本体字节不变）                                               │
                ├─ /a3d/status          →(remap)→ /a3d/status_raw                            │
                └─ /a3d/motion_setpoint →(remap)→ /a3d/motion_setpoint_raw                  │
                    ▼                                                                       │
            a3d_pc_telemetry（本方案新增 glue，唯一发布原名者）                                    │
                ├─ /a3d/motion_setpoint  ← 安全门控后的转发（无目标/闩锁/LIO断流 → 零速）          │
                └─ 为 PC 侧重建：/a3d/status(+goal,x,y,yaw) /a3d/sectors(27) /a3d/ssmap       │
                                 /odom /odom/status /a3d/clear_map 服务                      │
                    ▼                                                                       │
            lower_bridge（startup_spin_deg:=0）──UART1 115200 ASCII──► STM32F407 ──► 双履带     │
                    └───────────────────────────────────────────────────────────────────┘
   PC 侧（**一行不改**）：web_ui.py（HTTP 8080 + 推 8099 + 急停 + 录 bag + 清图 + goto）
                          a3d_pc_win.py（WebGL 点云 + 24 相位面板）
                          livox_bridge_tx.py（/livox/lidar → TCP 9099）
```

### 0.2 关键手法：**remap 让名**

Host 的 `a3d_e_node` 少发 4 个话题、`/a3d/status` 少 4 个字段。不修改任何一边的代码，
而是在 launch 里把这两个名字让出来给 glue 节点接管：

| 原名 | 让给 | 谁接管 | 为什么 |
|---|---|---|---|
| `/a3d/status` | `/a3d/status_raw` | `a3d_pc_telemetry` | 补回 `goal`（web_ui 的目标回显）、`x/y/yaw` |
| `/a3d/motion_setpoint` | `/a3d/motion_setpoint_raw` | 同上 | 加安全门控（= 原来的 `require_goal`/`WAIT_GOAL`）|

⇒ **`web_ui.py`、`a3d_pc_win.py`、`livox_bridge_tx.py` 零改动**，
`run_a3d.sh`（老链路）也零改动，随时可回退。

### 0.3 改动面

| 对象 | 改动 | 量 |
|---|---|---|
| `fast_lio`（Host 源码） | CMakeLists 改 Humble 写法 | 3 行 |
| `a3d_nav/a3d_node.py` | GNSS 新鲜度窗口 `0.5 s` → `gnss_hold` 参数（1 Hz 必需） | 2 行 |
| `fast_lio`（可选但强烈建议） | `preprocess.cpp` 读 `timestamp` 字段做去畸变 | +25 行 |
| 其余 `a3d_nav` / `a3de_deploy` | **不动** | 0 |
| 新增 `a3d_board_io` | 3 个节点（遥测适配 / IMU 单位 / gnss_fix） | ~600 行 |
| PC 侧（`web_ui.py`、`a3d_pc_win.py`、`livox_bridge_tx.py`） | **不动** | 0 |
| 老链路（`run_a3d.sh`、`a3de_host` 安装树、`ws_lio`） | **不动**（保持可回退） | 0 |

### 0.4 实测结论

| 项 | 结果 |
|---|---|
| 在 RK3588 编译 `fast_lio`（含去畸变补丁） | ✅ **160 s**（`CMAKE_BUILD_PARALLEL_LEVEL=2`） |
| `/lio/odometry` 实时性 | ✅ **10.00 Hz 稳定**（两段 bag 各 51.6 s / 115.2 s），0.32 核平均 / 0.76 核峰值 |
| 端到端（bag 回放，无硬件） | ✅ **11/11 PASS**（PC 契约 + 门控 + 急停全过） |
| 安全门控（合成指令） | ✅ **4/4 PASS**（无目标→零速；有目标→透传 v=0.2/w=0.1；闩锁→零速；解除→恢复） |

---

## 1. PC 侧到底要什么（逐条落地）

| # | PC 功能 | 依赖的板端接口 | 由谁提供 |
|---|---|---|---|
| 1 | 「前往目标」闭环回显（`web_ui.py:413` 读 `goal`） | `/a3d/status` 的 `goal:[x,y]` | telemetry（回显操作员下发的那个）|
| 2 | 页面显示位姿 | `/a3d/status` 的 `x/y/yaw` | telemetry（取 `/lio/odometry`）|
| 3 | PC 24 相位势场面板 | `/a3d/sectors` = **27 个 float**（24×h + θ + vR + dist）| telemetry（`a3d_pc_win.py:62` 要求 ≥27）|
| 4 | 局部图可视化 / bag 回放 | `/a3d/ssmap` | telemetry（转发 `/lio/local_map`）|
| 5 | bag 录制话题表 | `/odom`、`/odom/status`、`/a3d/ssmap`、`/a3d/sectors`… | telemetry（`/odom` 由 `/lio/odometry` 转）|
| 6 | 「清空地图」按钮 | `/a3d/clear_map`（`std_srvs/Trigger`）| telemetry（LIO 下不可清，如实回话）|
| 7 | 急停 / 任务启停 | `.estop` 文件闩锁 | telemetry 门控 + `lower_bridge` |
| 8 | 点云推 PC（9099） | `/livox/lidar` | 雷达驱动（不变）|
| 9 | GNSS 经纬度显示/目标换算 | `/gnss/fix`、`/gnss/status` | `a3d_gnss_fix`（从 integration-final 拷来，Host 分支已删）|

---

## 2. 为什么要 glue 而不是改代码

三条路都试过的结论：

| 做法 | 问题 |
|---|---|
| 改 `web_ui.py` 去适配 Host 的字段 | PC 程序要跟着改；两次分支来回切就分叉了；`a3d_pc_win.py` 也要改 |
| 改 Host 的 `a3d_node._publish_status` 补字段 | 动上游算法文件，与 `v2.0-deploy-ready` 产生私有分叉，以后 merge 必冲 |
| **launch 里 remap + 一个 glue 节点**（本方案）| 两边都不动；glue 可单独替换/关闭；关掉它就是纯 Host 链路 |

---

## 3. 三个"必须踩过才知道"的坑（本机实测）

### 3.1 板上 IMU 加速度是 **g** 单位 → LIO 永不初始化

`bags/a3d_20261130_144606` 的 3000 条 `/livox/imu`：`|a|` 均值 **1.006**，
`a` 均值向量 `(-0.091, 0.002, 0.989)`。而 FAST-LIO 的静态初始化门限是
`IMU_Processing.hpp:185` 的 `|‖a‖ − 9.81| < 0.8` → **一个样本都进不去**
→ `imu_need_init_` 永真 → 日志只有 `No point, skip this scan!`，不出位姿。

**解法**：`a3d_imu_si` 中继（`×9.80665`），`lio_real.yaml` 的 `imu_topic` 指向 `/livox/imu_si`。
陀螺不需要缩放（实测 3 次自愈自转的 ∫gyro_z dt ≈ 1055° ≈ 3×360° ⇒ rad/s）。

### 3.2 IMU 中继的 QoS 必须是 **RELIABLE**

第一版中继用 `BEST_EFFORT` 发，结果两头各报一句然后**静默零数据**：

```
[a3d_imu_si] New subscription discovered on '/livox/imu_si', requesting
             incompatible QoS ... Last incompatible policy: RELIABILITY
[fast_lio]   New publisher discovered on '/livox/imu_si', offering
             incompatible QoS ... RELIABILITY_QOS_POLICY
```

FAST-LIO 用默认（reliable）订阅 IMU。中继必须 reliable 发；输入侧保持 best-effort 即可。

### 3.3 Humble 没有 `${<pkg>_TARGETS}`

Host 的 `fast_lio/CMakeLists.txt` 用 `${pcl_conversions_TARGETS}` 等变量（Jazzy/Lyrical 才有），
Humble 下直接 `fatal error: pcl_conversions/pcl_conversions.h: No such file`。
换成 `ament_target_dependencies`（`tools/apply_host_patches.sh` 幂等处理）。

### 3.4 GNSS 固定 1 Hz（硬件能力，不可提频）—— 两处 0.5 s 窗口必须处理

> 板上 ATGM336H 的工作频率就是 1 Hz（实测相邻 fix 间隔 0.53–1.00 s），
> **提频方案作废**。要在 1 Hz 前提下把两个"新鲜度窗口"处理掉。

上游有两处硬编码的 0.5 s：

| 位置 | 代码 | 1 Hz 下的后果 |
|---|---|---|
| `fast_lio/laserMapping.cpp:1179` | `abs(lidar_end_time - gnss_time) < 0.5` | 约一半扫描吃不到轻推 → 修正呈"脉冲式"（每次 fix 后连推几帧再停），等效时间常数 ~4 s |
| `a3d_node.py:404` | `time.monotonic() - gnss_stamp < 0.5` | **目标方位/距离校正每半秒"生效/失效"来回跳**，跳动量 = 当前 GNSS 偏差估计 |

**好消息**：三个话题的时间戳在同一个域（实测 `/livox/lidar`、`/livox/imu`、`/gnss/fix`
的 `header.stamp` 与录像时刻差 ≤0.104 s，都是 epoch），所以 `fast_lio` 的跨时钟比较成立，
**不需要额外的时间同步补丁**。

**处置**：
- `fast_lio` 侧：接受"脉冲式"，`gnss_gain` 保持上游 **0.05**（调到 0.10–0.15 跟得快些，
  但每个 fix 之后的跳变更明显）。不改 C++。
- `a3d_node` 侧：把 0.5 s 参数化成 `gnss_hold`，实车设 **3.0 s**
  （> 1 s 间隔 ⇒ 稳态始终生效；GNSS 真断 3 s 后自动退出）。即补丁 2。

### 3.5 `/lio/local_map` 的真实频率远低于名义值 → `map_timeout` 必须放大

本机实测（真实 bag、真实 20k 点/帧，40 s 窗口）：

| 话题 | 实测 | 说明 |
|---|---|---|
| `/lio/odometry` | 6.03 Hz（`--rate 0.6` 回放 ⇒ 1× 时 = 10 Hz） | 间隔 p50 168 ms、max 282 ms，干净 |
| `/lio/local_map` | **名义 5 Hz，实测 p50 258 ms 但 p95 2192 ms、max 2745 ms** | 35 099–52 720 点/帧；重建/裁剪时会出现 2 s 以上的长间隔 |

上游 A3D 的 `map_timeout: 1.0`（仿真里 5 Hz 很稳）在板上会导致
`_control_step()` **大部分时间直接 return、根本不发 `/a3d/motion_setpoint`** ——
端到端自检里表现为门控报 `setpoint_timeout`、车永远不动。这是只有真实数据才会暴露的坑。

**处置**：`map_timeout: 3.0`（见 `a3d_robot_overlay.yaml`）。
位姿来自 TF（10 Hz），地图滞后 3 s 在 0.26 m/s 下只等效 0.8 m，安全。
若想更稳，可同时把 `lio.rebuild_period` 从 2.0 降到 1.0（代价是每 0.5 s 对 5 万点做一次球裁剪）。

### 3.6 FAST-LIO 初始化要求"车绝对静止" —— 否则 EKF 会直接跑飞

FAST-LIO 的 IMU 初始化只接受同时满足 `|‖a‖−9.81|<0.8` 且 **`|ω|<0.05 rad/s`**
（≈2.9 °/s）的样本，攒够若干帧才定重力与陀螺零偏。

本机在板上真实 bag（`122621`，144 s）上按 10 s 窗口统计通过率：

| 窗口 | `|ω|` p50 | p95 | max | 过门限占比 |
|---|---:|---:|---:|---:|
| 0–10 s | 0.266 | 0.587 | 0.917 | **5.2%** |
| 50–60 s | 0.356 | 0.616 | 0.769 | 27.0% |
| 60–70 s | 0.482 | 0.674 | 1.081 | **0.0%** |
| 90–100 s | 0.525 | 0.722 | 0.894 | **0.0%** |

（这段 bag 里机器人**大部分时间在跑自愈原地自转**，`|ω|` 本来就不小。）

**后果实测**：一次在"运动段"启动的端到端自检里，LIO 初始化完成但 EKF 跑飞，
`/lio/odometry` 报出 **x=13766 m, y=−132132 m**，随后 A3D 在 7.5 m 内裁不到点
（`pts_eval < 40`）→ 完全不发指令。另一次在静止段启动则一切正常（x=0.24 m）。

**处置**（都已落地）：
1. `run_a3de.sh` 增加**初始化质量门限**：解析 `g_lio=(x y z)`，要求 `|g|≈9.81` 且倾角 <10°，
   否则直接报警"请让车完全静止后重跑"。
2. `a3d_pc_telemetry` 增加**发散保护**：位姿跑到 200 m 外 → 门控 `lio_far` 发零速；
   单帧跳变 >2 m → 打 WARNING 并在 `/a3d/status` 里报 `pose_jump_m`。
3. 现场规程：**上电后车必须完全静止**，等 `lio.log` 出现 `IMU Initial Done`
   再点「前往目标」。（Host 的 `DEPLOY_READINESS.md` D7 也要求"上电静止 2–5 s"。）

### 3.7（可选）逐点时间去畸变

驱动给的 `timestamp` 是 **绝对 ns 的 float64**，而 `default_handler` 把 `curvature` 写 0，
等于不做畸变补偿。0.28 m/s 直线影响很小，但转向时一帧转 4.6°，6 m 处等效 **24 cm** ——
正好是我们想消灭的那种"糊"。补丁读该字段换算成 ms 的 `curvature`，编译已实测通过。

---

## 4. 安全门控（为什么不能只靠 PC 按钮）

`a3d_pc_telemetry` 是 `/a3d/motion_setpoint` 的**唯一发布者**，任一条件成立即发零速：

| 条件 | 由来 |
|---|---|
| 还没收到过 `/goal_pose` | Host 的节点没有 `require_goal`（launch 默认 `goal_x:=8.0`，上电即走）；这条补回原板子的 `WAIT_GOAL` |
| `.estop` 存在 | PC「停止」/`POST /estop` 在 `--no-chassis` 模式下**只写文件**（`web_ui.mission_stop()`），没有这层就点不停 |
| `/lio/odometry` 断流 > 1 s | LIO 挂了不能再按旧计划走 |
| `a3d` 指令断流 > 0.5 s | 规划器挂了 |
| 复位窗口（12 s） | 点「清空地图」或自动兜底后，等 LIO+A3D 重新起来 |

另外两层保护（都是"户外够不到板子"的场景）：
- **看护循环**：`run_a3de.sh` 用 `st_sup` 起 `fast_lio` 和 `a3d_e_node`，进程退出后 3 s 自动拉起
  —— 这是"复位"能生效的前提。
- **LIO 掉线自愈**：遥测层发现 LIO 曾经好过、之后断流 >15 s，自动复位（最多 5 次）；
  SIGTERM 对冻住的进程无效，所以补 `SIGKILL` 兜底（实测 PID 5071→5232）。

实测（`tools/a3de_selftest/test_safety_gate.py`，合成指令）：

```
[PASS] 无目标→零速          v=0.000 w=0.000
[PASS] 有目标→透传          v=0.200 w=0.100
[PASS] 闩锁→零速            v=0.000 w=0.000
[PASS] 解除→恢复透传        v=0.200 w=0.100
```

---

## 5. 端到端自检（bag 回放，无硬件）

`tools/a3de_selftest/run_e2e.sh`：`bag play --rate 0.6`（`/livox/lidar`+`/livox/imu`+`/gnss/fix`）
→ 真起 `a3d_imu_si` / `fastlio_mapping` / 静态 TF / `a3d_e_node`（带 remap）/ `a3d_pc_telemetry`。

```
=== 阶段 A：无目标（门控应关闭）===
   [PASS] status 有 goal 键        goal=None
   [PASS] status 有 x/y/yaw       x=0.215 y=-0.009 yaw=0.0304
   [PASS] 门控状态 = no_goal        gate=no_goal
   [PASS] sectors 长度 27          len=27
   [PASS] 无目标时 setpoint 恒零     max|v|=0.0000 max|w|=0.0000
   [PASS] /odom 在发               11 条
   [PASS] /a3d/ssmap 在发          21 条
=== 阶段 B：下发目标（门控应放行）===
   [PASS] goal 回显 = (6.0, 0.0)   goal=[6.0, 0.0]
   [PASS] 门控已放行                gate=''
   [INFO] setpoint 峰值         ← 该 bag 段是"车卡住+多次自愈"的片段，
                                      A3D-E 自身进 ARRIVED/FAILED 不下发非零指令；
                                      门控"透传非零指令"由 §4 的合成测试覆盖（4/4 PASS）
=== 阶段 C：拉停机闩锁（应立刻归零）===
   [PASS] 门控 = estop             gate=estop
   [PASS] 闩锁后 setpoint 归零       max|v|=0.0000 max|w|=0.0000
```

板端日志同时确认：`IMU Initial Done` → `LIO map aligned to gravity` →
`Initialize the map kdtree` → `A3D-E enabled=True selector=sa`。

---

## 6. 部署与启动

### 6.1 建工作区并编译

```bash
cd ~/work_space_A3DE
REPO=~/work_space_A3DE/A3D-E_navigation

mkdir -p host_stack/src
# ① Host_Computer 的算法包（fast_lio + a3d_nav + 实车部署包）
git -C $REPO archive origin/Host_Computer src/a3d_nav src/fast_lio src/a3de_deploy \
  | tar -x -C host_stack/src --strip-components=1
# ② 板上的点云桥（Host 分支没有，PC 推点云要用）
cp -r ws_lio/src/a3d_bringup host_stack/src/
# ③ 本仓库的 glue 包
cp -r $REPO/src/a3d_board_io host_stack/src/

# ④ 打补丁（三处，幂等；--deskew 建议带上）
$REPO/tools/apply_host_patches.sh host_stack --deskew

# ⑤ 编译（本机实测：fast_lio ≈160 s，a3d_nav + glue ≈6 s）
cd host_stack
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \
  --packages-select fast_lio a3d_nav a3d_board_io a3d_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

> ⚠ 不要对 `~/work_space_A3DE` 整棵树 `colcon build`：`ws_lio` 与 `a3de_host` 里有同名包
> （`a3d_nav`、`fast_lio`、`a3d_bringup`），colcon 会直接报 duplicate。

### 6.2 拷脚本上车

```bash
cp $REPO/tools/{env_a3de.sh,run_a3de.sh} ~/work_space_A3DE/
chmod +x ~/work_space_A3DE/{env_a3de.sh,run_a3de.sh}

cd ~/work_space_A3DE
./run_a3de.sh --check          # 预检（含"同名包遮蔽"检查）
rm -f .estop                   # 解除停机闩锁（或用 PC 页面「启动」）
./run_a3de.sh --pc <PC地址>     # 起整套
```

`env_a3de.sh` 刻意**不 source** `ws_lio` / `a3de_host`，避免同名包互相遮蔽；
`run_a3de.sh --check` 会打印 `ros2 pkg prefix` 的实际解析结果。

### 6.3 自检工具（CI 可跑，不需要硬件）

```bash
# ① 安全门控单测：合成 /a3d/status_raw + /a3d/motion_setpoint_raw + /lio/odometry
WS=~/work_space_A3DE/host_stack bash tools/a3de_selftest/run_gate.sh
#   → 4/4 PASS：无目标→零速 / 有目标→透传 v=0.2,w=0.1 / 闩锁→零速 / 解除→恢复

# ② 端到端契约自检：bag 回放驱动整条链路（LIO→A3D-E→适配层）
WS=~/work_space_A3DE/host_stack BAG=~/work_space_A3DE/bags/<name>/bag \
  bash tools/a3de_selftest/run_e2e.sh
#   → 11/11 PASS
```

**②里的"热身"是必须的**：`fake_static_scene.py` 先灌一段合成静止场景
（地面点云 10 Hz + 静止 IMU 200 Hz，时间戳从 bag 首帧往前排 8 s），
把 FAST-LIO 的静止初始化喂过去，再切真实 bag。两个原因：
1. LIO 的初始化门限 `|ω|<0.05 rad/s` 在板上 bag 里通过率只有 0–27%（见 §3.6），
   直接放 bag 能不能初始化是彩票；
2. 合成数据的时间戳必须与 bag **单调衔接**，否则切过去时时间倒流，LIO 时间线乱掉、
   直接不出位姿（本机踩过）。

②断言的 11 项**全是 PC 侧契约**（`/a3d/status` 的 goal/x/y/yaw、`/a3d/sectors` 27 元素、
`/odom`、`/a3d/ssmap`、no_goal/estop 门控、目标到达后门控解除），
**不含**"A3D 在某个 bag 上是否真的算出非零指令" —— 那是算法行为，随 bag 段而变，
由①的合成指令覆盖。

## 7. 现场必须做的 6 件事

| # | 事项 | 判据 / 命令 |
|---|---|---|
| 1 | **急停**：硬件急停独立于软件 | 按下 → 履带断电 |
| 2 | **安装角标定** | 平地静止时 `map→base_link` 的 roll/pitch **< 1°**；否则调 `A3D_MOUNT_PITCH`（默认 −5°）|
| 3 | **IMU 单位复核** | `ros2 topic echo /livox/imu_si --once` 的 `\|a\|` ≈ **9.81** |
| 3b | **上电静止** | 必须等 `lio.log` 出现 `IMU Initial Done`、且 `run_a3de.sh` 报"初始化质量"通过；否则 EKF 会跑飞（实测 x=1.4e4 m）|
| 4 | **GNSS 固定 1 Hz**（硬件能力，不可改）| 已用 `gnss_hold: 3.0` + `gnss_gain: 0.05` 适配；上车后看 `/a3d/status` 的 `dist` 是否在 1 Hz 上抖动 —— 抖就说明补丁 2 没生效 |
| 5 | **脚标定** | `predict_v_scale`（2 m 直线）/ `predict_w_scale`（原地转），用 `a3de_deploy` 的 `a3de_bench_turn` |
| 6 | **长跑内存** | `prune_tree_enable: true` 已开；10 min 后看 `fastlio` RSS 是否进平台期 |
| 7 | **`map_timeout` 复核** | 车上再量一次 `/lio/local_map` 间隔（静止时最长）；`a3d.log` 里若频繁出现"不动但不报错"，先怀疑这一项 |

---

## 8. 实车验收清单

| 阶段 | 检查 |
|---|---|
| 起机 | `lio.log` 有 `IMU Initial Done` + `Initialize the map kdtree`；`a3d.log` 有 `A3D-E enabled` |
| 频率 | `/lio/odometry` ≈10 Hz；`/a3d/status` ≈10 Hz（页面上位姿在跳而不是冻住）|
| 门控 | 没下发目标时**车不动**（`telemetry.log` 打 `门控生效（no_goal）`）|
| PC 面板 | 24 相位图有柱；点「前往目标」出现「✔ 已下发…A3D 已确认收到」|
| 行驶 | `a3d.log` 的 `state=NAVIGATE`、`dist` 单调下降、`proc=` < 60 ms |
| 急停 | PC 红按钮 → `telemetry.log` 打 `检测到停机闩锁` + 车停 |
| 清图 | 点按钮 → 页面显示"LIO 模式没有可清的栅格…"（**预期行为**）|
| 回滚 | `./run_a3de.sh --stop` → `./run_a3d.sh --pc …` 老链路能跑 |

---

## 9. 已知限制（提前说清，别当成 bug）

| 限制 | 影响 | 规避 |
|---|---|---|
| LIO 在**平坦少特征**地面 x/y 弱可观 | 长距离可能漂（Host 仿真 1–30 m；本机 bag 无法评估，见 §10）| GNSS 轻推（`gnss_gain`）+ 目标方位校正；Step 0 先量 |
| **纯旋转**对 LIO 退化 | 启动自转/自愈转圈会造假位移（本机实测 115 s 造 58.8 m）| 已禁用 `startup_spin`/`scan_enabled`/桥自转 |
| 无全局地图 / 重定位 | 重启后 `map` 原点是当前位姿 | 目标必须相对"上电位姿"给；搬运后重启 |
| 「清空地图」不可"只清一部分" | LIO 的地图在 ikd-Tree 里，没有部分清空接口 | 已把按钮做成**复位**：重启 `fast_lio`+`a3d_e_node`、以当前位姿为新原点、作废旧目标（PC 侧全程可操作，详见《A3DE 启动与 PC 连接手册》§5.3）|
| GNSS 固定 1 Hz（硬件）| 绝对位置观测稀疏：LIO 轻推呈脉冲式、目标校正的平滑时间常数 ~6 s；单段航程不宜过长 | 已用 `gnss_hold: 3.0` 消除跳变（补丁 2）；单次上电作业距离建议 ≤50 m，搬车/换场地后重启 `fast_lio` |
| `ikd-Tree` 内存增长 | 长跑 RSS 涨（Host 实测 ~13 MB/min，>30 m 行驶才到平台期）| `prune_tree_enable: true` + 10 min 复核；必要时 `local_map_radius` 15→12 |
| `/lio/local_map` 有 2–3 s 的长间隔 | 地图短暂陈旧；`map_timeout` 太紧会让 A3D 停算 | 已设 `map_timeout: 3.0`；必要时 `lio.rebuild_period` 2.0→1.0 |

---

## 10. 还缺什么数据（下一步该做的验证）

板上现有 14 段 bag **全是"卡住/自转"片段**（最长直线只有约 3 m，1 Hz GNSS σ≈1 m），
**评估不了 LIO 在室外平地上的真实漂移**。建议先录两段专用 bag：

| 段 | 内容 | 用来回答 |
|---|---|---|
| A | 平地直线/绕大圈 ≥50 m，GNSS 良好 | LIO 的 x/y 漂移到底多大（决策门限：< 1 m / 50 m）|
| B | 原地 360°×3（模拟自转/自愈）| 旋转退化到底多严重（门限：净位移 < 0.3 m）|

命令：
```bash
ros2 bag record -o ~/work_space_A3DE/bags/lio_val_$(date +%m%d_%H%M) \
  /livox/lidar /livox/imu /gnss/fix /lio/odometry /lio/local_map /a3d/status /odom
```
录完用 `tools/a3de_selftest/` 的 harness 复算（把 `lio_val_*` 当 `BAG` 传进去即可）。
