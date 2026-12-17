# A3D-E V3 上实车：GAP 与部署方案

> 对象：tag `v3.1-deploy-ready`（commit `0b90f6a`，2026-12-09 13:26 +0800，分支 `feat/enu-b2`）
> 本机工作树：`/home/cat/work_space_A3DE/v3_host`（稀疏检出，排除 `runs/test_*` 大日志）
> 基线（板上在跑的）：`/home/cat/work_space_A3DE/host_stack` + `run_a3de.sh`
> 编写日期：2026-12-10

---

## 0. 结论先说

**V3 不是"V2 的新版本"，是换了一条定位腿。**

| | 板上现在跑的（V2） | V3 |
| --- | --- | --- |
| 定位 | FAST-LIO2（`/lio/odometry` + TF `map→base_link`） | `a3de_odom`（**指令 + 陀螺**死推算）+ P0 航向融合 |
| 局部图 | FAST-LIO 的 15 m 3D 点云 `/lio/local_map` | 节点内 2.5D `LocalMap`（0.15 m、R=15、10 m 距离窗） |
| 规划坐标系 | `map`（LIO 世界系，原点=上电位姿） | `enu`（GNSS ENU，原点=前 10 帧中值） |
| 全局修正 | GNSS 只修目标方位/距离 | 1 Hz GNSS→ENU EKF 修 `[E,N]` |
| PC 侧 | `a3d_pc_telemetry` 门控 + `web_ui` 推送 | **无**（launch 里没有） |

**A3D/A3D-E 算法本体在 V3 里反而是变好的**（这一段是净收益）：

- `field_blind` 盲逃逸：A3D 场里**一个可行扇区都没有**时，不再 `v_ratio=0` 停住，而是以 `escape_min_v_ratio=0.25` 的速度下限盲走 → **正好对上你"不停车"的红线**；
- P0.5 goal-side 绕行点：目标是"脊挡住目标扇区"时，第一次逃逸点往**目标侧**（35–100°）取，而不是往后方抽；
- `close_goal_*`：最后 15 m 削弱后向偏置 + 目标扇区空了就提前退出逃逸；
- 帧数按 **16 Hz** 重标定（`d1_frames` 60→48、`progress_frames` 300→240 …），板上恰好就是 16 Hz。

**要付的代价**：定位从"激光惯性里程计"降级成"开环指令推算"，而且 PC 侧那一整层安全门控/可视化都得重建。

**本机兼容性已实测**（这是最容易担心的坑，已经排除）：

```
Ubuntu 22.04.5 / ROS 2 humble / Python 3.10.12 / numpy 1.21.5
v3_host/src/a3d_nav     → 100 passed
v3_host/src/a3de_deploy →  12 passed
```

tag 里说 122 passed，本机 112（差的是 `livox_mid360_sim`/`ugv_*` 仿真包的测试，没检出）。`launch_ros.parameter_descriptions.ParameterValue` 在 Humble 里存在，launch 不用改。

---

## 1. 现在板上是什么（基线清单）

| 位置 | 内容 |
| --- | --- |
| 工作区 | `/home/cat/work_space_A3DE/host_stack`（`colcon build` 于 12-06 09:55） |
| 包 | `a3d_nav`、`a3d_board_io`、`a3d_bringup`、`fast_lio`、`a3de_deploy`(V2 版) |
| 启动 | `run_a3de.sh`：雷达 → `a3d_gnss_fix` → `a3d_imu_si` → `fast_lio` → 静态 TF `lio_body→base_link` → `a3d_e_node`(重映射成 `_raw`) → `a3d_pc_telemetry` → `lower_bridge` → （可选）`web_ui` + `livox_bridge_tx` |
| 安全 | `a3d_pc_telemetry` 门控：`require_goal` / `.estop` 闩锁 / `lio_timeout` / `max_pose_radius` / `setpoint_timeout` |
| PC | `/a3d/status`、`/a3d/sectors`(27)、`/a3d/ssmap`、`/odom`、`/a3d/clear_map` |
| 已知硬件事实 | 下位机 `/dev/ttyACM0`、GNSS `/dev/ttyUSB0` 都在；`/dev/a3de_lower` **未安装**；`.estop` 闩锁**当前存在**；GNSS **固定 1 Hz** |

---

## 2. GAP 清单

等级：**P0** = 不做就会撞车/撞墙/白跑；**P1** = 首跑必须标定或观察；**P2** = 已知限制，可接受。

### 2.1 G1（P0）PC 侧安全门控整层缺失

V3 的 launch 只有 `a3de_odom` + `a3d_e_node` + `lower_bridge` 三个节点，**没有** `a3d_pc_telemetry`。丢掉的是：

| 丢失项 | 原实现 | 后果 |
| --- | --- | --- |
| `require_goal` | `pc_telemetry.py:291` | 没收到 `/goal_pose` 就发零速 → V3 下**没有这层** |
| `.estop` 闩锁 | `pc_telemetry.py:271-285` | PC"停机"按钮/`touch .estop` 失效 |
| `lio_timeout` / `lio_far` | `:295-299` | 定位断流不再拦 |
| `/a3d/sectors`、`/a3d/ssmap` | `:346-360`、`:408` | PC 2D 扇区图与局部图黑屏 |
| `/a3d/clear_map` | `:204-233` | PC"清空地图/复位"按钮失效 |
| LIO 掉线自愈 | `:382-400` | 无 |

### 2.2 G2（P0）V3 启动即自转 + 启动即开走

两个独立原因，都在 `a3d_node.py`：

1. `self.state = 'NAVIGATE'`（`:258`）是初值，且 `scan_done = not scan_enabled`（`:164`）→ V3 的 `scan_enabled: true` 让**第一帧就进 `SCAN`**（`:525-527`）：车一 launch 就原地转 360°（0.5 rad/s，约 12.5 s），**不等任何目标**。
2. launch 默认 `goal_x:=8.0 goal_y:=0.0` → 扫完就朝 (8, 0) 开。

板上原来的组合拳是 `goal_x=0/goal_y=0` + `require_goal` 门控 + `scan_enabled: false`，V3 三个都反了。

### 2.3 G3（P0）GNSS 1 Hz 与 V3 里"10 Hz"的假设硬冲突

V3 的 GNSS 调理按 **10 Hz** 设计（`gnss_window: 10` ≈ 1 s 中值）。板上接收机是**固定 1 Hz**（`a3d_robot_overlay.yaml:26` 已记过这个坑），于是：

| 参数 | V3 默认 | 1 Hz 下的实际含义 | 后果 |
| --- | --- | --- | --- |
| `gnss_window` | 10 | 中值窗 = **10 s** | 0.26 m/s 行驶时中值滞后最多 **≈2.6 m**，ENU 位置被系统性拖后 |
| `gnss_min_fixes` | 5 | 要 **5 s** 才定 ENU 原点 | 上电后 5 s 内不出 pose，preflight `planner` 项会先失败 |
| `gnss_max_age` | 0.5 (s) | 最新 fix 平均已老 0.5 s、最坏 1.0 s（`source_v15.py:375` 用 `now - 最新stamp > 0.5` 直接丢弃） | **约一半的 1 Hz 更新被丢**，ENU 修正时断时续 |

这不是代码 bug，是**采样率假设**没跟硬件对齐；改 3 个数字即可。

### 2.4 G4（P0）`initial_psi` 只能人工给，且没有自动标定

`source_v15.py:384` `self.ekf.initialize(e, n, self.initial_psi)`；`gnss_update_psi: false` → psi **运行期永不被修正**。`gnss_align.py` 里其实有 Umeyama/Huber 的 2D 配准（就是用来算 psi 的），但 `SourceV15` 只从它 import 了 `wrap_angle`，**没接进来**。

psi 错了会怎样：ENU 系整体相对真实东北旋转 → PC 下发的 `(x, y)` 目标点方位系统偏 → 车朝错方向开，而且**不会自愈**。

### 2.5 G5（P1）TF 树整棵换掉

| | V2（现在） | V3 |
| --- | --- | --- |
| TF 发布者 | `fast_lio` 发 `map→lio_body`；`run_a3de.sh` 发静态 `lio_body→base_link`（z=−0.195, pitch=−5°） | `a3de_odom` 发 `odom→base_link`；`SourceV15` 发 `enu→odom` |
| 雷达帧 | FAST-LIO 直接吃 `/livox/lidar`（不做 TF 查询） | `SourceV15.on_cloud` 要 `base_link ← <点云 frame>`（`source_v15.py:558-570`），拿不到就 **整帧丢弃** |

→ 必须新发一条 **`base_link → livox_frame`** 静态 TF（父是 base_link），并且要重新核符号：现在那条是给 FAST-LIO 的 `lio_body`（相机系 z-前）用的，**不能直接照抄**。判据：平地静止时 `enu→base_link` 的 roll/pitch < 1°。

### 2.6 G6（P1）`/odom` 双发布 + 门控拓扑

- V3 的 `a3de_odom` 发 `/odom` 和 TF `odom→base_link`；`pc_telemetry.publish_odom`（`:316-323`）也在发 `/odom`（frame 写死 `map`）→ 两个发布者抢同一话题。
- 门控要插在 `a3d_e_node` 与 `{a3de_odom, lower_bridge}` 之间，**且 `a3de_odom` 必须订阅门控后的 setpoint**，否则 estop 期间 `a3de_odom` 会照着"没被拦住的指令"积分，位姿越漂越远。

正确拓扑（改动很小）：

```
a3d_e_node --/a3d/motion_setpoint_raw--> pc_telemetry(门控) --/a3d/motion_setpoint--> a3de_odom
                                                                                  \--> lower_bridge
```

### 2.7 G7（P1）编码器遥测没用上 —— 本车本来能做得比 V3 好

`a3de_odom` 的自我定位很克制（`odom.py:8-17`）：`v ← /a3d/motion_setpoint.linear.x`（**指令**）、`yaw ← 陀螺`，"track slip and lateral motion are not observed… 10–20 m 内可用"。

但本车下位机是**有编码器**的：`lower_emulator.py:153-156` 证明 `T` 会回 `TELEM l= r= sl= sr= lp= rp=`（目标/实际 rps），硬件是 JGB37 1980 计数/圈、轮径 50 mm、中心距 150 mm（`docs/LOWER_INTEGRATION.md` §1）。而 `lower_bridge.py` 只解析 `READY/OK/DONE/ERR/WARN/STATUS`，**没有 `T` 分支**（`:239-271`）。

→ 花 ~40 行在 `lower_bridge` 里加 `T` 轮询（10 Hz）+ 发 `/wheel/twist`，把 `a3de_odom` 的 `v` 从"指令"换成"实测"，直接消掉 V3 最大的那条局限。这是**唯一一个"部署 V3 反而能比 V3 更好"的点**。

### 2.8 G8（P1）V3 没有重力低通，我们在 M2 上验证过它有用

`SourceV15._gravity_up()`（`source_v15.py:533-548`）用**单帧** IMU 加速度（或四元数）来 `align_up_to_z`，没有任何时域平滑。两边 `a3d_core.py` 是**同一版**（25248 字节，逐字节相同）→ 我们 11-30 加在 M2 上的 `smooth_up(τ=0.3 s)` **不在 V3 里**。

11-30 实测（地面层、只统计地面带）：格内 z 极差 0.300–0.344 m / `>0.45` 占比 11–18% → 加低通后 0.111–0.299 m / 0–6%。V3 换成了 `sum_z/cnt` 均值（比 last-writer-wins 抗噪一些），但单帧重力方向抖会同时污染 **z 和坡度门控**，建议照搬 `smooth_up`（约 20 行，接口不变）。

### 2.9 G9（P1）静态参数语义变了，别照抄 robot.yaml

| 参数 | 板上 overlay | V3 | 说明 |
| --- | --- | --- | --- |
| `map_frame` | `map` | `enu` | 坐标系换了，PC 下发的 `(x,y)` 语义也换：V2 是"上电点前 8 m"，V3 是"原点以东 8 m" |
| `goal_tolerance` | 0.5 | 1.0 | V3 默认放宽到 1 m（配合 1 m GNSS） |
| `predict_max_correction` | 0.10 | 0.0 | V3 认为"信任锚点、硬重置"，注释说 0.10 的帽会让 erreached 5 m；**但我们那条 0.10 是给 LIO 跳变兜底的**，换 ENU 后要不要保留得在车上验 |
| `use_gnss_goal` | true | **false** | V3 由 `SourceV15` 内部消费 GNSS，节点不再做目标方位校正 |
| `gnss_hold` | **3.0** | 参数**不存在**（硬编码 0.5，`a3d_node.py:447`） | 只在 `use_gnss_goal=true` 时生效，V3 下 moot；但如果谁把它打开就又踩 1 Hz 的坑 |
| `map_timeout` | 3.0 | 1.0 | 原来 3.0 是因为 `/lio/local_map` p95 2.2 s；V3 的图在节点内生成，1.0 够 |
| `scan_enabled` / `scan_before_escape` | false / false | true / (params 里 true) | 原来是怕 LIO 纯旋转退化；**V3 没 LIO，可以开**，但见 G2 |
| `detect_grace_frames` | 200 | 960 | 200 帧@16 Hz=12.5 s 就开始判失败；V3 要 60 s。首跑建议折中取 400–600 |

### 2.10 G10（P2）`local_map_v15.clear()` 仍会把位姿清零

`local_map_v15.py:284` `self.pose[:] = 0.0` —— 和我们在 `local_map.py` 里修的 B1 是同一类隐患。V3 没有清图服务，暂时不会被触发；**但 G1 要重建"清空地图=复位"**，那时候就会踩。改法同 B1：`self.pose = np.zeros(4)`。

### 2.11 G11（P2）B2 那条修复在 V3 里"用不上了"，但别当成已修

V3 的 `startup_spin: false` + `scan` 走**节点级 setpoint**（`scan.py` 注释：「This replaces the old `lower_bridge` action sequence (`L,90` x 4), which depended on a DONE handshake that could report success after a timeout」）→ 我们 B2 修的"`ERR` 之后 `_finish_spin()` 谎报 360°"整条路径被绕开。**不是修好了，是不再走那条路**。`lower_bridge.py` 两边字节相同，B2 的代码**不在 V3 里**；只要有人把 `startup_spin_deg` 打开，坑就回来了。

### 2.12 G12（P2）部署资产缺口

| 项 | 状态 | 处理 |
| --- | --- | --- |
| `/dev/a3de_lower` udev 链接 | **未安装** | `sudo install -m644 src/a3de_deploy/udev/99-a3de-lower.rules /etc/udev/rules.d/` + reload；或先 `port:=/dev/ttyACM0` |
| `.estop` 闩锁 | **存在**（`1796524889`） | 动车轮前 `rm -f .estop` |
| `a3d_imu_si`（g→m/s²） | 现在必需（FAST-LIO 用） | V3 下**可以去掉**：陀螺已是 rad/s，加速度只用方向（`_gravity_up` 归一化）。少一个节点 |
| `livox_bridge_tx`（推 PC 点云） | `--mode auto` | V3 下 `cloud` 源（配准后的世界系点云）没了，会退到 `points`（`/livox/lidar` 原始系）→ PC 3D 还能看，但不再是配准图 |

---

## 3. 部署方案

原则：**先把"能开走"和"能停住"分开验**，任何一阶段不达标就停在这一阶段。全程 `.estop` 是最后一道闸，物理急停不撤。

> **现状更正（2026-12-10）**：下面 3.0/3.1 里那套 `v3_host` / `v3_ws` 中间工作区已经
> **不用了**，板上就一份运行时：
> **源码 `/home/cat/work_space_A3DE/host_stack/src`（`--symlink-install`，
> 改 python 不用重新 build）+ 脚本在工作区根**。日常改完代码的落盘动作只有三条：
>
> ```bash
> cd /home/cat/work_space_A3DE
> # 1) 源码：仓 → 运行时（python 包是符号链接，改完直接生效；C++ 才要 colcon build）
> rsync -a --delete --exclude __pycache__ --exclude .pytest_cache \
>       A3D-E_navigation/src/a3d_nav/      host_stack/src/a3d_nav/
> rsync -a --delete --exclude __pycache__ --exclude .pytest_cache \
>       A3D-E_navigation/src/a3d_board_io/ host_stack/src/a3d_board_io/
> rsync -a --delete --exclude __pycache__ --exclude .pytest_cache \
>       A3D-E_navigation/src/a3d_bringup/  host_stack/src/a3d_bringup/
> # 2) 脚本/PC 端：仓 → 工作区根（web_ui.py、run_a3de.sh、a3d_ros_cli.py、a3d_pc_win.py…）
> for f in web_ui.py run_a3de.sh env_a3de.sh a3d_ros_cli.py check_integrity.sh A3D_RUNBOOK.md; do
>   cp A3D-E_navigation/tools/$f .
> done
> cp A3D-E_navigation/pc/a3d_pc_win.py .
> # 3) 对账（V3 必须指定基准分支，否则会拿 V2 基线比、--fix 还会把 V3 降级）
> A3DE_BASELINE=v3-board ./check_integrity.sh
> ```
>
> `a3d_ros_cli.py` **必须和 `web_ui.py` 在同一个目录**（web_ui 按 `__file__` 旁边找它，
> 它是「清空地图/前往目标」在 ROS 上下文死掉时的兜底进程，见 §16）。

### 阶段 0 — 落盘与静态检查（不接底盘，10 分钟）

```bash
cd /home/cat/work_space_A3DE
# 1) V3 源码就位（已做到：v3_host 稀疏检出）
ls v3_host/src/{a3d_nav,a3de_deploy}

# 2) 单测（已实测 112 passed）
source env_a3de.sh
cd v3_host/src/a3d_nav && PYTHONPATH=$PWD:$PYTHONPATH python3 -m pytest test -q
cd ../a3de_deploy && PYTHONPATH=$PWD:$PYTHONPATH python3 -m pytest test -q
cd /home/cat/work_space_A3DE
```

**新建一个 V3 工作区**，不要就地覆盖 `host_stack`（回退要一秒）：

```bash
mkdir -p v3_ws/src && cd v3_ws/src
ln -s /home/cat/work_space_A3DE/v3_host/src/a3d_nav .
ln -s /home/cat/work_space_A3DE/v3_host/src/a3de_deploy .
# 只补板上要用的：点云/PC 通道沿用 host_stack 的 a3d_bringup
ln -s /home/cat/work_space_A3DE/host_stack/src/a3d_board_io .
ln -s /home/cat/work_space_A3DE/host_stack/src/a3d_bringup .
cd .. && colcon build --symlink-install --packages-up-to a3d_nav a3de_deploy a3d_board_io a3d_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select a3d_nav a3de_deploy && colcon test-result --verbose
```

验收：`ros2 pkg prefix a3d_nav` 指到 `v3_ws/install/`；`colcon test-result` 无 failed；`fast_lio` **不出现在** `a3d_e_node` 的依赖链里。

### 阶段 1 — 参数落盘（3 个文件，先改这 3 处就能跑，其余沿用 V3 默认）

新建 `v3_ws/src/a3d_board_io/config/a3d_v3_overlay.yaml`（在 `robot.yaml` 之后加载）：

```yaml
/**:
  ros__parameters:
    # ---- 1 Hz GNSS 对齐（G3）----
    gnss_window: 3          # 3 帧中值 ≈ 3 s；原来是 10 帧=10 s
    gnss_min_fixes: 3       # 3 s 出原点；原来 5 帧=5 s
    gnss_max_age: 1.5       # 容忍 1 Hz 的 1 s 间隔；原来 0.5 s 会丢一半更新
    gnss_update_hz: 1.0
    gnss_min_sigma: 0.6
    gnss_gate_chi2: 13.8

    # ---- 起步安全（G2）----
    scan_enabled: false          # 首跑关掉；阶段 3 再用 launch 参数临时打开
    scan_before_escape: true     # 逃逸前扫描：收益大，且不需要目标
    startup_spin: false

    # ---- 目标（配合门控，没目标不许走）----
    goal_x: 0.0
    goal_y: 0.0
    goal_tolerance: 1.0

    # ---- 首跑保守（G9）----
    v_max: 0.16                  # 先用下限，稳了再抬到 0.26
    detect_grace_frames: 600
    log_csv: /home/cat/work_space_A3DE/.a3d_run/a3de_run.csv
    escape_csv: /home/cat/work_space_A3DE/.a3d_run/a3de_escape.csv
```

启动参数里替换掉 `fast_lio` 那一档（`run_a3de_v3.sh`，从 `run_a3de.sh` 改 3 段）：

```bash
# 4. LIO → 换成 a3de_odom（不再启动 fast_lio、不再 source a3d_imu_si）
st_sup odom ros2 run a3de_deploy a3de_odom --ros-args \
   -p twist_topic:=/a3d/motion_setpoint -p imu_topic:=/livox/imu \
   -p odom_topic:=/odom -p publish_tf:=true -p rate:=30.0

# 5. 静态 TF：父 base_link、子 livox_frame（G5；符号要现场核，见下）
st tf ros2 run tf2_ros static_transform_publisher \
   --x 0 --y 0 --z 0.195 --roll 0 --pitch 0.0872665 --yaw 0 \
   --frame-id base_link --child-frame-id livox_frame

# 6. A3D-E：source 换成 localmap_v15，frame 换成 enu
st_sup a3d ros2 run a3d_nav a3d_e_node --ros-args "${PARAMS[@]}" \
   -r /a3d/status:=/a3d/status_raw \
   -r /a3d/motion_setpoint:=/a3d/motion_setpoint_raw \
   -p use_sim_time:=false -p startup_spin:=false -p scan_enabled:=false
```

### 阶段 2 — 干跑 + 自检（不接底盘）

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py          # 雷达，PointCloud2
./run_a3de_v3.sh --no-chassis                                 # 全栈但不接底盘
ros2 run a3de_deploy a3de_preflight                           # V3 版自检
```

日志必须逐条对上（`docs/V3_GNSS_LOCALIZATION.md` §3 给的判据）：

```
SourceV15: ... yaw=fused frame=enu
A3D ready: source=localmap_v15 ... frame=enu
V15 ENU origin lat=... lon=... (first)
V15 ENU initialised: E=... N=... psi=+0.0deg
```

`a3de_preflight` 的 V3 项：`imu ≥150 Hz`、`cloud ≥7 Hz`、`odom ≥10 Hz`、`tf`（`enu→base_link` **和** `odom→base_link` 都可查）、`planner`（`/a3d/status` 有、`source anchor ≥2 Hz`、`map_points≥200`）、`gnss ≥5 Hz` ← **这一项在板上必然 FAIL（1 Hz）**，要么把判据改成 ≥0.8 Hz，要么加 `--skip gnss`。

TF 符号核对（G5，关键）：
```bash
ros2 run tf2_ros tf2_echo base_link livox_frame     # 应 z≈+0.195, pitch≈+5°
ros2 run tf2_ros tf2_echo enu base_link             # 平地静止：roll/pitch < 1°
```

### 阶段 3 — 标定（车轮会转，留 1.5 m 净空，`.estop` 撤掉但手不离开急停）

1. **转向尺度**：`ros2 run a3de_deploy a3de_bench_turn --pose-topic /odom` → 填 `odom_w_scale`。
2. **前进尺度**：直线 10–20 m，比较指令/实测距离 → `odom_v_scale`；再填 `predict_v_scale`。
3. **`initial_psi`（G4，最容易翻车的一步）**：两种办法，建议 ②-
   - ① 摆位法：上电前把车头对准**正东**（ENU +x），`initial_psi: 0.0`。简单粗，但受"对准"精度限制（±3° → 20 m 后 ±1 m）。
   - ② **用 GNSS 反算（推荐）**：车直行 15–20 m（>10 m 才有可观性），记 `/odom` 的 yaw 与 `/gnss/fix` 两端点的 ENU 位移方位角 `atan2(ΔN, ΔE)`，
     `initial_psi = bearing_gnss − yaw_odom`，回填后再直行一次复验（目标：指向误差 < 5°）。
   - ③ 远期：把 `gnss_align.py` 的 Umeyama 接进 `SourceV15` 做在线 psi 初值，或开 `gnss_update_psi: true` 试（V3 标为 experimental）。
4. **扫描**：`scan_enabled:=true` 跑一次 360°，看是否真的是 12.5 s 转满一圈、`scan.result='angle'`（不是 `timeout`）。

验收：直行 20 m 后 `/odom` 与 GNSS 位置差 < 1.5 m；转向 90° 后 yaw 误差 < 5°。

### 阶段 4 — 低速首跑（接底盘，v_max=0.16）

```bash
rm -f /home/cat/work_space_A3DE/.estop
./run_a3de_v3.sh --pc <PC_IP>        # 或先不加 --pc，只看板端日志
```

观察顺序（每 30 s 一句）：
- `state=NAVIGATE dist=… theta=… vR=…` 在动、`vR>0`；
- `escape.mode` 不进 `ESCAPE` 最好；进了就看 `/a3d_e/status` 的 `field_blind` 是不是 `true`（true = 盲逃逸在起作用，**不是停车**）；
- `V15 GNSS fixes=…` 每 100 帧一条，`sigma` 应该 ~0.6–1.5；
- `tail -f .a3d_run/telemetry.log` 的 `gate` 字段应为空（`no_goal`/`estop`/`lio_timeout` 都不该出现）。

### 阶段 5 — 接回 PC（G1，这是工作量最大的一块）

`a3d_pc_telemetry` 要改 6 处：

| # | 改法 |
| --- | --- |
| 1 | `/lio/odometry` → 订阅 `/odom`（`a3de_odom` 发的），`publish_odom()` 关掉或改成纯透传（G6） |
| 2 | `lio_timeout` / `lio_far` / `_check_lio_health`：`/odom` 由本进程自己积分，不会再断流 → 这段改成"`/odom` 停滞 >2 s 就报 gate"，自愈逻辑删掉（没东西可重启，除非重启 `a3de_odom`） |
| 3 | `/a3d/ssmap`：`/lio/local_map` 没了 → 在 `a3d_e_node` 里把 `SourceV15.world_points()`（`source_v15.py:270`）按 `map_frame` 打成 PointCloud2 发出来（约 10 行），`pc_telemetry` 改成订阅它 |
| 4 | `/a3d/clear_map`：不再重启 LIO，只重启 `a3d_e_node`（+ `a3de_odom`），并把 `restart_patterns` 改成 `a3d_nav/lib/a3d_nav/a3d_e_nod[e],a3de_deploy/lib/a3de_deploy/a3de_odo[m]`；顺手把 G10 的 `local_map_v15.clear()` 改掉 |
| 5 | 门控策略**加一条**：`require_goal` 同时挡 `SCAN`（否则扫完自转/启动自转仍会被放行，G2） |
| 6 | 目标坐标系：`/goal_pose` 的 `frame_id` 从 `map` 改成 `enu`（纯标签，节点不校验），但**给操作员的语义要写进页面**：`(x,y)` 现在是"ENU 原点以东/以北" |

验收：PC 上能看到扇区图、局部图、位姿；点"停机"→ 车立刻停；点"前往目标"→ 车动；点"清空地图"→ 12 s 后以当前位姿为原点。

### 回退（1 分钟）

```bash
./run_a3de_v3.sh --stop
./run_a3de.sh --stop                      # 旧链路全停
# 需要回到 V2：直接跑原来的
./run_a3de.sh --pc <PC_IP>
```

`host_stack` 一个文件都没动，回退就是换一条启动命令。

---

## 4. 建议顺带做的两件（都小、都直击 V3 的短板）

### 4.1 编码器里程计（G7，~40 行）

`lower_bridge` 加 `T` 轮询（10 Hz，和 `V` 流交错），解析 `TELEM l= r= sl= sr= lp= rp=`，用 `(sl+sr)/2 · 轮径 · 2π` 算 `v_wheel`、`(sr−sl) · 轮距` 算 `ω`，发 `/wheel/twist`；`a3de_odom` 加一个 `use_wheel:=true` 分支用它替代指令 `v`。

价值：把"打滑/侧滑不可观、10–20 m 内可用"变成"实测轮速闭环"，这是 V3 在别的车上做不到、**在你这台车上能做到**的事。风险低（新话题、默认关）。

### 4.2 重力低通（G8，~20 行）

把 11-30 在 M2 上验过的 `smooth_up(acc, prev, dt, tau)` 搬到 `SourceV15.on_imu` + `_gravity_up`，`gravity_lpf_tau: 0.3`。判据用同一套：地面带格内 z 极差 / `>0.45` 占比。

---

## 5. 一行一行的改动清单（照做即可）

| 文件 | 改动 | GAP |
| --- | --- | --- |
| `v3_ws/src/a3d_board_io/config/a3d_v3_overlay.yaml` | **新建**，见阶段 1 | G3/G2/G9 |
| `run_a3de_v3.sh` | 由 `run_a3de.sh` 改：删 `a3d_imu_si`+`fast_lio` 两段，加 `a3de_odom` 段，静态 TF 改父/子帧 | G5/G12 |
| `v3_host/src/a3d_nav/a3d_nav/source_v15.py` | `on_imu` 加 LPF；（可选）发 `/a3d/ssmap` | G8/G1-3 |
| `v3_host/src/a3d_nav/a3d_nav/local_map_v15.py:284` | `self.pose[:] = 0.0` → `self.pose = np.zeros(4)` | G10 |
| `host_stack/src/a3d_board_io/a3d_board_io/pc_telemetry.py` | 6 处，见阶段 5 | G1/G6 |
| `host_stack/src/a3d_nav/a3d_nav/lower_bridge.py` | 加 `T` 解析 + `/wheel/twist`（可选） | G7 |
| `a3de_deploy/preflight.py` | `gnss` 判据 ≥5 Hz → ≥0.8 Hz（板上 1 Hz） | G3 |

> 注：前 4 项在 `v3_host`（V3 侧），后 3 项在 `host_stack`（板端适配侧）。**不要**把 `host_stack/src/a3d_nav` 的旧 `a3d_node.py` 覆盖到 V3 上——那会把 `source`/`localmap_frame`/`SourceV15` 全删掉（`a3d_node.py` 的差异只有 229 行 / 18 处 hunk，看着像"小改"，实际是入口）。

---

## 6. 要你定的三件事

1. **定位腿**：直接上 V3（无 LIO，指令推算 + 1 Hz GNSS），还是先做 **V3 + 编码器里程计**（4.1）再上车？后者多半天工作量，但把"打滑不可观"这个最大退化解掉了。我倾向后者。
2. **PC 侧**：阶段 5 的 `pc_telemetry` 改造（6 处）是现在就做，还是先让 V3 **裸跑**（`--no-pc`，只有板端日志 + `.estop` 手动）跑一轮看算法本体？裸跑最快，但没有 PC 门控，"没目标不走"要靠 `goal_x=0/goal_y=0` + 人盯。
3. **`predict_max_correction`**：V3 主张 `0.0`（硬重置），我们板上是 `0.10`（给 LIO 跳变兜底）。换 ENU 后 LIO 跳变没有了，但 `a3de_odom` 的积分误差会以其它形式出现——建议首跑先用 `0.0`（V3 默认）并在 CSV 里盯 `perr`，你有空时回一句倾向。

---

## 附：本次取到的 V3 与板上代码的实证差异（备查）

| 文件 | 板上字节 | V3 字节 | 差异性质 |
| --- | ---: | ---: | --- |
| `a3d_core.py` | 25248 | 25248 | **完全相同** |
| `lower_bridge.py` / `lower_emulator.py` / `scan.py` / `plot_*.py` | — | — | **完全相同** |
| `a3d_e_core.py` | 34848 | 39305 | +4457：`field_blind` 盲逃逸、`goal_side_*`、`close_goal_*`、`goal_tolerance`、`_select_for_dist` |
| `a3d_e_node.py` | 15259 | 21996 | +6737：`on_goal` 清逃生状态、`force_vp/force_side`、`field_blind` 上报、CSV 追加 |
| `a3d_node.py` | 43730 | 45736 | +2006 / 229 行 diff：`source`、`localmap_frame`、`SourceV15`、`_pose_from_source`、状态里加 `source`；**删掉 `gnss_hold`** |
| `pose_predictor.py` | 5943 | 6008 | 微调 |
| 新增 | — | — | `source_v15.py`(29131)、`local_map_v15.py`(12699)、`yaw_fusion.py`(10147)、`enu_kf.py`(10086)、`gnss_align.py`(7515)、`surface.py`/`surface_map.py`/`surface_builder.py`/`enu_node.py`/`goal_router.py`/`lio_supervisor.py` |
| `a3de_deploy` | V2 版（launch 起 `fast_lio`+静态TF+`a3d_e_node`+`lower_bridge`；preflight 查 `lio`） | V3 版（`a3de_odom` 替代 `fast_lio`；preflight 查 `odom`；新增 `odom.py`/`odom_math.py`/`a3de_odom`） | 整包替换 |

---

## 9. 实施记录（2026-12-10，落地版）

按"V3 为准 + 编码器里程计 + PC 侧要改"执行完毕，落在分支 **`v3-board`**。
**没有采用 V3.1 的 `a3de_deploy` 包**（systemd/udev/preflight/turn-bench 那套），
而是把 V3 的算法本体移植进板端既有的 host_computer 集合
（`src/a3d_nav` + `src/a3d_board_io` + `tools/run_a3de.sh`）。

### 9.1 做了什么

| 层 | 改动 |
| --- | --- |
| 算法本体 | `src/a3d_nav` 整体换成 `v3.1-deploy-ready` 的版本（`source_v15` / `local_map_v15` / `yaw_fusion` / `enu_kf` / `gnss_align` / `pose_predictor`，以及 A3D-E 的 `field_blind` 盲逃逸、`goal_side_*`、`close_goal_*`）|
| 里程计 | V3 的 `a3de_odom` 折进 `a3d_nav`：`a3d_nav/odom.py` + `odom_math.py` + `scripts/a3d_odom`；**新增 `use_wheel` 分支**，平移用编码器实测、航向仍用陀螺 |
| 编码器 | `lower_bridge` 每 `wheel_poll_hz`(10 Hz) 发一次 `T`，解析固件回包 `TELEM l= r= sl= sr= lp= rp=`（`Hiwonder/System/app.c` 的 `HOST_CMD_TELEM` 分支，**只读、不打断运动**），按 `[d_m, d_theta, v, w]` 发 `/a3d/odom_cmd`。`wheel_source: rps`（用实测履带 rps，左履带符号由固件已修正）/ `pulses`（用 `lp`/`rp` 计数，需 `left_pulse_sign=-1`）|
| 局部图 | `SourceV15` 新增 `/a3d/local_map` 发布（2 Hz，世界系 PointCloud2）—— V2 里这张图是 FAST-LIO 的 `/lio/local_map` 话题，V3 的图在节点内，PC 侧需要一个来源 |
| 重力低通 | `SourceV15.smooth_up()` + `gravity_lpf_tau`：在 200 Hz IMU 上做一阶 IIR（默认 0 = V3 原样，板上 overlay 设 0.3 s）|
| 启动扫描 | `a3d_node` 新增 `scan_startup`：只跳过**启动**那次 360° 自转，逃逸前扫描照旧（`scan_before_escape`）|
| 话题拆开 | `a3d_odom` 发 `/a3d/body_odom`（odom 系 + TF `odom→base_link`）；PC 看的 `/odom` 仍由 `pc_telemetry` 从 ENU 位姿转发 —— 两个发布者不再抢同一话题、坐标系也不打架 |
| PC 侧 | `pc_telemetry`：位姿源 `/lio/odometry`→`/a3d/odometry`，地图源 `/lio/local_map`→`/a3d/local_map`，`/odom` 的 frame 改参数（`enu`），复位目标改成 `a3d_e_node + a3d_odom`，`map_reset_mode=none` 的提示改成 V3 语义；门控参数名 `lio_timeout`/`lio_far` 沿用（PC 页面按名显示）|
| 参数 | `a3d_board_io/config/a3d_robot_overlay.yaml` 整份按 V3 重写（1 Hz GNSS 三项、ENU、LocalMap、scan、16 Hz 帧数、`predict_max_correction: 0.0`、`goal_tolerance: 1.0`、`escape_min_v_ratio: 0.25`）|
| 启动 | `tools/run_a3de.sh` 重写：去掉 `a3d_imu_si` 与 `fast_lio`，加 `a3d_odom`，静态 TF 改成 `base_link→livox_frame`（父/子反了），底盘桥带编码器参数，预检加 ENU 初始化判定 |
| 退役 | `host_stack/src/a3de_deploy`（V2 版部署包）删除；`apply_host_patches.sh` / `run_e2e.sh` 标注为"仅 V2 回退用" |

### 9.2 验证（本机 RK3588 实测）

```
colcon build  --packages-select a3d_nav a3d_board_io      ✓ 2 包 8.5 s
colcon test   --packages-select a3d_nav a3d_board_io      ✓ 137 tests, 0 failures
```

新增单测：`test_odom.py`(13)、`test_lower_telem.py`(4)、`test_gravity_lpf.py`(9)。

**离线冒烟（真实 bag，无硬件、无 LIO、无 GNSS）** —— `tools/a3de_selftest/run_v3_smoke.sh`：

```
回放 bags/a3d_20261206_100046（/livox/lidar + /livox/imu）→ a3d_odom + SourceV15
status=123 odometry=123 local_map=11
local_map points: max=15549 min=2484 n=11      ← 图在长
pose=(0.291, 0.017)
status: {'state': 'NAVIGATE', 'source': 'localmap_v15', 'dist': 39.709,
         'theta': 5.7596, 'v_ratio': 0.4399, 'valid_cells': 22, 'map_points': 4394}
```

即：**没有 FAST-LIO 也能从 `/livox/lidar` 出 2.5D 图、出 A3D 场、出位姿/状态**。
这条腿用 `localmap_frame=odom`（不需要 GNSS），等价于 V1.5；ENU 那条腿必须有真 GNSS。

### 9.3 上车还差什么（只能在车上做）

1. **`initial_psi` 标定**（G4）：直行 15–20 m，`initial_psi = GNSS 航迹角 − /a3d/body_odom 的 yaw`，回填后复验指向误差 <5°。这是唯一一个"不做就朝错方向开"的项。
2. **编码器符号核对**（G7）：手推机器人向前 0.5 m，`/a3d/odom_cmd` 里 `d` 必须是**正**的；若为负，把 `left_pulse_sign` 翻号（`wheel_source=pulses` 时）或检查 `wheel_source=rps` 下 `l/r` 的符号。判据：直行 10 m，`/a3d/body_odom` 的位移与卷尺误差 <5%。
3. **`odom_v_scale` / `odom_w_scale`**：V3 的 `robot.yaml` 要求用 `a3de_bench_turn` + 直线标定；我们没搬那个脚本，用同一台账本在 `/a3d/body_odom` 上量 `w_measured/w_cmd` 即可。
4. **udev**：`/dev/a3de_lower` 未安装 → 目前 `run_a3de.sh` 直接用 `/dev/ttyACM0`（`A3D_LOWER_PORT` 可覆盖）。
5. **`.estop` 闩锁**：动车轮前 `rm -f .estop`。
6. `a3de_preflight` 没搬（属于 `a3de_deploy`）；现用 `run_a3de.sh --check` + 第 5 步的 ENU 初始化判定代替。若要独立的"一键自检"，后续可从 V3 的 `a3de_deploy/a3de_deploy/preflight.py` 单独抽出来（它已把 `lio` 检查换成 `odom`）。

### 9.4 与第 6 节"要你定的三件事"的对应

| 问题 | 采纳 |
| --- | --- |
| 定位腿 | **V3 + 编码器**（`use_wheel=true`，实测轮速；无 TELEM 时自动回退到 V3 上游的指令推算并在 `cmd_fallbacks` 里记账）|
| PC 侧 | **改**（`pc_telemetry` 6 处，PC 的 web_ui / a3d_pc_win / livox_bridge_tx 仍然一行不改）|
| `predict_max_correction` | **0.0**（V3 口径）|

---

## 10. 台架实测（2026-12-10，机器人架空在测试台上）

车上带 `/dev/ttyACM0`（下位机）、`/dev/ttyUSB0`（GNSS）、Livox Mid-360。
架空 = **轮子能空转、车体不能动、室内无星**，所以这一轮只覆盖"不依赖车体运动/GNSS"
的部分，并顺手改掉了三个只有真硬件才暴露的问题。

### 10.1 实测数据

| 项 | 实测 | 说明 |
| --- | --- | --- |
| 下位机握手 | `STATUS state=0 yaw=-16.4 ready=1 yawv=1` | 固件在跑，QMI8658 航向可用 |
| `T` 遥测 | 10 Hz 可轮询，`TELEM l= r= sl= sr= lp= rp=` | 只是**不能和 `V` 挤同一个窗口**（见 10.2）|
| 雷达 | 10.00 Hz，20003 点/帧，`frame_id=livox_frame`，帧间隔 100.0 ms | 1.2 MB/s，符合基准 |
| IMU | 200.1 Hz，`|a|=0.995` → **单位 g**，静止陀螺零偏 ≈0.21 °/s | `_gravity_up` 归一化后单位无关 |
| 安装倾角 | 重力根 `(-0.068,+0.017,+0.992)` → **≈4.0°**（横滚 1.0°）；12-06 老 bag 上算得 **5.30°**（横滚 0.3°） | 两份数据一致：真机确实前倾约 5° |
| 驱动 orientation | **常数恒等四元数 (0,0,0,1)**，200 Hz 全是它 | ⚠ 见 10.2 第 1 条 |
| 前进符号 | `l=+0.425 r=+0.393`（`V,0.5,0.5`），`lp` 减小、`rp` 增大 | 符号全对 |
| 后退 | `d = -0.120 m` | 符号对 |
| 差速右转 | `dyaw = -88.2°`，平移 ≈0 | 符号对、几何对（`track_gauge=0.150` 合理）|
| 里程计闭环 | `v=0.2 m/s` 跑 6 s → `/a3d/odom_cmd` Σd=**1.173 m**（理论 1.20），`/a3d/body_odom` x=**1.173 m** | 尺度误差 <3%（含启停斜坡）|
| PC 契约 | `/a3d/status` 10 Hz（含 x/y/yaw/goal/gate）、`/a3d/sectors` 1.8 Hz、`/a3d/ssmap`、`/odom` 16 Hz、TF `odom→base_link` 与 `base_link→livox_frame`(z=0.195) 均可查 | PC 侧一行不改 |
| 复位服务 | `/a3d/clear_map` → `killed: [a3d_e_node:ok, a3d_odom:ok]`，看护循环 12 s 内拉起 | 复位链路可用 |
| 扫描超时 | `SCAN (startup) … SCAN done: 4 deg in 25.0s (timeout)`，之后继续规划 | 车体不动时靠 timeout 兜底，不卡死 |
| 算力 | `proc=42–52 ms` / 10 Hz 帧；整栈约 2 核；SoC **41 °C**，load 5.0 | 比 V2（LIO）明显轻 |
| GNSS | `{"fix":0,"sats":0,"hdop":25.5,"alive":true}` | 室内无星，ENU 无法初始化（预期）|

### 10.2 台架上发现并修掉的三个问题

1. **驱动给的 orientation 是恒等四元数 → V3 的重力补偿其实没生效。**
   `_gravity_up()` 原本"四元数优先"，而板上驱动 200 Hz 全发 `(0,0,0,1)`，
   于是 `up=+z`、等于**不做倾斜补偿**，实测约 5° 的安装倾角原样留在图里；
   再叠上静态 TF 里那 5° 就是重复计数。
   改法：`_gravity_up` **加速度优先**（四元数只作兜底），静态 TF 的旋转改成 **0**。
2. **固件 `s_host_pending` 只有一个槽，`V` 和 `T` 会互相覆盖。**
   `app.c` 的主循环是"解析所有完整行 → 应用最后一条"，所以同一 10 ms 窗口里的
   `V` 和 `T` 只有后到的生效。台架上直接表现为"发了 V 轮子不动"（被紧随的 T 吃掉）。
   改法：`lower_bridge` 里 **发过 `T` 之后 20 ms 内不发 `V`**（V 才是安全相关的）。
   顺带发现 `V` 在固件里是**锁存 60 s**（`HOST_MOTION_DIRECT` + `HOST_LINEAR_TIMEOUT_MS`），
   不需要 30 Hz 心跳。
3. **`lp`/`rp` 是 PWM 占空比，不是编码器计数。**
   `app.c` 的注释就写着「实测 rps、目标 rps、PWM」，台架实测也印证：
   0.333 rps 跑 2.6 s 只回 249/281，而 1980 counts/rev 应该上千（比值 0.14）。
   改法：编码器里程计**只用 `l`/`r`（实测履带 rps）**；`wheel_source=pulses` 会告警并回退。

另外两处小修：串口 `readline()` 会把回包读成碎片（丢 ~25% 的 TELEM）→ 改成按 `\n`
缓冲组行；轮询阈值从 `1.0×周期` 改成 `0.9×周期`（20 Hz 定时器抖动会让有效轮询率掉到
7.6 Hz）→ 现在实测 **9.4 Hz**（要 10 Hz）。`scan_timeout` 60 s → 25 s
（标称 2π/0.5 = 12.6 s，给 2× 余量，免得打滑时白等一分钟）。

### 10.3 台架**验不了**的三件事（都要靠户外那趟 bag）

| 项 | 为什么台架验不了 | 户外怎么验 |
| --- | --- | --- |
| 陀螺符号/尺度（P0 航向融合） | 轮子空转时**车体不转**，陀螺读数≈0（实测原地"转 107°"时陀螺只积出 0.011 rad=0.6°）。这是台架的正常结果，不是故障 | ③ 原地转 360°，`analyze_bag_v3.py` 会算编码器 dyaw / 陀螺 ∫wz 的符号与比值 |
| `initial_psi`（odom→ENU） | 需要 GNSS 走出 ≥5 m 的航迹 | ② 直线 15–20 m，脚本直接给出 `initial_psi` |
| 地面坡度/格内 z 极差 | 架空后 6 m 内只有墙和"斜着看下去的地面"，A3D 场几乎全空（实测 `valid_cells=2~10/144`），此时 `field_blind` 正确地接管 | ④ 正常跑一段，看地面带法向倾角应 <1°、`>0.45 m` 占比 |

> 台架上"`valid_cells` 几乎为 0 → 进 ESCAPE → `v_ratio=0.25` 盲走"这条链路
> 反而**被顺带验证了**：没有可行扇区时车不是停在原地，而是按
> `escape_min_v_ratio` 继续走 —— 就是"不停车"那条红线。

## 11. 户外那趟怎么做（一次性收齐所有标定）

### 11.0 台架上已经把 PC 那一整条链跑通了（2026-12-10 实测）

| 操作 | 板端接口 | 台架结果 |
| --- | --- | --- |
| 下发任务 | `POST /goto?x=&y=` | `{"ok":true,"confirmed":true}`，A3D 回显确认；**会自动解除停机闩锁** |
| 锁机 | `POST /estop` | `{"ok":true,"latched":true}`，写 `.estop`；门控 4/4 PASS 已有单测 |
| 清空点云 | `POST /map/clear` | `{"ok":true,"action":"a3de_restart","killed":[a3d_e_node:ok,a3d_odom:ok]}`，14 s 后节点已重启 |
| 录制 rosbag | `POST /record?action=start|stop` | 12 s 录出 **60.7 MB**；22 个话题（含 `/a3d/odom_cmd`、`/a3d/body_odom`、`/a3d/local_map`、`/a3d_e/status`）；`/cloud_registered`、`/a3d/map_cleared` 是 V2 遗留、自动跳过 |
| 任务控制 | `POST /mission?action=start|stop|home` | 同上链路 |

⚠ 两点台架踩到的：
1. `web_ui.py` 必须**不带** `--no-lidar` 起，否则它不建 ROS 节点，`/goto` 与
   `/map/clear` 会回 `ros_unavailable`（`run_a3de.sh` 里本来就没带，没问题）。
2. 锁机时**不要**再直接写 `/dev/ttyACM0` —— 串口归 `lower_bridge` 独占，
   两进程同写会把 `V,<l>,<r>` 的帧打散。已改成：闩锁为主，`--no-chassis`
   时跳过直写（回复里带 `"latched":true` 与说明）。

录像占用：**约 5 MB/s ≈ 300 MB/分钟**（1.8 GB/6 分钟）。本机剩余 35 GB
≈ 可录 110 分钟，`bag_start` 自带 2 GB 余量下限检查。

### 11.1 操作步骤


1. 车上：`./run_a3de.sh --no-pc`，等 `a3d.log` 出现 `A3D-E enabled`，`/gnss/status` 的 `fix>0`。
2. **平地**、周围 6 m 空、上方有星；`rm -f .estop`。
3. 另开终端：`tools/a3de_selftest/record_bag.sh`（话题白名单已经配好）。
4. 按提示做 4 段动作：**静止 30 s → 直线 15–20 m → 原地左转 360° → PC 下发目标自己跑一段**。
5. 回来跑：`python3 tools/a3de_selftest/analyze_bag_v3.py bags/v3_<时间戳>`，
   它会直接打印 `initial_psi`、`odom_v_scale`、`odom_w_scale`、陀螺符号、
   地面倾角、格内 z 极差、`field_blind` 次数。
6. 把前三个数字填进 `src/a3d_board_io/config/a3d_robot_overlay.yaml`，重跑一次复验。

---

## 12. IMU 到底能给什么 + 手转 90° 实测（2026-12-10）

### 12.1 结论：gyro + acc 都是好的，姿态（四元数）**不存在**

| 来源 | 证据 |
| --- | --- |
| Livox 协议 | `livox_ros_driver2/src/comm/lidar_imu_data_queue.h`：IMU 数据结构只有 `gyro_x/y/z`(rad/s) + `acc_x/y/z`(g) 六个 float，注释写明 "Based on the IMU Data Type in Livox communication protocol" |
| 驱动 | `lddc.cpp:490-495` 只映射这六个字段，**从不给 `orientation` 赋值** → 恒为 ROS 默认 (0,0,0,1)，协方差全 0；`lddc.cpp` 里没有任何姿态解算 |
| SDK | `LivoxLidarInstallAttitude{roll_deg,pitch_deg,yaw_deg}` 是 `SetLivoxLidarInstallAttitude()` 的**安装外参设置**，不是测量值 |

⇒ Mid-360 是 6 轴 IMU（无磁力计、无 AHRS），**姿态在物理上不存在**，不是驱动 bug。

### 12.2 实时数据（200 Hz）

```
accel = (-0.063, +0.027, +0.996) g   |a|≈0.99 → 单位 g，安装倾角 4.0–5.0°
gyro 零偏：z +0.19 °/s，y −0.17 °/s；噪声 std 0.06 °/s
下位机 QMI8658：STATUS yaw=，漂 −0.21 °/s（第二路、固件融合过的航向）
```

### 12.3 手转 90°（逆时针）实测 —— 陀螺直接可用

`probe_imu_live.py` 同屏记录雷达陀螺与下位机 yaw，人工把车体逆时针转 90°：

| | 起点(t=2.6 s) | 终点(t=11.3 s) | 变化 |
| --- | ---: | ---: | ---: |
| `∫gyro_z`（雷达） | +0.5° | +91.9° | **+91.4°** |
| 下位机 QMI8658 yaw | +1.9° | +91.7° | **+89.8°** |

- 静态零偏实测 +0.19 °/s，8.7 s 期间贡献 ≈1.65° → **去零偏后 ∫gyro_z ≈ 89.75°**，与
  下位机 yaw 差 **0.05–0.2°**（90° 上 0.2% 量级）→ **`gyro_scale = 1.0` 直接可用**。
- 符号：逆时针 → gyro z **为正**，下位机 yaw 也是**增大** → **`gyro_scale` 不用取负**。
- 之前观察到的"两路零偏漂移符号相反（+0.19 vs −0.21 °/s）"是**巧合**，已排除反装。
- 转动过程中安装倾角稳定在 4.0–5.0°（手转带来的线加速度没污染倾角估计）。

### 12.4 由此发现的**第三个**硬件不兼容：航向会被冻住

V3 的 `yaw_source=fused` 是 `yaw = imu_yaw + yaw_corr`，其中 `imu_yaw` 取自 IMU 姿态、
`yaw_corr` 只修零偏。而板上 `imu_q` 恒为 (0,0,0,1) → `imu_yaw ≡ 0`
→ **`yaw = yaw_corr ≈ 0`，规划器航向永远不动**（地面上任何转向都会把 2.5D 图揉烂）。

修法（`source_v15.py`，与重力那条同源）：新增 `attitude_ok(q)`，把"恒等四元数"
判定为**没有姿态**；此时航向回退到 `/a3d/body_odom` 的 yaw（那是 `a3d_odom` 里陀螺
积分出来的，就是 12.3 验过的那条）。`gyro z` 仍然照给，ZARU 零偏估计不受影响。
新增 `test_attitude_fallback.py`（8 项）覆盖：恒等/真姿态/NaN/全零、回退到 `/odom`、
`imu` 模式也回退、有真姿态时仍取最新样本。台架全量 **134 tests 通过**。

> 现场验这条修复：`./run_a3de.sh --no-pc` 起着，另开终端
> `python3 tools/a3de_selftest/probe_stack_yaw.py`，手转车体 90–360°，
> 它会打印 `∫gyro_z 变化` vs `节点 yaw 变化`，差值 ≤5° 即通过。

## 13. 混合里程计的 GNSS 修正改成 0.2 Hz + 5 s 均值（2026-12-09 夜）

### 13.1 为什么要改：GNSS 后来**根本进不来**

复看 12-09 那三段户外 bag（`a3d_20261209_161822 / 162113 / 162605`）发现：
`V15 GNSS rejected` 成片出现，某一段 109 次修正里**只接受了 15 次**。
GNSS 一旦被拒就不再参与，位姿退化成纯航位推算 ——
`/a3d/status` 的 `x,y` 与 `/gnss/fix` 的 ENU 位置能差到 **6.5 m**。
PC 上看到的"里程计尺度不对"就是这个：**不是显示缩放错了，是位姿本身偏了**。

根因是滤波器**过度自信**：V3 上游按 FAST-LIO 调的过程噪声
`sigma_trans=0.02 m`、`rel=0.01`（每帧只给 ±2 cm），P 小到 1e-4 量级，
于是航向误差攒出来的 0.3 m 偏差在 2D 卡方门（`gnss_gate_chi2=13.8`）看来
就是"10 m 级多径跳变"，一律拒掉；而且**拒了也不承认自己不确定**，永远锁不回来。

### 13.2 改了五处（都在 `src/a3d_nav/a3d_nav/`）

| 改动 | 位置 | 说明 |
|---|---|---|
| **0.2 Hz 修正** | `source_v15.py` `_update_enu` | `gnss_update_hz: 1.0 → 0.2`，每 5 s 修一次 |
| **5 s 均值** | `enu_kf.windowed_gnss()`（新，纯函数）| 取最近 `gnss_window_s=5` 秒内所有 fix 求均值，`sigma_eff = sigma/√N` |
| **延迟观测对齐** | `EnuEkf.update_gnss(ref_e, ref_n)` | 均值代表的是 2.5 s 前的位置；新息对着**那一刻的预测**算，否则车一动就把"该走的路"积成偏差 |
| **过程噪声回正** | `EnuEkfParams` | `0.05 m + 5% 行程`（原 0.02 + 1%）：和履带增量的实测误差同量级 |
| **被拒自愈** | `inflate_position()` + 重锚 | 每拒一次把位置方差 ×4；连拒 3 次（=15 s）以最新 fix 重锚，不再永久锁死 |

另外把尺度做成**可选状态**（`ekf_scale_enabled`，默认**关**），见 13.4。

### 13.3 离线验证（`tools/a3de_selftest/eval_enu_kf.py`）

同一段 bag、同一份 `/a3d/body_odom` 增量，只换滤波器参数；误差 = 每秒位置
对最近 GNSS fix（ENU）的偏差：

| bag | 旧（1 Hz 中值）| **新（0.2 Hz/5 s 均值）** | 新+尺度状态 | 纯航位推算 |
|---|---:|---:|---:|---:|
| `162605`（173 s）| 2.16 m | **2.05 m** | 1.72 m | 13.17 m |
| `161822`（129 s）| 6.53 m（94/109 被拒）| **1.28 m**（0 被拒）| 1.28 m | 8.12 m |
| `162113`（97 s）| 1.38 m | **1.48 m** | 1.41 m | 8.05 m |

结论：**最坏的一段从 6.53 m 降到 1.28 m**，其余两段在 GNSS 自身噪声（≈1 m）
范围内打平；p95/max 也都下降（162605：5.23 → 4.56 m）。
162113 略差 0.1 m，是因为它本来就没出现拒收，而 5 s 均值多带了 2.5 s 滞后。

复跑：`python3 tools/a3de_selftest/eval_enu_kf.py bags/<新bag>/bag [--csv out.csv]`

### 13.4 关于"尺度"：先量出来，再在源头修

把尺度做成状态后（`ekf_scale_enabled: true`）估出来的
**履带里程计尺度 = 0.81 / 0.95 / 0.88**（三段分别，±0.05），
也就是草地上**里程计多算了 5–19%**（打滑：轮子转、车没走那么远）；
台架上硬地面是 0.98。这就解释了为什么"看起来尺度不对"。

但**默认没有打开**这个状态，因为它只作用在 ENU 位姿的推演上，
点云仍按 odom 系刚体变换 → 地图和位姿会不一致（地图显得比实际大）。
正确的修法是在**源头**把增量标定对：

```yaml
# a3d_odom（run_a3de.sh 传参或 overlay）
wheel_dist_scale: 0.88        # = 实测尺度，硬地面先按 0.98
```

这样地图、位姿、A3D 的 `dist` 三者同时变准。`ekf_scale_enabled: true`
只在"想在线量一下当前滑移多少"时当诊断用。

### 13.5 新增参数（overlay 已写死成车上值）

```yaml
gnss_update_hz: 0.2
gnss_window_s: 5.0
gnss_agg: mean              # mean | median
gnss_min_fixes: 3
gnss_max_age: 2.0
gnss_inflate_on_reject: 4.0
gnss_reanchor_streak: 3
ekf_scale_enabled: false
ekf_sigma_trans: 0.05
ekf_sigma_trans_rel: 0.05
ekf_sigma_yaw_deg: 0.05
ekf_sigma_scale: 0.004
```

`/a3d/status` 新增 `gnss_d2`、`gnss_window_n`、`odom_scale`、`odom_scale_sigma`，
bag 里直接能看出"这一轮修了几次、有没有被拒、尺度估到多少"。

### 13.6 上车后怎么确认它真的在修

```bash
grep -E "V15 GNSS (修正|rejected|连续被拒)" .a3d_run/a3d.log | tail -20
# 正常：每 5 s 一条 "V15 GNSS 修正 #N: E=.. N=.. (5 fix, 5s 均值) sigma=.. d2=.."
# 异常：连续 rejected → 看是否 scale 飘了 / initial_psi 错 / GNSS 跳变
```

不上车的验证（用带 GNSS 的真实 bag 离线跑整条 ENU 腿）：

```bash
tools/a3de_selftest/run_enu_smoke.sh ~/work_space_A3DE/bags/a3d_20261209_161822 65
```

实测（2026-12-09 夜，`161822` 跑 65 s）：

| 指标 | 结果 |
|---|---|
| ENU 初始化 | ✔（3 个 fix 后，约 3 s）|
| GNSS 修正 | **12 次 / 65 s ≈ 0.2 Hz** |
| 被拒 | **0 次**（旧配置在同一段上 109 次修正只接受 15 次）|
| d2 中位 / 最大 | 8.3 / 12.8（门限 13.8）|
| 位置 σ | 0.38–0.60 m |

> 踩坑记录：回放时**必须把 `/tf_static` 一起放**。`SourceV15.on_cloud` 要查
> `base_link <- livox_frame`，查不到就直接 `return`，整帧点云被丢掉 ——
> 表现就是"ENU 永远不初始化、GNSS 一次都没修正"，第一次跑就中招了。

## 14. GNSS 改成增量（位移）观测 + 5 s 一格（2026-12-10）

第 13 节把 GNSS 修正压到 0.2 Hz + 5 s 均值，解决的是"GNSS 根本进不来"。
但那是**绝对位置**观测，它的误差结构和"长程导航"要的东西不匹配。这一节把它
换成**位移（增量）观测**，并把实测结果摊开——包括一个和预期相反的发现。

### 14.1 为什么：绝对观测吃的是 GNSS 的**共模偏置**，不是白噪声

拿 12-09 四段户外 bag 量了一下 `/gnss/fix` 的误差结构（1 Hz、`sigma` 报 0.70 m）：

| 量 | 实测 | 含义 |
|---|---|---|
| 相邻两点位移的中位值 | **0.037 m / 1 s** | 接收机输出已经很平滑，白噪声只有 cm 级 |
| 静止 20–55 s 内均值漂移 | **0.16 / 0.23 / 0.37 / 0.49 m**（坏的时候 1.07 / 2.11 / 3.86 / 10.75 m）| 这是**偏置**：几十秒内基本不变，绝对观测把它整块搬进位姿 |

也就是说：GNSS 的"噪声"里 **95% 是慢变偏置**。绝对位置观测每次修正都把当前
那一刻的偏置当成真值，于是位姿跟着偏置走——这正是"位姿乱飘"的来源。
而两个窗口均值**相减**时偏置相消，剩下的才是可用的相对信息（实测 20 s 位移
残差 0.1–0.5 m）。

### 14.2 增量观测怎么做（`enu_kf.EnuEkf.update_gnss_delta`）

```
锚点  A = (t_a, g_a, x_a)      g_a = 锚点窗口的 GNSS 均值, x_a = 那一刻的位置估计
每格  z = g_k − g_a                       GNSS 位移
      p = pred(t_ck) − x_a                里程计预测位移
      y = z − p                           新息 = 里程计这 20 s 偏了多少
      R = 2σ²I  (σ = gnss_delta_sigma)    两个窗口各一份随机噪声
      位置更新（H 只作用在 E,N 上）→ 通过后锚点**前移**到本格
```

* 共模偏置在 `z` 里已经相消，**绝对值根本没进状态**——位姿不会跟着 GNSS 的
  绝对解跳；
* 反过来绝对位置的**常数偏置观测不到**，所以它不进状态，只在
  `pos_abs_var` 里单独记账，`pos_sigma_abs` 如实把它算进去（否则报 0.3 m 是骗人）；
* `gnss_abs_gain>0` 时把绝对残差按比例渗进位置（一阶互补，默认 0.05 ≈
  时间常数 400 s），用来慢慢消掉锚点继承的常数偏置、并在 GNSS 绝对解真的
  跳变（换场地/被搬动）时把位姿拉回来。**0 = 纯增量**。
* 无信息挪动状态时用 `shift_position()`：往 `P` 里补回 `d dᵀ`，否则下一次
  卡方门会因为过度自信误拒。

状态机（`source_v15._gnss_delta_update`）：通过 → 锚点前移；被拒 → 放大位置
方差 ×4，连拒 3 次 → 以最新 fix 重锚**并重置锚点**（否则下一格会把这次跳变
当成"里程计漂了"瞬间修回去）。

### 14.3 配套必须做的一件事：帧旋转自动标定

`initial_psi` 是"开机那一刻车头朝哪个方位"，Mid-360 没有姿态输出 ⇒ 只能手标
（13.5 里写着"必须现场标定"）。**增量观测对帧旋转极其敏感**：走 10 m，10° 的
错就是 1.7 m 的假位移，会被整块吃进位置；绝对观测则被 5 s 一次的钉死掩盖了。
实测四段 bag 的真值是 **+167° / +105° / +89° / −105°**，而配置里是 0.0——
照原样跑增量模式是**不工作的**。

所以新增 `gnss_psi_auto: true`（默认开）：用头几段"够长够直"的位移对反解
`psi = atan2(d_gnss) − atan2(d_odom)`（`enu_kf.estimate_frame_psi`，纯函数），
取中值后写回 `psi` 并**重锚位置**（之前的 E,N 是用错旋转积出来的）。

判据：基线 ≥ `gnss_psi_auto_min_dist`(2 m)、期间转过 ≤ 20°、GNSS 位移 ≥1 m
且 ≥0.4×里程计位移；攒够 `gnss_psi_auto_min_samples`(3) 个样本取中值。
120 s 内攒不到就放弃并打警告（回落到手标值），不会把流程卡死。

标定失败（`gnss_psi_auto_timeout` 内攒不够样本）时会**自动退回绝对观测**
（`gnss_obs_mode: delta → abs`，日志里有大字警告）：帧旋转不可信时增量观测会
把"旋转误差"当"位移误差"整块吃进去，比绝对观测更脆——宁可吃 GNSS 的偏置，
也不要拿错的旋转去改位姿。`/a3d/status` 的 `gnss_mode` 能直接看出当前是哪种。

> ⚠️ 标定完成的那一刻，ENU 系会整体转过一个角度（点云、位姿一起转）。所以
> **目标要在标定完成后再下发**，否则目标在世界里的位置会跟着转。
> 这四段 bag 太"静"（173 s 里净位移只有 10 m，大半时间原地打滑），自动标定
> 在它们上面触发不了，只验证了函数本身（单测）；真跑要在 ≥5 m 的直线上。

### 14.4 离线实测（`tools/a3de_selftest/eval_enu_kf.py`）

同一段 bag、同一份 `/a3d/body_odom` 增量、同一个 `initial_psi`（由 20 s 位移
对自动标定，等价于现场手标），只换滤波器配置：

* **绝对 RMS**：每秒位置对最近 GNSS fix 的偏差（和第 13 节口径一致）；
* **段增量 RMS**：固定 20 s 网格上 |滤波器位移 − GNSS 窗口均值位移|（长程真正
  在乎的量）；
* **跳变**：每次修正让位姿瞬移多少（max / 中位）。

| 配置 | 162605 绝对/段/跳变 | 161822 | 173157 | 172457 |
|---|---:|---:|---:|---:|
| abs 1 Hz 中值（旧）| 1.54 / – / 0.24 | 0.73 / 0.76 / 0.16 | 0.87 / – / 0.17 | 1.12 / 1.22 / 0.23 |
| abs 0.2 Hz（13.x 那版，Q 0.05+5%）| 1.23 / 2.27 / 1.32 | 0.77 / 0.81 / 0.63 | 0.86 / – / 0.64 | 1.02 / 1.04 / 0.88 |
| **abs 0.2 Hz + Q 0.10+20%** | **0.95** / 1.72 / 1.62 | **0.57** / 0.68 / 0.78 | **0.64** / – / 0.76 | **0.84** / 0.86 / 1.22 |
| **delta 0.05 Hz（本次要求）** | 1.40 / 2.42 / 3.75 | 0.95 / 1.09 / 2.19 | 1.04 / – / 2.20 | 1.45 / 1.74 / 1.93 |
| delta 0.1 Hz | 1.18 / 2.23 / 3.02 | 0.79 / 0.80 / 1.38 | 0.84 / – / 1.65 | 0.92 / 0.84 / 1.79 |
| **delta 0.2 Hz** | 1.06 / 1.56 / 1.45 | 0.77 / **0.58** / 0.80 | 0.76 / – / 0.82 | **0.80** / **0.71** / 1.45 |
| 仅航位推算（下界）| 6.63 / 3.65 / – | 4.51 / 1.77 / – | 3.56 / – / – | 2.07 / 1.69 / – |

**结论（和"GNSS 噪声是最大制约"相反）**：

1. 真正卡住位姿的**不是 GNSS 噪声，是履带打滑**：这四段的 `/a3d/body_odom`
   20 s 内能漂 **1–2 m**（162605：odom 说走了 1.8 m，GNSS 说 0.53 m，差 3 倍；
   整段 odom 路径 26 m 对 GNSS 12 m）。1 Hz 抖动只有 4 cm 的 GNSS 在这个
   量级面前根本不是瓶颈。
2. 因此**修正间隔越长越吃亏**：0.05 Hz 意味着有 20 s 完全靠那个会漂 1–2 m 的
   里程计，下一次修正只能把位姿**一次挪 1.5–2 m**（跳变 3.75 m max/1.52 m 中位，
   是 5 s 一格的 3 倍）。增量观测本身没问题，问题是 20 s 太稀。
3. `abs 0.2 Hz + Q 0.10+20%` 绝对误差最好（0.57–0.95 m）——注意它的提升**只来自
   过程噪声回正**（滤波器别再假装里程计每帧只错 5 cm），不是来自改观测形态。
4. **`delta 0.2 Hz` 是选定方案**：绝对 RMS 0.76–1.06 m（和 3 打平），但
   **段增量误差全场最小**（0.58–1.56 m）且不吃绝对偏置 —— 长程导航要的正是
   "轨迹跟着 GNSS 位移走、不跟绝对解的噪声跳"。所以默认值取
   `gnss_obs_mode: delta` + `gnss_update_hz: 0.2`：**抗偏置靠"位移"这个形态，
   抗漂靠"间隔短"**。想要 0.05 Hz 就改这一行，并接受位姿每格挪 1.5–2 m。

### 14.5 参数与观测（overlay 已写死成车上值）

```yaml
gnss_obs_mode: delta        # delta | abs（abs = 13.x 那套绝对观测）
gnss_update_hz: 0.2         # 每 5 s 一格（窗口 5 s，100% 占空比）
gnss_delta_sigma: 0.30      # [m] 一个窗口均值的随机噪声，R = 2σ²
gnss_abs_gain: 0.05         # 绝对残差渗入比例；0 = 纯增量
gnss_psi_auto: true         # 自动标定 odom→ENU 帧旋转
gnss_psi_auto_min_dist: 2.0
gnss_psi_auto_min_gnss: 1.0
gnss_psi_auto_min_ratio: 0.4
gnss_psi_auto_min_samples: 3
gnss_psi_auto_max_turn_deg: 30.0
gnss_psi_auto_timeout: 120.0
ekf_sigma_trans: 0.10       # 0.05 → 0.10：按打滑实测回正
ekf_sigma_trans_rel: 0.20   # 0.05 → 0.20
```

`/a3d/status` 新增：`gnss_mode`、`gnss_delta_sigma`、`gnss_abs_gain`、
`gnss_abs_resid`（绝对残差，纯诊断）、`gnss_anchor_age`（锚点多久没前移）、
`gnss_pos_sigma_abs`（含共模偏置的绝对 σ）。`gnss_pos_sigma` 仍是**相对** σ。

日志（`grep V15 GNSS .a3d_run/a3d.log`）：

```
V15 GNSS 增量修正 #3: 位移 Δ=(+0.22,+0.53)m / 19s，里程计预测 Δ=(+0.99,+1.77)m，
    残差 1.46m (d2=2.6, 5 fix) → 位姿挪 114cm，相对 σ=0.38m 绝对 σ=0.61m
V15 GNSS 增量：自动标定 odom→ENU 帧旋转 psi=+167.0°（3 个样本，原 initial_psi=+0.0°）→ 位置重锚到 E=…
V15 GNSS 增量：等 ≥2m 直线位移来标定 …（标定未完成时每 20 s 一条）
```

### 14.6 已知边界（上车前必须知道）

1. **`initial_psi` 必须对**（或等 `gnss_psi_auto` 标定完成）。帧旋转错 30° 时
   增量观测会把"旋转误差"当"位移误差"整块吃进位姿，比绝对观测**更脆**。
2. **纯增量模式永远追不回绝对跳变**：GNSS 绝对解整体平移（换场地、天线被搬、
   接收机重启）时增量观测看不出任何异常，位姿就停在旧位置。这就是
   `gnss_abs_gain` 默认给 0.05 而不是 0 的原因；真要纯增量就把它设 0，并接受
   必须重启定位。
3. **绝对 RMS 这个指标对增量模式不公平**：它的参考是 GNSS 绝对解本身，而增量
   模式刻意不听绝对解。`172649`（那次 GNSS 自己跳了 20 m）里 delta 的绝对 RMS
   17.7 m 不代表位姿错了——那一段应当只看"位姿有没有跟着 GNSS 一起跳"。
4. 尺度的正确修法仍在源头：`a3d_odom` 的 `wheel_dist_scale`（13.4）。增量观测
   只能每格把尺度误差**截断**，截不断的格内游走还在。
   **2026-12-10 已把它设成 0.88**（`tools/run_a3de.sh`），这是唯一能同时修
   地图、位姿、A3D 的 `dist` 三者的地方。标定法：直线 15–20 m，
   `wheel_dist_scale = GNSS 位移 / 编码器位移`；改完重跑同一段，
   `/a3d/status` 的 `gnss_abs_resid` 与 5 s 残差应当明显变小。
   若跑的是台架硬地，用 0.98。

## 15. 坐标系联调 + 启动朝向协议（2026-12-10）

这一节回答三件事：**GNSS(ENU)、里程计/IMU、目标**三套坐标到底怎么串起来；
启动时怎么一次把"惯性系"摆正；直行标定改了帧旋转之后，**已经下发的目标**怎么办。

### 15.1 三条链，两套坐标系

```
       车体 base_link                里程计 odom                     GNSS ENU
  +x 前 · +y 左 · yaw 逆时针     a3d_odom：yaw 从 0 起算，        x = 东 · y = 北
                                +x = **开机那一瞬的车头**        （原点 = 启动后第一个 fix）
                │                        │                              │
   陀螺 ∫gyro_z ┘   yaw 相对、从 0 起 ────┤                              │
                                           └── R(psi) ──▶ 位置进 ENU ────┘
                                                 psi = odom→ENU 的**帧旋转**
                                                 yaw_enu = yaw + psi   ← A3D 算方位用这个
```

* `a3d_odom` 的 yaw **只来自陀螺积分**（Mid-360 的四元数是常数 identity，
  `use_imu_orientation=false`），所以它是**相对**角，零点在开机那一刻。
* EKF 的预测用的是同一时间窗的**车体增量** `(dx,dy,dpsi)`，用 `psi` 旋进 ENU
  （`enu_kf.EnuEkf.predict`）；`psi` 唯一的作用就是回答"开机时车头朝哪"。
* 目标 `goal_x/goal_y` 是 **ENU 坐标**，A3D 的转向量是
  `bearing = atan2(ΔN,ΔE) − yaw_enu`。

**符号全对一遍**（不用 ROS，纯数值自检）：`tools/a3de_selftest/audit_frame_chain.py`

```
车体前进 10 m → odom=(10.00, 0.00) → ENU=(0.00, 10.00)   ← 协议 psi=+90° 下就是正北 ✓
直行位移反解 psi：odom(5,0) vs GNSS(0,5) → +90.0° ✓
摆位偏 4°(朝东) → 反解 86.0°（= 协议 − 4°）✓
EKF 预测 + 增量观测自洽（残差 0，d2=0）✓
目标方位在帧旋转修正前后不变（重新配准后 0.00°；不配准则偏 5°= 20 m 上 1.74 m）✓
```

### 15.2 启动朝向协议：**每次启动车头朝正北**

没有磁力计就没有绝对航向，"惯性系"的零点是任意的。所以定一条约定：

> **开机时车头对准正北** ⇒ odom 的 +x 指向北 ⇒ `psi = +90°`
> （ENU 的 x 是东、y 是北，所以里程计系要绕 +90° 才对得上）。

落实方式：`initial_psi: 1.5707963`（= π/2），`startup_heading_deg: 90.0`
只用于报告偏差。这样**开机瞬间的 ENU 就基本是真东北**，PC 用经纬度换算出来的
米制目标（`/goto?x=&y=`，原点 = 第一个 fix）从第一秒起就落在对的地方，
不必等标定。

不按协议摆车会怎样：启动瞬间整个 ENU 系歪掉（偏多少日志里就报多少），
A3D 的方位也一起歪 —— 直行标定能修，但修之前下发的目标要重新配准（见 15.3）。
节点启动时会打一行自我说明：

```
V15 启动朝向：按协议车头朝正北，initial_psi=+90.0°（ENU 的 x=东、y=北）
V15 ENU initialised: E=0.05 N=0.07 psi=+90.0deg（启动协议：车头朝正北 ⇒ +90°）…
```
若 `initial_psi` 与协议差 >5° 则改为 WARNING，直接指出"启动瞬间的 ENU 是歪的"。

### 15.3 直行标定完成后：**目标重新配准**

`gnss_psi_auto` 用直线位移把 `psi` 从协议值修正到实测值（顺带报"摆位误差"）。
要紧的是 `psi` 一变，**ENU 系是绕"车当前位置"转的**（`transform_map_pose` 里
的平移量由当前位姿反算），于是手里那个 ENU 坐标的目标会跟着转走。

所以标定完成后立刻做一次重新配准（`enu_kf.rotate_goal_xy`）：

```
p_enu(psi) = R(psi)·(p_odom − o) + E      （o = 车当前 odom 位姿，E = 车当前 ENU 位置）
psi → psi + Δ 时，目标必须变成：  g' = R(Δ)·(g − E) + E
```

即**绕车当前位置把目标转回 Δ**，世界里的位置不动；然后把 `/goal_pose` 重发一次
让适配层/PC 的回显同步。实测日志（`162605`，故意把标定门槛放宽到 1 个样本）：

```
V15 GNSS 增量：自动标定 odom→ENU 帧旋转 psi=-173.1°（1 个样本，原 initial_psi=+90.0°）
    → 位置重锚到 E=+0.22 N=+0.59；相对启动协议（车头朝正北 = +90°）偏 +96.9°（摆位误差）
V15 目标重新配准：帧旋转 Δ=+96.9° → 目标 (+15.00,+5.00) → (-5.93,+14.74) m
    （绕车当前位置转，世界位置不变；ENU 里挪了 23.09 m）
[a3d_node]: new goal (-5.93, 14.74)        ← /goal_pose 重发成功（订阅端收到了）
```

> 不配准的代价：方位直接偏 Δ。20 m 的目标、Δ=5° 就是 **1.74 m** 的系统性横偏，
> 而且因为它一直存在，A3D 会"斜着走过去" —— 这正是之前"目标方位系统性偏"
> 那个老问题的另一半。

PC 那边不用改：它记的目标是**经纬度**（`GOAL=[lat,lon]`），与帧旋转无关；
板上重配准改了米制坐标，但世界位置没变，所以地图上的黄圈还是在原处。

### 15.4 操作顺序（写进《启动与PC连接手册》）

1. **把车摆成车头朝正北**（用手机指南针/影子都行，±5° 足够），上电启动；
2. 等 `V15 ENU initialised`（此时 ENU 已经基本是真的东北）；
3. 直行 **3–5 m 直线**（别原地转）→ 日志出现 `自动标定 odom→ENU 帧旋转 psi=…`
   与 `相对启动协议偏 ±X°`；有目标在的话同时会看到 `目标重新配准`；
4. 之后再用「🎯 手动指定导航点」给目标 —— 此时 ENU、里程计、目标三者已经对齐。

> 为什么直行要 3–5 m：`gnss_psi_auto` 要攒到 `min_dist=2 m`、期间不转过 20°、
> 且 GNSS 位移 ≥1 m（防止纯打滑），攒 3 个样本取中值。走得太短/一直在转弯
> 就攒不到，120 s 后回落到协议值并打警告。

---

## 16. 「清空地图」按钮故障：rclpy 吞 SIGTERM → 僵尸页面（2026-12-10 台架）

现场症状非常具有误导性：**页面上其他功能全正常**（状态刷新、急停、启停、录制），
只有「🗑 清空地图」失败，`/goto` 也失败，两条都回

```json
{"ok": false, "reason": "exception",
 "error": "cannot use Destroyable because destruction was requested"}
```

### 16.1 根因（两件事叠在一起）

1. **`rclpy.init()` 默认接管 SIGINT/SIGTERM**（`SignalHandlerOptions.ALL`）。
   `pkill web_ui.py`（run_a3de.sh 的 `--stop` / Ctrl-C 的 trap）只把 ROS 上下文
   `rcl_shutdown` 掉、**进程不退**：
   * HTTP `serve_forever` 在另一个线程 → 页面照常；
   * 「启动 / 停止 / 录制」是纯子进程 + 闩锁文件 → 照常；
   * 进程内所有 `create_client` / `create_publisher` 全部失效 →
     「清空地图」「前往目标」永远报上面那句。
   `lidar_watch` 的 `finally` 还顺手 `destroy_node() + rclpy.shutdown()`，
   等于把这一份上下文彻底判死（图传、目标、清图共用它）。
2. 这个僵尸进程**还占着 8080**。下一轮 `run_a3de.sh` 起的 web_ui 绑端口失败
   （`OSError: [Errno 98] Address already in use`）直接退出，PC 连的还是僵尸。

台架取证：`kill -TERM <web_ui pid>` 后进程仍在、端口仍在听；
`curl -X POST /map/clear` → 503 + 上面那句。

### 16.2 五处修改

| 文件 | 改动 |
|---|---|
| `tools/web_ui.py` | `rclpy.init(signal_handler_options=NO)`；自己装 SIGTERM/SIGINT → 干净退出（实测退出码 0）；`lidar_watch` 退出时**不再** destroy 共用上下文，只标记 `ROS.ok=False`；`clear_map` / `publish_goal` 在节点死掉时自动走 CLI 兜底；端口被占明确报错退出（码 3，`--force` 可抢占）；新增 `GET /diag` |
| `tools/a3d_ros_cli.py`（新） | 独立进程的 ROS 动作器：`service <名字> <类型>` / `goal X Y` / `topics`，输出一行 JSON。**不共享**已经死掉的上下文，慢 2–4 s 但一定走得通 |
| `src/a3d_board_io/.../pc_telemetry.py` | 复位**如实回报**：`hit` 计数，一条都没命中回 `no_match`（503）而不是谎报 `ok` |
| `tools/run_a3de.sh` | `stop_all` 对 web_ui 补 `SIGKILL`；PC 步骤先看 8080 是否被占、用 `--force` 抢占、起完检查端口是否真在听、并检查 `a3d_ros_cli.py` 是否就位 |
| `src/a3d_nav/.../{a3d_e_node,odom,a3d_node}.py` | `rclpy.shutdown()` → `try_shutdown()`，并把 `ExternalShutdownException` 一并吞掉 —— 复位/`--stop` 是正常操作，不该在日志里留一屏 traceback + `[ros2run]: Process exited with failure 1` |

### 16.3 台架验证（同日实测）

```
POST /map/clear                    → 200 {"ok":true,"hit":2,"via":"client"}   0.97 s
  复位前 pid 20851/20888 → 复位后 21115/…（watchdog 3 s 拉起）
  a3d.log: [watchdog 16:09:37] 进程退出（code 0），3 s 后重启
           V15 启动朝向：按协议车头朝正北，initial_psi=+90.0°
           A3D-E enabled=True …                        ← 零 traceback
第二次点（幂等）                    → 200 ok，hit=2
a3d_ros_cli.py service /a3d/clear_map → 1.5 s 调通（模拟节点已死）
PC 页面 → 板端（a3d_pc_win.py）      → 0.96 s，nav_cleared=true
遥测缺失时                          → 503 service_unavailable（2 s，人话提示）
kill -TERM web_ui                   → "收到信号 15 → 退出"，端口释放
端口被占时再起一个 web_ui            → 退出码 3 + 点名占用者
```

回归测试：`tools/a3de_selftest/test_clear_map_bench.py`（11 项，其中 4 项会起
真的 web_ui 子进程 / 真的假服务，没 source ROS 时自动 SKIP 而不是假绿）。

---

## 17. 传感器冗余与融合的最小改动（2026-12-17）

> 前提：传感器精度不高（履带滑移、GNSS 共模偏置、1 Hz），所以用**冗余 + 融合**
> 而不是换传感器；只做「GNSS 离群拒收 + 平滑」「履带 raw delta 由 IMU 短窗积分
> 校验」，其余不动（系统本身已稳定运行）。

### 17.1 改了什么（4 个代码文件 + 1 个配置 + 3 个测试文件）

| 文件 | 改动 |
| --- | --- |
| `enu_kf.py` | 新增 `GnssFixFilter`（纯 Python）：**单条 fix 级**跳变拒收 + EMA 平滑 + 连拒上限重设基准 |
| `source_v15.py` | `on_gnss` 过 `GnssFixFilter`；新增 `_slew_to/_slew_tick` 把「重锚」按 `gnss_slew_mps` 摊到后续帧（不再单帧跳 3.5 m）；`on_cloud` 的回退分支**保留 `yaw_corr`**（以前 `|stamp−yaw_est.stamp|≥0.5` 时会丢掉它，航向两簇来回跳 36–112°，EKF 拒收 163 次） |
| `odom_math.py` | 新增 `gyro_yaw_integral`（梯形法短窗积分）、`validate_track_delta`（履带 dyaw vs 陀螺短窗 → `yaw_slip`） |
| `odom.py` | `a3d_odom` 维护 0.3 s 陀螺历史；`on_wheel` 先校验再积分：**打滑那一条 d 不入里程**；`header.stamp` 滞后 >0.25 s 的 IMU 视为过期 → 本次不校验 |
| `a3d_board_io/config/a3d_robot_overlay.yaml` | **`use_odom_twist: true → false`**（原来积分的是 `twist.linear.x`=**指令速度**，编码器实测位移只写在 pose 里没人读）；新增 `gnss_step_max/rate/max_streak/smooth_alpha/slew_mps` |
| `test_enu_kf.py` / `test_odom.py` / `test_source_v15.py` | +14 项（门控、平滑、重设基准、短窗积分、打滑判据、限速摊开） |

### 17.2 参数（overlay 已写死成车上值）

```yaml
use_odom_twist: false      # 位姿/图走 a3d_odom 的编码器位置（已过 IMU 校验）
gnss_step_max: 2.0         # [m] 单条 fix 距上一条已接受 fix 超这个 → 丢弃
gnss_step_rate: 1.0        # [m/s] 间隔拉长时按 max(step_max, rate*dt) 放宽
gnss_step_max_streak: 30   # 连拒这么多条 → 以最新 fix 重设基准（换场地/被搬动）
gnss_smooth_alpha: 0.5     # fix 级 EMA（1.0 = 不平滑）
gnss_slew_mps: 2.0         # [m/s] 重锚/重标定后的位置修正限速（0 = 一帧跳完）
```
`a3d_odom` 侧（`odom.py` 默认值即开，`run_a3de.sh` 无需改）：
`slip_check=true, slip_gyro_window=0.3, slip_gyro_ratio=0.4, slip_yaw_eps=0.01,
slip_max_lag=0.25`。

### 17.3 离线复算（两段 12-10 bag，`/tmp/a3d_an/validate_changes.py`）

| 项 | 结果 |
| --- | --- |
| GNSS 门控 | 两袋原始 fix **0 条被拒**（本来就平滑，中位相邻 0.02–0.04 m）；注入 +20 m 跳变 → **拒绝** ✅ |
| 履带 IMU 校验（bag1，IMU 干净 200 Hz） | 拒 **82/2254 条**（3.6%），Σ\|d\| 0.36 m / 17.42 m（2.1%）；正常行驶 `\|gyro\|/\|dyaw_enc\|` 中位 0.73（不误杀） |
| 履带 IMU 校验（bag2，IMU header 滞后 1.27 s） | 按 `slip_max_lag` **全部跳过**（0 拒收）——宁可漏，不拿过期 IMU 误判 |
| 位置修正限速 | 3.53 m 修正按 2 m/s 摊开 = **18 帧 ≈ 1.8 s**（旧行为 1 帧）、单帧 ≤0.2 m |
| 单元测试 | `165 passed`（原 151 + 新增 14）；已 `rsync` 到 `host_stack/src`（symlink-install，免编译） |

### 17.4 已知边界（必须说清，别当成已修）

1. **陀螺只能校验"转没转"**：原地打滑（履带差速报转角、陀螺说没转）能抓；
   **直行时的 3× 滑移**（履带转、车不走）IMU 看不出来 —— 它只能靠 GNSS 的
   位移（`gnss_obs_mode: delta`，0.2 Hz）去截断，而**图在 odom 系、修的是
   位姿**：图被滑移拉长这一条本次**没有**动（要改图就得把图搬进 ENU，改动
   面大，先不动）。
2. `use_odom_twist: false` 之后 `wheel_dist_scale` 才真正生效（当前 `run_a3de.sh`
   里是 0.88，实测草地有效位移只有 0.33–0.39，需要按 15–20 m 直线重标）。
3. `yaw_corr` 仍是"静态窗估 bias 后一直积分"（上限 `max_bias=0.5 rad/s` 很宽）：
   本次只修了"回退分支丢 yaw_corr"这个跳变源，长时间 bias 误估仍会慢漂。
4. CPU 饱和（`proc≈65 ms` / 周期 62.5 ms、bag2 IMU 掉到 31.6 Hz）本次没动。

### 17.5 上车后看这几个字

```bash
tail -f .a3d_run/odom.log      # 出现「履带打滑拒收（yaw_slip）：…不入里程」= 校验在干活
grep -E "GNSS 跳变拒收|重设基准|自动标定|增量修正" .a3d_run/a3d.log
#   跳变拒收成片 → 换场地/天线被挡；自动标定那一下**不应再**是单帧 3.5 m 跳变
```
`/odom/status` 的 `odom.slip_rejects` / `odom.imu_lag`、`/a3d/status` 的
`gnss_jumps` 可直接看。

### 17.6 关掉 `gnss_psi_auto`（2026-12-17，现场约定人工对正北）

现场没有 RTK，**每次启动前人工把车头对齐正北**（就是 §15.2 的启动朝向协议：
`initial_psi=+90°`），所以自动标定不再需要，反而有害：

| | `gnss_psi_auto: true`（旧） | `false`（现在） |
| --- | --- | --- |
| 首个 GNSS 修正 | 要等 `_try_psi_auto` 攒够样本（**长达 120 s**）；攒不够还回落 `abs` 观测 | **第 1 个窗口（约 5 s）就开始**（0.2 Hz delta 直接跑） |
| 样本条件 | 还要「GNSS 位移 ≥ `min_ratio=0.4` × 里程计位移」 | 不适用 |
| 实测问题 | 12-10 两段 bag 有效位移只有里程计的 **0.33–0.39**（履带滑移）→ 比例门卡死，bag1 **永远攒不到样本**，`psi` 停在旧默认值 0° | 不再有 |
| psi 取值 | 标定完 `set_psi(...)` + 位置重锚（现在限速）+ 目标重新配准 | **就是协议值 +90°**（摆车偏多少 ENU 就歪多少） |

overlay 改动只有一行：`gnss_psi_auto: true → false`（注释里写了为什么和怎么恢复）。
代码没动（`psi_auto_done = not psi_auto` 原本就支持这个开关）。

> ⚠ 既然关了自动标定，**摆车精度 = ENU 精度**：偏 5° → 20 m 目标横偏 1.7 m。
> 要恢复自动标定：`gnss_psi_auto: true` 并把 `gnss_psi_auto_min_ratio` 降到 **0.25**。
> 看日志确认：`grep -E "V15 启动朝向|自动标定|增量修正" .a3d_run/a3d.log`
> —— 现在应看到「按协议车头朝正北，initial_psi=+90.0°」后**直接**出现
> 「V15 GNSS 增量修正 #1 …」，而不是先等标定。

### 17.7 PC 侧 GNSS 跳变门控（2026-12-17）

**现场问题**：机器人已到达后，GNSS 出现明显误差的跳变时，**PC 导航图上的轨迹也跟着跳**
（没有拒绝）。原因：板端 12-17 加的 `GnssFixFilter` 只挡**它自己吃进 EKF 的那条**；
PC 导航图的轨迹是 `livox_bridge_tx` 直接把 `/gnss/fix` 转成面板的 `gnss_fix` 画的
（`a3d_pc_win.py: update_panel`），这条路上没有任何门控。

**改法（只动 PC 脚本 `a3d_pc_win.py`，两处副本都改了）**：

| 位置 | 改动 |
| --- | --- |
| 模块级 | 新增 `GNSS_STEP_MAX=2.0 m` / `GNSS_STEP_RATE=1.0 m/s` 与纯函数 `gnss_jump_reject(gps, prev, prev_t, now)` —— 口径与板端 `enu_kf.GnssFixFilter` 一致（`step > max(max_step, rate*dt)` → `'jump'`；非数值/越界 → `'bad'`；`prev is None` → 接受） |
| `update_panel()` | GNSS 先过门控：**`'bad'/'jump'` 的 fix 不进 `trail`、不动 `origin`、不改 `gps`**，只累计 `gps_rej` 并（限流 2 s）打印 `[GNSS] 跳变拒收…轨迹不动`；同一条 fix 被面板帧反复推上来只算一次（`gps_seen`） |
| `forward_clear_map()`（复位） | 顺带清 `gps / gps_t / gps_seen`（复位后 GNSS 基准从头来，否则会拿旧基准比新原点后的第一条 fix） |
| 页面 `#ghdop` 行 | 追加 `· 跳变拒收 N`（能直接看出它在干活） |
| 参数 | `--gnss-step-max`（默认 2.0 m）、`--gnss-step-rate`（默认 1.0 m/s） |
| 测试 | `tools/a3de_selftest/test_pc_nav.py`：+3 项（跳变进不了轨迹 / 丢星 60 s 后门限放宽 / 纯函数）并调整了原有用例的经纬度步长（原用例一步 11–18 m 会被新门控拒掉）；`14 passed` |

**到达判定没动**：板端 `dist` 用 EKF（odom 增量 + GNSS 位移修正）位姿算、`state=ARRIVED`
也由它决定；PC 只是显示。GNSS 跳变现在既进不了板端 EKF（`GnssFixFilter`），也进不了
PC 轨迹（本门控），所以「odom 认为到了就是到了」。

**上车/上 PC 的动作**：把更新后的 `a3d_pc_win.py` 拷到 PC（`~/work_space_A3DE/` 与
`A3D-E_navigation/pc/` 两份已同步）。PC 重启脚本即生效，板端无需重启。

### 17.8 导航里关掉 GNSS 位置修正（2026-12-17，bag `a3d_20261217_144814` 实测后）

**现象**：GNSS 每 5 s 的 0.2 Hz 位移修正都在把位姿往回拉，把**正确的履带里程计拖坏**。

**取证（`bags/a3d_20261217_144814`：93 s、14:48:15–14:49:48、37 427 条、507 MB）**

| 量 | 实测 |
| --- | --- |
| 数据完整度 | `/livox/imu` 199.8 Hz、`/livox/lidar` 10.0 Hz、`/a3d/body_odom` 30.0 Hz（录包正常） |
| GNSS 质量 | 93 条 fix，`fix>0` **100%**，**27 颗星**，**hdop 0.6** —— 接收机自报"解很好" |
| 每个 5 s 窗口的位移 | **GNSS 0.04–0.18 m** vs **履带 odom 0.60–0.77 m**（方向一致，**量级差 5–10 倍**） |
| 车停住后（t≈60 s 起） | 履带 odom 0.00–0.05 m，GNSS 仍报 0.08–0.15 m/5 s |
| 总里程 | GNSS 路径 **2.0 m** vs 履带 odom **9.2 m** vs 编码器 Σ\|d\| **10.7 m** |
| 日志 | 这一段里 18 次 `增量修正`：`残差 0.5–0.7 m → 位姿挪 41–60 cm`，**累计往回拉 ≈ 6.3 m** |
| 之后（14:51:17） | `#23 位移 Δ=(-2.94,+0.68)m (d2=11)` 被接受 → **位姿挪 250 cm**；再连拒 3 次 → 重锚 `E=-24.55 N=+1.06`；随后原始 fix 一路漂到 **100–140 m 外**（`GNSS 跳变拒收` 连拒 23 次） |

**结论**：位移观测本身就错（不是噪声，是量级系统性偏小），**降低频率不解决**（每格照拉不误），
所以按约定**导航里不再用 GNSS 修位姿**。

**改动**：

| 位置 | 改动 |
| --- | --- |
| `source_v15.py` | 新增 `gnss_correct` 参数（默认 `True`＝旧行为）：`_update_enu` 的 `due` 判定加 `self.gnss_correct and …`；`false` 时**不调** `_gnss_delta_update/_abs_update`（也就没有 `gnss_abs_gain` 渗入、没有重锚/重设基准）。`frame=='enu'` 时启动打一行 `V15 GNSS 修正：关闭…` |
| `a3d_robot_overlay.yaml` | **`gnss_correct: false`** |
| 测试 | `test_source_v15.py` +2 项（`false` 不走更新、`true` 仍走）；`167 passed` |

**关掉之后 ENU 怎么来**（不变的部分）：ENU 原点仍由 GNSS 前 `gnss_min_fixes` 帧中值给出
（+ `GnssFixFilter` 挡野值），ψ 仍是启动朝向协议 `+90°`；**位姿（E,N,yaw）之后只靠里程计递推**
（`a3d_odom`：编码器 + 陀螺，且过 IMU 短窗校验）。PC 的经纬度↔米换算、导航图照旧。
想恢复 0.2 Hz 修正：`gnss_correct: true`（日志会重新出现 `V15 GNSS 增量修正 #N`）。
