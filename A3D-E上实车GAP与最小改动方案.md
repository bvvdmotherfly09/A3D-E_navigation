# A3D-E 上实车：GAP 梳理与最小改动方案

> 目标：**以最小改动把 `Host_Computer` 分支已验证的 A3D-E 导航算法跑在实车链路
> （`integration-final` 分支 + `~/work_space_A3DE/a3de_host`）上。**
> 基线：`integration-final` @ `95bb7eb` + 本次 B1/B2 修复；参考：`origin/Host_Computer` @ `2c4246a`。
> 核对方式：全部结论都有可复现命令，**一行代码没改之前先做了三个实证**（§1）。

---

## 0. 一页结论

**这不是"合两个分支"，而是"插一个子类"。**

`integration-final` 的作者已经把 A3D-E 的**全部挂载点预先留好了**：
`a3d_node.A3DNode` 里有 `evaluate_planning()` 钩子（docstring 明写 "A3D-E overrides this
in a subclass"）、`_want_escape_scan()`、`_finish_scan()` 里的 `_scan_escape_id`、
`_on_clear_map()` 里的 `esc.exit_all_escapes()`、以及 `_drive()` 给 `motion_command`
传 `vp_distance/vp_bearing`。`a3d_e_node.py` 正是 `A3DNode` 的子类，
只覆写 `evaluate_planning` / `_publish_status` 两个方法。

因此最小改动是：

| 类别 | 文件 | 行数 | 改动性质 |
|---|---|---:|---|
| **新增（逐字节从 Host_Computer 复制）** | `a3d_nav/a3d_e_core.py` | 795 | 原样 |
| | `a3d_nav/a3d_e_node.py` | 307 | 原样 |
| | `scripts/a3d_e_node` | 6 | 原样 |
| | `test/test_a3d_e_core.py` | 281 | 原样（**仿真已验证的单元测试，16 项**）|
| | `config/a3d_e_params.yaml` | 103 | 原样 |
| **新增（实车专用配置）** | `config/a3d_e_real.yaml` | ~40 | 新写（实车覆盖项）|
| **修改** | `CMakeLists.txt` | **+3** | 安装 `scripts/a3d_e_node` + 注册 `test_a3d_e_core` |
| | `run_a3d.sh` | **+10** | 加 `--a3de` 开关：换可执行文件 + 传第二个 params-file + 桥 `startup_spin_deg:=0` |
| | `web_ui.py` | **+1** | ROSBAG 话题表加 `/a3d_e/status` |
| **完全不动** | `a3d_node.py`、`a3d_core.py`、`local_map.py`、`lower_bridge.py`、`a3d_odom.py` | **0** | —— |

**核心算法文件一行都不用改。** 剩下要做的只有"配置与自转所有权"这一类决策（§5）。

---

## 1. 三个实证（改代码之前先证明可行）

### 1.1 A3D-E 的仿真单元测试直接在 integration-final 的内核上通过

把 `a3d_e_core.py` + `test_a3d_e_core.py` 从 `Host_Computer` 原样拷进
integration-final 的包（`/tmp/gapverify`），不改任何其它文件：

```
$ python3 -m pytest test/test_a3d_e_core.py -q
................                                            16 passed in 1.46s
```

⇒ A3D-E 内核只依赖 `a3d_core.{A3DParams, A3DResult, steering_weights}` 与
`A3DParams.{min_points, r_pitch_up_deg, r_pitch_down_deg, r_roll_deg,
steering_mode, lambda_min, lambda_max, sigmoid_k, sigmoid_center_frac}` 与
`A3DResult.{angles, attraction, best_path, candidates, counts, force, goal_bearing,
h, i_goal, lam, pa, ra, theta, v_ratio}` —— **integration-final 全都有**（含 11-29 新增的
`pick_yaw` 等，属纯增量）。

### 1.2 合并后全套测试通过

```
$ python3 -m pytest test/ -q
88 passed in 2.30s        # A3D 基线 72 + A3D-E 16
```

（72 = 原有 53 + 本次 B1/B2 回归 19）

### 1.3 `a3d_e_node` 依赖的父类成员全部存在

| `a3d_e_node` 用到的 | integration-final 是否具备 |
|---|---|
| `self.params` / `self.pose` / `self.goal_x` / `self.goal_y` | ✔（`A3DNode.__init__`）|
| `self.map`（`.surface()` `.height_at()`）| ✔ |
| `self.scan`（`.params.enabled` `.params.before_escape`）| ✔ |
| `self._scan_escape_id` | ✔ |
| `evaluate_planning(points, bearing)` 钩子 | ✔（`a3d_node.py:681`）|
| `_publish_status(result, dist, yaw)` | ✔ |
| `getattr(self, 'escape', None)` 兜底 | ✔（4 处）|

⇒ **无需改 `a3d_node.py`。**

### 1.4 真起一次节点：A3D-E 节点能在实车基座上直接跑起来

在 `/tmp/gapverify` 里 `rclpy.init()` 后直接 `A3DENode()`（不做任何参数覆盖）：

```
[A3D ready] N=24 M=5 r=[1.0,6.0] goal=(0.0,0.0) cloud=/livox/lidar/points
            stability=+20/-12/10deg flat>=0.92 require_goal=True
A3D-E enabled=True selector=sa D1=0.05/3.0s D2=10.0s/0.5m D3=3x90.0deg D4=0.25/1.0s
--- 节点创建成功 ---
escape 对象: A3DEscape | enabled = True | selector = sa
scan: enabled= False before_escape= False          ← 正是 C1 要决策的两项
failure_watchdog = True | recover_enabled = True   ← 正是 C2 要决策的两项
--- 空转 0.6 s 正常，state = NAVIGATE ---
```

⇒ 三条结论：
1. **节点级集成是通的**，不存在接口不匹配；
2. 默认配置下 `scan_enabled=False / scan_before_escape=False`、
   `failure_watchdog=True / recover_enabled=True` —— **正好就是 C1/C2 必须处置的四项**，
   和本文的判断一致；
3. `run_a3d.sh` 里 `grep "A3D ready"` 之类的探针**不需要改**（见 C11）。

---

## 2. 组件对照表（逐文件）

| 文件 | `Host_Computer` | `integration-final` | 差异性质 |
|---|---|---|---|
| `a3d_core.py` | 610 行 | 648 行 | 只多 `quat_is_identity/pick_yaw/quat_yaw_of`（**纯增量**）|
| `local_map.py` | 288 | 288 | **逐字节相同** |
| `scan.py` | 85 | 85 | **逐字节相同** |
| `a3d_node.py` | 886 | 1353 | `integration-final` 多 467 行（自愈/清图/SSMap/SPINUP）；**escape 钩子两边都在** |
| `a3d_e_core.py` | 795 | **无** | ← 要新增 |
| `a3d_e_node.py` | 307 | **无** | ← 要新增 |
| `a3d_odom.py` | 无 | 498 | integration-final 独有（实车必需）|
| `gnss_fix.py` | 无 | 147 | 同上 |
| `odom_gate.py` | 无 | 338 | 同上 |
| `lower_bridge.py` | 392（无 B2 修复）| 644 | integration-final 独有 + 本次 B2 |
| `a3d_bringup/` | 无 | 816 | integration-final 独有（点云/串口桥）|
| `a3de_deploy/` | 有 | 无 | Host_Computer 的 systemd/udev 包，**实车可不搬** |
| `package.xml` | 依赖 `ugv_gazebo` | **去掉了** `ugv_gazebo`、加了 `std_srvs` | ⚠ 移植时**不能**把 `ugv_gazebo` 带回来（板上没装 Gazebo，见 P0 风险）|

---

## 3. A3D-E 算法本体速览（读 `a3d_e_core.py` 得出）

状态机：`NAVIGATE → ESCAPE → NAVIGATE / ABORT / ARRIVED`。纯 NumPy/标量，毫秒级。

### 3.1 四个死锁检测器（D1–D4）

| 代号 | 判据 | 默认阈值（yaml）| 作用 |
|---|---|---|---|
| **D1** 力塌缩 | `v_ratio < d1_v_ratio` 连续 `d1_frames`（20 Hz 帧数）| 0.05 / 60 帧（3 s）| 最灵敏，主要触发者 |
| **D2** 位置停滞 | `d2_window_frames` 内位移 < `d2_displacement` | **`d2_enabled: false`** 默认关 | 与 D1 重复，仿真里关掉 |
| **D3** 航向振荡 | `d3_window_frames` 内 θ 反转 >90° 达 `d3_count` 次，**且** `best_dist` 已 `d3_stall_time` 没改善 | 3 次 / 15 s | 防"抖动但仍有进展"误判 |
| **D4** 前向自由空间塌缩 | 前向扇区窗口 `h_forward < d4_forward_h` 且 `v_ratio < d4_v_ratio` 连续 `d4_frames`，**且** `best_dist` 已 `d4_stall_time` 没改善 | 0.15 / 0.50 / 40 帧 / 30 s | 预警，比 D1 更早看到"前面没路" |

另有**里程检查点**：每 `progress_radius`(2.0 m) 放一个检查点，`progress_frames`(300 帧 = 15 s)
内没走出去 → `progress_stalled` → 允许 ESCAPE。所有窗口都按 **20 Hz 控制帧**计数，不按秒。

### 3.2 虚拟目标点（rear-point）—— 这是 A3D-E 的核心

ESCAPE 触发后不是"逃到目标方向"，而是**从 15 m SSLAM 里采一个"身体后侧方"的自由点**：

1. 用 `map.surface()` + `height_at()` 算坡度，留 `slope ≤ 18°` 的自由格；
2. 按**目标 G 与锚点 A（ESCAPE 进入位姿）连线的两侧**比较可通行范围，选更开阔的一侧
   （`chain_side`），必要时用 `forced_side` 翻转；
3. 只在身体**后侧两个瓣**里采（`vp_angle_lo/hi`=100–160°，`lo2/hi2`=200–260°），
   并排除后方走廊 `|bx| ≤ 1.0`；
4. 在候选里按**切向效率** `|d·t̂|/|d|` 排序（越纯弧线越好），在前 25% 里随机取一个；
5. 到达后按 `chain_step_deg`(2°) 在同侧**链式**续点，直到当前点绕 G 的相位相对 A
   变化 ≥ `phase_stop_deg`(30°) 才回到原目标。

⇒ **语义是"绕到凹形障碍的另一侧"，不是"往回退"、更不是"回目标"。**
这就是为什么它必须看得见**后半球**。

### 3.3 嵌套脱困（V1.3）+ ABORT

- 虚拟点不再靠近（`vp_progress_radius` 0.5 m / `vp_progress_frames` 200）→ **level 1→2**：
  丢点、翻转侧向、把下一个点推远 `l2_dist_scale`(1.5×)；
- 再次触发 → **重启整条 escape**（保留 `fail_counts` 记忆），最多 `max_escape_resets`(3) 次；
- 再不行或超过 `max_escape_time`(yaml 300 s) → **`ABORT`：`result.v_ratio=0`**。

### 3.4 选择器（消融开关）

`escape_selector: sa | greedy | random | off`。`sa` = 模拟退火在候选扇区里最小化
`E = -(w_h·h + w_goal·cosΔβ − w_rear·cosΔβ + w_fail·c + w_stab·m)`，
其中 `w_rear=2.5 > w_goal=2.0` **是故意的**：脱困时必须先退开后墙，
继续朝目标拉正是把 A3D 顶进凹形底的原因。

---

## 4. 挂载点核对矩阵

| 能力 | `Host_Computer` 由谁提供 | `integration-final` 现状 | 移植动作 |
|---|---|---|---|
| 规划钩子 | `A3DNode.evaluate_planning()` | **同签名、同 docstring** | 无 |
| 虚拟点运动 | `motion_command(vp_distance=, vp_bearing=)` | **已传**（`a3d_node.py:1090-1091`）| 无 |
| 状态发布 | `_publish_status` 覆写 | 可覆写 | 无 |
| ESCAPE 前 360° 扫描 | `scan_enabled: true` + `scan_before_escape: true` | `false` / `false`（自转交给桥）| **需决策 C1** |
| 清图时复位脱困 | — | `_on_clear_map` 调 `esc.exit_all_escapes()`（`:796`）| 无（已就位）|
| 扫描完成记录 | `_finish_scan` 写 `_scan_escape_id` | 同（`:935`）| 无 |
| 看门狗让位 | `a3d_e_params.yaml` 里 `failure_watchdog: false` | `true`（可恢复版）| **需决策 C2** |
| 入口脚本 | `scripts/a3d_e_node` | 无 | **新增 1 文件 + CMake 1 行** |
| 单元测试 | `test_a3d_e_core.py`（16 项）| 无 | **新增 1 文件 + CMake 3 行** |

---

## 5. 冲突清单与最小处置

### C1（**最重要**）自转所有权：`startup_spin` vs `scan_enabled`

两分支对 360° 自转的归属完全相反：

| 项 | `Host_Computer` | `integration-final` |
|---|---|---|
| `startup_spin`（等桥）| `false` | **`true`** |
| `scan_enabled`（节点自转） | **`true`** | `false` |
| `scan_before_escape` | **`true`** | `false` |

两个都开会**转两圈**（runbook 里的 P0-5）。必须选一个所有者。

**为什么这不是随便选：A3D-E 的虚拟点采样在身体后侧瓣（100–160°/200–260°），
而雷达 195 mm 高 + 5° 前倾，后半球 1–5 m 本来就是盲区**。并且
`local_map.prune()` 按**行驶距离**保留 10 m —— 车走超过 10 m 后，开机时看到的后方格子
已经被裁掉了。所以 **ESCAPE 前的那一圈 360° 扫描对 A3D-E 是"承重墙"，不是可选项。**

| 方案 | 配置 | 优点 | 缺点 |
|---|---|---|---|
| **A（推荐）节点拥有全部自转** | `startup_spin: false`、`scan_enabled: true`、`scan_before_escape: true`、桥 `startup_spin_deg:=0` | 与仿真验证版一致；ESCAPE 前自动补图 | 目标下发后车先自转 360°（约 10.5 s）才走；要改桥的一个参数 |
| **B（最保守）桥拥有启动自转** | `startup_spin: true`、`scan_enabled: false`、`scan_before_escape: false`、桥默认 360 | 启动路径零改动 | **ESCAPE 没有补图**，后侧点采样只能靠开机那张图（走 >10 m 就没了）→ 脱困大概率采不到点 |
| C 折中 | A + `map_window_dist: 20.0` | 多留一些后方格子 | 地图变大、旧格子与新位姿不一致的风险上升 |

> **建议 A。** 11-29 修了 `yaw_source: auto` 之后 `ScanController` 才真正可用
> （11-30 实测 `自愈完成：361°/12.8s（angle）` 就是它跑的），所以节点级扫描现在**能跑通**。

### C2 看门狗 vs D1–D4（两套失效处理会打架）

`Host_Computer` 的做法是**关掉基线看门狗**（`a3d_e_params.yaml: failure_watchdog: false`），
把失效处理完全交给 A3D-E。而 `integration-final` 的看门狗已经升级成**可自愈**
（停车 → 清局部图 → 原地转一圈 → 重试）。

两者同时开的后果：**自愈会清局部图，而 `_on_clear_map`/自愈清图会调
`esc.exit_all_escapes()`，把正在进行的 ESCAPE 打断。** 且 D1（0.05 / 3 s）比看门狗
（0.005 / 10 s）敏感得多，实际总是 D1 先触发 → ESCAPE 开始 → 10 s 后看门狗再把它掀掉。

| 方案 | 做法 | 效果 |
|---|---|---|
| **A（忠实移植）** | `failure_watchdog: false` | 与仿真一致；**但 ABORT 之后车永久停住**，只能人工点清图/重下目标 |
| **B（配合"不停车"）** | 保留看门狗，但在 `escape.mode == 'ESCAPE'` 期间跳过判定 | ESCAPE 正常；ABORT 后看门狗接管 → 自愈清图 → `exit_all_escapes()` → 重来，形成**有界的自动重试** |
| C | `recover_enabled: false` + `failure_watchdog: true` | 保留"停车即 FAILED"的老行为，等于只关自愈 |

> **现场要求是"不停车"，所以推荐 B**，实现只需在 `_control_step` 的看门狗分支前加两行：
> ```python
> esc = getattr(self, 'escape', None)
> if esc is not None and getattr(esc, 'mode', '') == 'ESCAPE':
>     ...  # 跳过 _check_navigation_failure
> ```
> 这属于**可选补丁 P3**，不改也能先上机（用方案 A 跑通再加）。

### C3 `goal_envelope` 必须保持 0

`_drive()` 里 `if self.goal_envelope > 0: theta_cmd = clip(result.theta,
goal_bearing ± envelope)`。**ESCAPE 时 `result.theta` 指向后侧方，一旦开了包络就会被
硬裁回目标方向 —— 脱困直接被废掉。** 两分支现在都是 `0.0`，**移植后必须保持 0**，
并且建议在 `a3d_e_real.yaml` 里显式写 `goal_envelope: 0.0` 以钉死。

### C4 `require_goal` 改变了启动扫描的时序

`integration-final` 的 `_control_step` 判定顺序是
`… → WAIT_GOAL → FAILED → 启动扫描 → ESCAPE 扫描 → 看门狗 → _drive`。
`require_goal: false`（Host_Computer 没有这个键）+ `scan_enabled: true` 时，
开机就自转补图；而 `require_goal: true` 时**必须先收到 `/goal_pose` 才会转**。

对实车来说这反而更安全（没目标不乱转），但要注意：
**下发目标后会有约 10.5 s 的原地自转，期间车不动**。操作员别以为是卡住了。
若想开机即补图，设 `require_goal: false` 并给 `goal_x/goal_y` 一个远点 —— **不建议**。

### C5 `package.xml` 不能把 `ugv_gazebo` 带回来

`Host_Computer` 的 `package.xml` 有 `<exec_depend>ugv_gazebo</exec_depend>`，
`integration-final` 特意删掉了（"navigation package itself must stay installable on the
vehicle"）。板上没装 Gazebo，带回来会让 `rosdep`/构建失败。**只搬 py/script/yaml，
不搬 package.xml 的依赖改动。** 注意 `std_srvs` 是 `integration-final` 加的（清图服务用），保留。

### C6 `use_odom_twist` 保持 `false`

`Host_Computer` 的 launch 默认 `true`（Gazebo 用），实车必须 `false`（11-29 的结论）。
移植后**不要**用 Host_Computer 的 launch。

### C7 参数文件覆盖顺序

`a3d_e_params.yaml` 里有 `failure_watchdog: false`，而 `a3d_params.yaml` 里是 `true`。
两个文件都用 `/**` 通配键，ROS 2 按 **`--params-file` 出现顺序**后者覆盖前者。
所以必须 `--params-file a3d_params.yaml --params-file a3d_e_real.yaml`，
**顺序不能反**，且 `run_a3d.sh` 要显式写出来（别依赖 shell 数组顺序漂移）。

### C8 ABORT = 停车（与"不停车"的边界）

`ABORT` 时 `result.v_ratio = 0` → `_drive` 判 `v_ratio < deadlock_v_ratio(0.005)` →
`LOW_FORCE`/`STALLED` → 零速 Twist。而且 `state=` 字段显示的是 `LOW_FORCE/STALLED`，
**不是 `ABORT`**；真正的 mode 要去 `/a3d_e/status` 的 `mode` 字段看。

处置：接受 ABORT 作为**最后兜底**（`max_escape_resets=3` 次重启 + `max_escape_time`
用尽之后），并配合 C2 方案 B 让它能被自愈重新拉起。

### C9 A3D-E 依赖的地图质量（本次没修的那个坑）

`_sample_rear_point()` 用 `map.surface()` + `height_at()` 算坡度并筛 `slope ≤ 18°`。
而 11-30 实测融合地图的 z 极差被抹开到 **0.415 m（单帧只有 0.100 m）**，
斜率噪声很大 → **后侧自由点可能采不出来（返回 `None`）或采到"假平地"**。

处置建议：先上机看 `/a3d_e/status` 的 `mode` 能否进入 `ESCAPE`、日志里有没有
`A3D-E virtual point (...)` 这一行。若长期 `mode=ESCAPE` 但从不打印 virtual point，
说明是**地图问题**（M1/M2），不是 A3D-E 的问题。**这也是把改进方案 §1.4 的
M2（重力低通）和 M1（递推平均）排在 A3D-E 之前的原因。**

### C10 观测量缺失（不影响跑，只影响看）

- `/a3d_e/status`（JSON）**不在 ROSBAG 话题表里**，录包时看不到脱困过程 → 建议 `web_ui.py` 加一行。
- PC 页面没有 A3D-E 面板 → 不在最小改动范围，先看 `a3d.log` 的 `A3D-E state -> ...` 行。

### C11 节点名是硬编码的 `a3d_node`（`ros2 node list` 认不出谁在跑）

`A3DNode.__init__` 里是 `super().__init__('a3d_node')`（`a3d_node.py:69`），
`a3d_e_node` 里是 `super().__init__()`（不传名字）→ **跑 A3D-E 时节点名仍然是 `a3d_node`**。

影响（**都是良性，不用改**）：

| 影响 | 说明 |
|---|---|
| 日志前缀 | 仍然 `[a3d_node]` → `run_a3d.sh` 里 `grep "A3D ready"`、`grep "stability="` 等探针**全部照旧可用** |
| 参数文件 `/**` | 通配键，节点名变了也不影响 ✔ |
| `ros2 node list` | 只显示 `a3d_node` → **别用它判断当前跑的是 A3D 还是 A3D-E** |
| 两者能否同时跑 | 不能（同名），这恰好是想要的 |
| **正确判据** | `a3d.log` 里的 `A3D-E enabled=True selector=sa ...` 这一行，或 `ros2 topic list | grep a3d_e` |

---

## 6. 最小改动实施方案

### P1（纯新增，零风险，可先合入）—— ✅ **2026-11-30 已完成**

1. 从 `origin/Host_Computer` 原样取 5 个文件：
   ```bash
   git show origin/Host_Computer:src/a3d_nav/a3d_nav/a3d_e_core.py   > src/a3d_nav/a3d_nav/a3d_e_core.py
   git show origin/Host_Computer:src/a3d_nav/a3d_nav/a3d_e_node.py   > src/a3d_nav/a3d_nav/a3d_e_node.py
   git show origin/Host_Computer:src/a3d_nav/scripts/a3d_e_node       > src/a3d_nav/scripts/a3d_e_node
   git show origin/Host_Computer:src/a3d_nav/config/a3d_e_params.yaml > src/a3d_nav/config/a3d_e_params.yaml
   git show origin/Host_Computer:src/a3d_nav/test/test_a3d_e_core.py  > src/a3d_nav/test/test_a3d_e_core.py
   chmod +x src/a3d_nav/scripts/a3d_e_node
   ```
2. `CMakeLists.txt` 两处（**+3 行**：`install(PROGRAMS ...)` 加 `scripts/a3d_e_node`，
   `BUILD_TESTING` 段加 `ament_add_pytest_test(test_a3d_e_core ...)`）。
3. **不改 `a3d_node.py` / `a3d_core.py` / `local_map.py`。**

**P1 完成记录（2026-11-30）：**

| 验证项 | 结果 |
|---|---|
| 5 个文件与 upstream 逐字节一致 | ✔（`diff` 逐个校验）|
| `python3 -m pytest test/ -q` | **88 passed**（基线 72 + A3D-E 16）|
| `a3d_nav/` 下有无被改动 | 无（只有 `CMakeLists.txt` 变了）|
| 板上安装树 | 已补 3 个 symlink + 1 个 config 副本（见下）|
| `ros2 pkg executables a3d_nav` | 出现 `a3d_nav a3d_e_node` ✔ |
| 从安装树 import | `A3DENode` base = `A3DNode`；`EscapeParams` **60 个字段** ✔ |
| 实跑 `ros2 run a3d_nav a3d_e_node` + 两个 params-file | 日志 `A3D ready ...` + `A3D-E enabled=True selector=sa D1=0.05/3.0s D2=10.0s/0.5m D3=3x90.0deg D4=**0.15**/2.0s` —— **D4 从默认 0.25 被 yaml 覆盖成 0.15，证明 C7 的两文件覆盖顺序生效** |
| `ros2 param get /a3d_node failure_watchdog` | **False**（被 `a3d_e_params.yaml` 覆盖；`failure_window` 仍是 `a3d_params.yaml` 的 10.0）✔ |

> ⚠ **安装树的坑（`--symlink-install` 只对已存在的文件建 symlink）**：
> 新加的 `.py` 不会被自动链接，`config/` 更是**整体拷贝**而不是 symlink。所以 P1 手工补了：
> ```bash
> ln -sfn $PWD/src/a3d_nav/a3d_nav/a3d_e_core.py install/a3d_nav/local/lib/python3.10/dist-packages/a3d_nav/
> ln -sfn $PWD/src/a3d_nav/a3d_nav/a3d_e_node.py install/a3d_nav/local/lib/python3.10/dist-packages/a3d_nav/
> ln -sfn $PWD/src/a3d_nav/scripts/a3d_e_node   install/a3d_nav/lib/a3d_nav/
> cp     src/a3d_nav/config/a3d_e_params.yaml   install/a3d_nav/share/a3d_nav/config/
> ```
> **以后每次改 yaml 都要重新 cp**（`config/` 是拷贝不是链接）。

### P2（启用：配置 + 启动脚本）

1. 新写 `config/a3d_e_real.yaml`（实车覆盖项，`/**` 键）：

   ```yaml
   /**:
     ros__parameters:
       # ---- 启用 A3D-E ----
       escape_enabled: true
       escape_selector: sa

       # ---- C1：自转所有权归节点（ESCAPE 前必须补 360° 全景）----
       startup_spin: false          # 不再等桥的 startup_spin_done
       scan_enabled: true
       scan_before_escape: true
       scan_timeout: 25.0           # 实测底盘转不快，45 s 白等（自愈用的 20 s 已够）

       # ---- C3：脱困方向不许被目标包络裁掉 ----
       goal_envelope: 0.0

       # ---- C2 方案 A：A3D-E 独占失效处理 ----
       failure_watchdog: false
       recover_enabled: false       # 先关；方案 B（P3）再考虑打开看门狗

       # ---- 实车尺度：慢、算力紧 ----
       detect_grace: 20.0           # 默认 3 s 太短，实车到凹形要更久
       max_escape_time: 120.0       # 默认 300 s 在 RK3588 上等太久
       d4_forward_h: 0.15
       d4_time: 2.0
       d4_v_ratio: 0.50
       d4_stall_time: 30.0

       # ---- 后侧点采样范围按实车几何收紧 ----
       vp_dist_min: 2.0             # 实测地面最近可见 ~0.92 m，2.5 m 偏保守
       vp_dist_max: 8.0             # r_max=6 m + 余量；12 m 超出 A3D 视场
   ```

2. `run_a3d.sh` 加 `--a3de` 开关（**+10 行**）：

   ```bash
   A3DE=0 ; ... [ "$1" = "--a3de" ] && A3DE=1
   # 第 5 步：桥不再自转（否则双转，P0-5）
   [ $A3DE -eq 1 ] && SPIN_ARG="-p startup_spin_deg:=0" || SPIN_ARG=""
   st lower ros2 run a3d_nav lower_bridge --ros-args -p transport:=serial \
       -p port:=/dev/ttyACM0 -p baud:=115200 $SPIN_ARG
   # 第 6 步：换可执行文件 + 两个 params-file（顺序不能反，见 C7）
   NODE=a3d_node ; PARAMS2=()
   if [ $A3DE -eq 1 ]; then
     NODE=a3d_e_node
     PARAMS2=(--params-file "$(ros2 pkg prefix a3d_nav)/share/a3d_nav/config/a3d_e_real.yaml")
   fi
   st a3d ros2 run a3d_nav $NODE --ros-args "${PARAMS_ARGS[@]}" "${PARAMS2[@]}" \
       -p cloud_topic:=/livox/lidar -p odom_topic:=/odom -p startup_spin:=$SPIN
   ```

   > ⚠ `-p startup_spin:=$SPIN` 会**覆盖** yaml 里的 `startup_spin: false`。
   > A3D-E 模式下要把它改成 `false`：`-p startup_spin:=$([ $A3DE -eq 1 ] && echo false || echo $SPIN)`。

3. `web_ui.py` 的 bag 话题表加 `'/a3d_e/status'`（**+1 行**）。

4. 启动日志应出现：
   ```
   A3D-E enabled=True selector=sa D1=0.05/3.0s D2=10.0s/0.5m D3=3x90.0deg D4=0.15/1.0s
   ```
   没有这一行 = `a3d_e_node` 没跑（还在用 `a3d_node`）。

### P3（可选，"不停车"变体，先跑通 P2 再加）

在 `_control_step` 的看门狗分支前加 ESCAPE 期间抑制（C2 方案 B），
并打开 `failure_watchdog: true` + `recover_enabled: true`，
形成 `ESCAPE → ABORT → 自愈清图 → exit_all_escapes → 再 ESCAPE` 的**有界重试**。

---

## 7. 验收清单

| 阶段 | 检查 | 通过标准 |
|---|---|---|
| 编译 | `colcon build`（或 symlink-install 免编译）| `ros2 pkg executables a3d_nav` 里有 `a3d_e_node` |
| 单测 | `python3 -m pytest test/ -q` | **88 passed** |
| 启动 | `./run_a3d.sh --a3de` | `a3d.log` 有 `A3D-E enabled=True ...`；桥日志**没有** startup spin；节点日志有 `SCAN (startup)` |
| 目标 | PC 下发目标 | 先自转约 360°（10–25 s）再起步；`/a3d_e/status` 的 `mode` 为 `NAVIGATE` |
| 脱困 | 开进凹形/死路 | `a3d.log` 出现 `A3D-E state -> ESCAPE: d1_...`；随后 `A3D-E virtual point (x, y) N.NN m away`；再 `A3D-E state -> NAVIGATE` |
| 采不到点 | `mode=ESCAPE` 但不打印 virtual point | → 是**地图质量**问题（改进方案 M1/M2），不是 A3D-E 的问题（C9）|
| 兜底 | 连续失败 | `mode` 到 `ABORT` 后，`state=` 显示 `LOW_FORCE/STALLED`（零速），不是崩溃 |

---

## 8. 风险与回滚

| 风险 | 概率 | 影响 | 回滚 |
|---|---|---|---|
| 节点自转在实车上转不到位（底盘低速粘滑）| 中 | 启动即卡 `SCAN` | `scan_timeout` 兜底；或退回 C1 方案 B（桥自转）|
| 地图糊开导致后侧点采不到 | **高**（11-30 实测 z 极差 0.415 m）| 脱困发不出虚拟点 | 先做 M2/M1；`mode=ESCAPE` 而不出动是明确信号 |
| 看门狗与 D1 互相打断 | 中 | 车原地反复 | 用 C2 方案 A（先关看门狗），跑通后再上 P3 |
| `goal_envelope` 被误设 >0 | 低 | **脱困完全失效** | 在 `a3d_e_real.yaml` 里显式钉 `0.0` |
| 忘了给桥传 `startup_spin_deg:=0` | 中 | 转两圈、多耗 15 s 与电量 | `run_a3d.sh` 里由 `--a3de` 自动带 |
| `package.xml` 带回 `ugv_gazebo` | 低 | 板上构建失败 | 不搬 package.xml 的依赖改动（C5）|

**回滚只需三步**：不传 `--a3de` → 回到 `a3d_node` + `a3d_params.yaml`；桥要不要 `startup_spin_deg`
由开关自动恢复；P1 新增的文件留着不影响任何东西。

---

## 9. 与前面两份文档的关系

| 文档 | 内容 |
|---|---|
| `experiments/2026-11-30_outdoor/ANALYSIS.md` | 11-30 两段 bag 的**现象与数据** |
| `2026-11-30试车改进方案.md` | 按现场三条判断的**根因与改动清单**（M1–M4、T 轮速、EKF）|
| **本文** | **A3D-E 上实车的 GAP 与最小改动路径** |

执行顺序建议：**先 P1（纯新增、零风险）→ 再做改进方案 M2（重力低通）→ 再 P2 上机试 A3D-E**。
理由：A3D-E 的后侧点采样依赖地图质量，地图糊着上机大概率只看到 `mode=ESCAPE` 却采不到点（C9）。
