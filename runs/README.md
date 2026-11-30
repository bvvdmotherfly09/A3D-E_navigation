# runs/ — 消融实验的运行器与可视化

这个目录只放**实验编排**，不含算法代码；`src/` 下的 A3D / A3D-E 实现未被本目录修改。

## 口径（两臂完全一致）

| 项 | 取值 | 说明 |
|---|---|---|
| 位姿 | FAST-LIO `/lio/odometry` + TF `map→base_link` | 紧耦合 iEKF；不再使用 `/odom` 或 Gazebo 真值 |
| 启动自转 | `startup_spin:=false`，`startup_spin_deg:=0.0` | 去掉不可靠的 spin 握手 |
| 控制 | `drive_mode:=angle` + `control_mode:=direct` | 与归档实验一致 |
| 规划 | 20 Hz 定时器、N=24、r_max=6 m、slam 15 m | 沿用 `a3d_params.yaml` |
| 快照 | `debug_dir:=<run>/debug`，`dump_every:=250`，`dump_max:=40` | 每 12.5 s 一个 `snapshot_*.pkl`（含点云、TFSH、TFSI、虚拟点） |
| 真值 | 另录 `/odom_true` | `run.csv` 的 `x,y` 是 LIO 位姿；到达误差要用真值单独核对 |

每个 run 目录：

```
runs/<map>/<arm>[_tag]/
├── run.csv        # 20 Hz: t,x,y,yaw,dist,theta,v_ratio,v,state,i_goal,h0..h23
├── escape.csv     # 每 tick 的 A3D-E 状态机（mode/reason/virtual/dist/...）
├── console.log    # 节点日志（含 A3D / A3D-E 状态迁移）
├── meta.txt       # 停止原因、wall 时间、行数、快照数
├── debug/         # 中途快照 pkl（被 .gitignore 忽略）
└── figs/          # 本目录脚本生成的图（被 .gitignore 忽略）
```

## 脚本

| 文件 | 作用 |
|---|---|
| `run_one.sh <map> <arm> <wall> [tag] [seed] [spawn_z]` | 跑一组；自带编排看门狗（ARRIVED / FAILED / ABORT 即停；180 s 内位移 <0.3 m 判"不动"） |
| `run_all.sh` | 本轮 12 组的清单（valley 4 + concave 4 + trap 4） |
| `make_figs.py <run_dir>` | 生成 `figs/{timeline,traj,snapshots,sectors}.png` |
| `make_report.py` | 汇总所有 run 到 `REPORT.md`（表 + 每组的四张图） |
| `moved.py` / `laststate.py` | 看门狗用的两个小工具 |

## 常用命令

```bash
# 一组：trap 的 A3D-E，2 号种子，出生 2.4 m
./runs/run_one.sh trap a3de 700 s2 2
# 若上次被 Ctrl-C 打断，先清同域残留节点：
./runs/kill_stack.sh

# 出图 + 汇总
MPLCONFIGDIR=$PWD/runs/.mplconfig python3 runs/make_figs.py runs/trap/a3de_s2
python3 runs/make_report.py
```

## 结论速查（2026-11-16，本轮）

| 场景 | A3D 基线 | A3D-E |
| --- | --- | --- |
| trap（2.4 m） | 失败，最近 18.1 m | **3/3 到达**（292–329 s，0.32–0.46 m） |
| concave（2.75 m） | 失败，最近 14.4 m | **1/3 到达**（390 s/0.487 m），2/3 逃逸 300 s 后 ABORT |
| valley（0.65 m） | 失败，0.01 m 位移 | 不动，0.13 m 位移 |
| valley（1.2 m） | 到达 195 s/0.439 m | 到达 190 s/0.444 m |

## V1.3 改动后的验证（2026-11-17）

| 项 | 做法 | 结果 |
| --- | --- | --- |
| 出生高度 | `sim.launch.py` 的 `spawn_z` 默认 `auto`：读 world 的 heightmap，在 (spawn_x, spawn_y) 采样，`z = h + 0.09 + 0.20` | valley 0.533→0.823 m，`runs/valley/a3d_auto` **ARRIVED 200 s / 0.44 m**（原来 0.65 m 时 0.01 m 位移） |
| 分级逃逸 | ESCAPE 内部复用启动门控（D1+进度 / 虚拟点停滞 10 s）；L1→L2 换侧取点，L2 再触发则清空全部层级并重启新逃逸 | 单测 36 项通过；`runs/trap/a3de_n1` 中 L1 的点 12.2 m 停滞 → **L2@92.8 s** → 2 个链点、相位 37.6° → **ARRIVED 338.8 s / 0.495 m** |

## 转向增益标定（2026-11-17）

`runs/calib.sh` + `runs/calib_steer.py`：只起仿真（不起 A3D），按固定 (v, ω) 各跑 4 s，
用 `/odom_true`（真值）与 `/odom`（插件按履带指令积分）分别算实际角速度/速度。
三个通道：`cmd_vel`（纯插件）、`lower20`（V 指令 20 Hz 经 emulator）、`lower5`（V 指令 5 Hz）。
结果在 `runs/calib/{plugin_only,with_emulator}.md`。

| 通道 | 偏航 `w_true/w_cmd` | `w_odom/w_cmd` | 前进 `v_true/v_cmd` |
| --- | --- | --- | --- |
| cmd_vel，无 emulator（**修 η 前**） | 1.96–1.98 | **2.00** | **1.00** |
| V 5 Hz（修 η 前） | 1.84–1.96 | 2.00 | 1.00 |
| V 20 Hz（修 η 前） | 1.48–1.71 | 1.78–1.79 | 0.94–0.95 |
| cmd_vel，无 emulator（**修 η 后**） | 0.97–1.02 | **1.00** | **1.00** |
| V 5 / 20 Hz（**修 η 后**） | 0.76–0.80（纯原地转，履带 ≈0.06 m/s 的静摩擦蠕滑）/ 1.02（带前进） | **1.00** | **1.00** |

**修复前的结论**：Gazebo 侧实际偏航率 = 指令的 **2 倍**（`steering_efficiency=0.5` 把 `B/η`
算进指令换算），前进增益恰好 1.0；emulator 每收到一条 V 先写一次零、且 idle 时 50 Hz 写零，
20 Hz 下额外吃掉约 25% 转向，并会让直接发 `/cmd_vel` 的上层几乎失效。

**修复（2026-11-17）**：`steering_efficiency 0.5 → 1.0`；emulator 改为零速**只锁存一次**、
发 V 时不再先写零、idle 不再周期写零。修后 `w_odom/w_cmd = 1.00`、前进 1.00；
纯原地转在极低速仍有约 0.8 的蠕滑损失（静摩擦），带前进时恢复到 1.02。


## V1.6 户外避障场景集（2026-11-22）

6 张新地图（`runs/gen_obstacle_worlds.py` 生成，`src/ugv_gazebo/worlds/obst_*.sdf`）：
平坦地面 + 静态岩石/墙体，模拟常见户外避障；每图 2 个点对点任务（起点固定 (0,0)），
两臂各跑 4 次重复 → **96 组**，用两个 worker 并行（`runs/ablation_v16.sh`，
`INSTANCE=0/1` 隔离 HOME / ROS_DOMAIN_ID / GZ_PARTITION）。

| 场景 | 内容 | A3D | A3D-E |
| --- | --- | --- | --- |
| boulder | 直线上 1.4 m 巨石，两个任务（正后方 / 右后方） | 7/8 | **8/8** |
| gate | 长墙 + 偏置 1.6 m 门洞（直线被墙挡） | **5/8** | 4/8 |
| field | 7 块散布岩石 | 8/8 | 8/8 |
| corridor | 门洞 + 转角长墙 | 8/8 | 8/8 |
| slalom3 | 三块交错挡板（S 弯） | 8/8 | 8/8 |
| pocket | U 形石阵（朝机器人的死路，局部极小） | 4/8 | **8/8** |
| **合计** | 48 组/臂 | **40/48（83%）** | **44/48（92%）** |

首次到达时间（成功样本）：开阔场景两臂几乎相同（field 75/76 s、corridor 84/83 s、
slalom3 85/85 s）；**pocket 上 A3D-E 用 174 s 换 8/8，A3D 84 s 只到 4/8**。

读法：
- 开阔场景 A3D-E 不添乱（与基线同速同成功率），符合"逃逸层只在需要时介入"的设计；
- **死路（pocket）是分层逃逸的主要收益**：4/8 → 8/8；
- **偏置窄门（gate）是它的短板**：两个任务里任务 A 的 4 次全部没进去（wall-follow 绕墙），
  A3D 靠得更近（1/4 到达，最近 4.6 m）；A3D-E 的逃逸会把车带离门口。

口径说明：
- 96 组里有 7 个 A3D-E 单元被 450 s 墙钟截断（两 worker 并行时 RTF≈0.5，450 s 墙钟
  ≈330 s 仿真）。其中 **pocket t1r3/t1r4、slalom3 t2r3 用 900 s 单 worker 复跑后全部到达**，
  数据已覆盖；剩下 **gate t1 的 4 个**保持截断状态——它们在截断前一直处在 NAVIGATE
  wall-follow（从未触发 ESCAPE），加时间不会改变结论，按失败计入。
- 数据与逐帧快照：`runs/obst_*/a3d|a3de_t<n>r<m>/`；汇总表 `runs/v16_summary.md`；
  论文图 `runs/paper/fig7_worlds.png`（六张场景）、`fig8_obst_paths.png`（全部轨迹）、
  `fig9_obst_summary.png`（成功率/时间/误差）、`fig10_obst_tasks.png`。

## V1.5 消融结果（2026-11-17 深夜，修好转向增益后的第一轮）

16 组：4 地图 ×（A3D 基线 1 + A3D-E 3 种子），口径见上。论文图在 `runs/paper/`。

| 场景 | A3D 基线 | A3D-E（3 种子） |
| --- | --- | --- |
| valley | **到达** 175 s / 0.396 m | **3/3 到达** 179/178/181 s，末端 0.33/0.41/0.45 m |
| concave | **失败** 14.4 m | **3/3 到达** 377/505/645 s，末端 0.34/0.34/0.38 m |
| slalom | **到达** 193 s / 0.336 m | **3/3 到达** 189/188/187 s，末端 0.44/0.36/0.36 m |
| trap | **失败** 18.6 m | **3/3 到达** 347/508/411 s，末端 0.34/0.37/0.33 m |
| **合计** | **2/4** | **12/12** |

A3D-E 在 valley/slalom 与基线基本同速（+2–3 s），在 concave/trap 用 340–645 s 绕行换取到达；
`fig3_escape` 可以直接看到 L1/L2/重启的分布。

论文图（`runs/make_paper_figs.py --prefix v15`）：

| 图 | 内容 |
| --- | --- |
| `fig1_paths.png` | 四地图平面轨迹叠加（A3D vs A3D-E 三色） |
| `fig2_summary.png` | 成功率 / 首次到达时间 / 末端误差三柱图 |
| `fig3_escape.png` | 每组的状态时间轴（SCAN / ESCAPE L1 / L2 / ARRIVED） |
| `fig4_distance.png` | 到目标距离曲线 |
| `fig5_tfsh.png` | A3D 卡死时 vs A3D-E 逃逸前的 TFSH 极坐标与所选路径 |
| `fig6_path3d.png` | 成功案例的 3D 地形 + 轨迹 |

## V1.4 改动后的验证（2026-11-17 晚）

| 项 | 做法 | 结果 |
| --- | --- | --- |
| 360° scan（节点级） | `scan_enabled`、`scan_rate=0.6`、`scan_angle_deg=360`、`scan_timeout=45`；启动前一次、每次 ESCAPE 进入与整栈重启各一次 | 日志：`SCAN (startup) 360 deg in 8.9 s`、`ESCAPE → SCAN (escape)`；CSV 出现 `SCAN` 状态行（每轮 2–3 次） |
| 绕圈兜底 | `motion_command()`：`d(VP)<3 m` 或 `|VP 方位|>60°` 原地转（朝虚拟点），3 m 内取消 `v_min` 下限 | 单测 45 项通过 |
| 只保留新 scan | 两个 launch 的 `startup_spin` 默认 false、`startup_spin_deg` 默认 0 | bridge 的 `L,90×4` 不再使用 |

同一套参数（真值里程计、无 bridge 自转、3 个种子）：

| 场景 | V1.3（无 scan） | V1.4（scan+兜底） |
| --- | --- | --- |
| concave | **1/3** 到达（seed3：390 s / 0.487 m） | **3/3** 到达（465/564/534 s，末端 0.48/0.43/0.35 m；seed2 与 seed3 都经历了 L1→L2→重启→L1） |
| trap | **3/3** 到达（329/316/292 s） | **2/3** 到达（368/348 s；seed1 在 L1→L2 后链相位只到 25.5° → ABORT） |

代价：每条逃逸多约 9 s 扫描，到达时间比 V1.3 长 40–140 s（路径 47–74 m）。成功率优先于耗时。

三个根因：①valley 的 0.65 m 出生高度会让车卡在出生点（同图 1.2 m 即到达）；
②concave 的虚拟点只筛"点处坡度"，未筛"方向可达"，导致在点外 ~3.5 m 绕圈；
③逃逸成败对首个随机点敏感（trap 3/3、concave 1/3）。
