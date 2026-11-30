# A3D-E 脱困扩展（V1.0 原型）

> **V2 提示（2026-11-30）**：A3D-E 的状态机与判据未改，但位姿/局部图已换为
> FAST-LIO2（`/lio/odometry`、`/lio/local_map`），虚拟点采样改为在 LIO 的 15 m
> 点云上做 `SurfaceView` 查询。旧的 `/odom`、`LocalMap` 描述已过时；见
> **[A3DE_FASTLIO_MIGRATION.md](A3DE_FASTLIO_MIGRATION.md)**。

> 目标：在 A3D 七模块管线之上，以**最小侵入**加入 D1–D4 死锁检测、虚拟目标扇区、
> 模拟退火选择和安全退出。A3D 基线代码/参数/launch 保持独立，便于后续 E2 消融。

## 1. 版本隔离

| 版本 | 文件 | launch |
| --- | --- | --- |
| A3D 基线 | `a3d_core.py`、`a3d_node.py`、`a3d_params.yaml` | `a3d_demo.launch.py` |
| A3D-E | `a3d_e_core.py`、`a3d_e_node.py`、`a3d_e_params.yaml` | `a3d_e_demo.launch.py` |

- A3D 基线只在 `a3d_node.py` 增加了一个 `evaluate_planning()` hook；默认实现仍然
  直接调用 `a3d_core.evaluate()`，**行为不变**。
- A3D-E 通过继承 `A3DNode` 并覆盖该 hook 接入，输出结果仍由 A3D 原有 `_drive()`
  执行；下位机/仿真器不感知 A3D-E。A3D-E 设置 `failure_watchdog=false`，
  由自身 D1–D4/ESCAPE/ABORT 处理失效。
- 两套参数、两套 launch、两套日志字段；实验记录可分别写 `a3d` / `a3d_e`。

## 2. 状态机与判据

```
NAVIGATE --D1/D2/D3/D4--> ESCAPE(L1) --goal-free/progress--> NAVIGATE
                              |  ^
              same gate fires |  | new point
                              v  |
                          ESCAPE(L2) --same gate again--> reset all levels,
                                                        start a brand-new
                                                        ESCAPE(L1) from here
                                  \--Tmax / resets exhausted--> ABORT
NAVIGATE --dG<=R_arr--> ARRIVED
```

### 2.2 逃逸前的 360° scan（V1.4）

逃逸依赖 15 m 局部图上的自由点，而开局（或刚撞进凹腔时）后向/侧面往往还是空的。
节点新增一个 `SCAN` 状态：线速度 0、`scan_rate=0.6 rad/s`、用 IMU 累计到
`scan_angle_deg=360°`（或 `scan_timeout=45 s`），**启动前一次、每次 ESCAPE 进入与整栈重启各一次**。
扫描期间不规划；结束后复位失效看门狗、进度检查点、VP 进度与 D1/D4 计数，并把逃逸预算顺延，
避免"原地转一圈"被误判成"没有进展"。取代了原先 `lower_bridge` 的 `L,90×4` 动作自转。

### 2.1 分级逃逸（V1.3）

逃逸不再是一层：**启动逃逸的那套"还有没有进展"门控在 ESCAPE 内部被复用一次**。

- 判据 = `D1（合力塌缩，且进度检查点未刷新）` **或** `虚拟点停滞`（最近 10 s 内到虚拟点的
  最近距离没有比历史最好再近 `vp_progress_radius=0.5 m`）。
- 第一次触发 → **L1→L2**：丢掉当前虚拟点、把链换到另一侧、把下一个点的距离下限 ×1.5，
  重新取点（`l2_side_flip` / `l2_dist_scale`）。
- L2 再次触发 → **清空全部逃逸层级**（anchor/相位/链/侧向都复位，失败扇区记忆保留），
  以当前位姿为新的 A **立即启动一次全新的逃逸（L1）**。
- 重启次数超过 `max_escape_resets=3` 则 ABORT，避免死循环。
- 该层级写入 `escape.csv` 的 `level` 列与 `/a3d_e/status`，不影响 `mode` 原有的语义。

| 判据 | 实现 |
| --- | --- |
| D1 合力塌缩 | `v_R < 0.05` 持续 3 s |
| D2 位置停滞 | 10 s 窗口累计位移 < 0.5 m |
| D3 航向振荡 | 10 s 内相邻航向变化 >90° 次数 ≥3，**且 15 s 内 `best_dist` 没有刷新** |
| D4 前向自由空间塌缩 | 目标半周平均 `h < 0.15` 持续 2 s，**且 `v_R < 0.50`** |

> 2026-11-15 调整：D3/D4 都加了“是否真的没有进展”的条件。粗糙基底上
> `h_forward` 会短暂下降、`theta` 会抖动，但机器人仍在接近目标；只看振荡
> 会在 x≈4–8 m 提前触发逃逸。D4 的 v_R 门控和 D3 的 `best_dist` 门控就是为此。
> 逃逸检测宽限 `detect_grace=60 s`，给机器人留出到凹口的时间。

触发后进入 ESCAPE，虚拟目标取 `h_i>=0.20` 且可通行的扇区；SA 能量：

```
E(i) = -( w_h h_i + w_goal cos(β_i-β_G) - w_rear cos(β_i-β_G) + w_fail c_i + w_stab m_i )
```

- `w_rear=2.5`：**后半球偏置**（`-cos` 在 180° 为 +1、正对目标为 −1），
  让逃逸先退出凹腔而不是继续朝墙；SA 起点改为能量最优扇区（原来从真实目标扇区起步）；
- `c_i=1-min(1,n_i/3)`：逃逸失败记忆，抑制反复绕圈；
- `m_i`：沿径向 cell 的最小稳定性裕度；
- `h_i` 只取一次，避免 TFSF 已用 `h²` 后再次平方；
- SA：K=40、γ=0.90、p0=0.80，T0 按随机邻域能量差自适应，连续若干步无改进提前收敛；
- 候选集是 A3D 已有的离散扇区，无连续空间采样；
- **切向优先（2026-11-15）**：链上每个候选点按
  `score=|d·t̂|/|d|`（`t̂` 为绕 G 的切向）评分，同侧且相位进展满足后取最高分；
  首点在最切向的 25% 中随机。`concave_26_tangent` 中同样 30° 阈值只用了
  **2 个点** 就到 38.6°、路径 55.7 m（非切向 8 点/70.3 m）；但该轮随机落在
  左侧，恢复目标后在 (13.8,10.7) 切入脊线，未到达。切向解决“角度浪费”，
  不解决“往哪一侧绕”，侧向选择/退出条件仍是下一步；
- **随机后向两侧点（默认）**：`rear_point=true` 时，逃逸不再只选扇区，而是在
  15 m SSLAM 的自由点上随机采样一个**世界坐标点**（机体后向两侧：100–170°、
  190–260°，距离 2.5–12 m，侧向偏移 ≥3 m，坡度 ≤18°）；控制每帧把该点换算成
  虚拟扇区，**到达点（0.8 m）后立刻恢复原目标 NAVIGATE**。`w_rear` 仍保留为
  无点可采时的兜底扇区偏置。

## 3. 退出与安全

- 到达虚拟点（`vp_arrive=0.8 m`）后：若相位差 < `phase_stop_deg`，继续同侧链；
  达到阈值才清除虚拟点、回到 NAVIGATE 继续原目标；
- 没有虚拟点时的兜底：真实目标扇区 ±2 邻域的 `h` 全大于 `h_free=0.30` 持续 2 s，
  **且有距离进展** → 回到 NAVIGATE；
- **侧面 waypoint 链**：ESCAPE 进入时记录 A 与目标 G 的相位
  `phase0=atan2(Ay-Gy, Ax-Gx)`；每到一个点 B 检查 `|phase(B)-phase0|`：
  小于 `phase_stop_deg`（默认 2°）就继续在 GA 直线同一侧选下一个点，
  达到阈值才回到 NAVIGATE（恢复原目标）。链步长 `chain_step_deg`、
  上限 `chain_max_points` 可调；
- ESCAPE 每 5 s 可按当前 h/失败记忆重新选虚拟扇区（没有虚拟点时的兜底）；
- 找不到任何 `h>=h_min` 扇区时保持 NAVIGATE/停车等待下一帧，不立即锁死 ABORT；
- ESCAPE 期间不放松 TFSI/坡度门控；
- 超过 `max_escape_time=120 s` → ABORT，速度置零。

## 4. 运行

```bash
# A3D 基线
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0 spawn_z:=2.4

# A3D-E（默认 SA）
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0 spawn_z:=2.4 \
  escape_selector:=sa escape_csv:=$PWD/docs/thesis/a3de/trap_sa_escape.csv

# 消融：关闭 / 贪心 / 随机 / SA
ros2 launch a3d_nav a3d_e_demo.launch.py ... escape_selector:=off
ros2 launch a3d_nav a3d_e_demo.launch.py ... escape_selector:=greedy
ros2 launch a3d_nav a3d_e_demo.launch.py ... escape_selector:=random
ros2 launch a3d_nav a3d_e_demo.launch.py ... escape_selector:=sa
```

`escape_selector=off` 时 A3D-E 节点不修改结果，可直接作为 A3D 基线；但正式
消融建议使用独立的 `a3d_demo`，保证代码路径完全隔离。

## 4.1 五地形多任务消融

第五个内凹地形与 8 任务消融清单见
**[thesis/ablation/README.md](thesis/ablation/README.md)**；A3D 与 A3D-E 各跑一遍，3D 路径由
`make_path3d.py` 统一生成。

## 5. 当前验证与边界

- 单元测试：D1 触发、D4 触发、D4 需合力塌缩、SA/贪心候选、后半球偏好、off 恒等、
  new-low 退出、超时 ABORT（29 项全过）；
- Gazebo `a3d_trap.sdf` smoke：D4/D3 已能触发 ESCAPE 并改写虚拟扇区，A3D-E 状态
  与 `/a3d_e/status` 已落盘；
- **concave 真值复核（2026-11-15）**：A3D 与 A3D-E 都能到凹口（x≈11.3–11.7 m）；
  A3D 震荡 FAILED；A3D-E 在凹口 D4 触发、初始虚拟扇区 12=180°，但**6 m A3D 场的
  后向 h 几乎为 0**，重规划只能选到前向扇区，机器人退到 x≈5.7 m 后 ABORT。
  见 `thesis/ablation/data/concave_26_bypass/README.md`。
- **随机点 + 侧面链（2026-11-15）**：`concave_26_point` 中 A3D-E 连续 5 次
  采样到后向侧点并到点恢复；`concave_26_chain`（2°）前三次在相位差
  4.6°/3.8°/3.7° 恢复，仍回到同一 trap；`concave_26_chain10`（10°）链 3 点
  到 13.2° 后恢复，仍在 x≈11.4 m 再触发 D4；**`concave_26_chain30`（30°）
  链 8 个右侧点到相位 30.9°，随后绕过脊线右端，0.353 m 到达（ARRIVED）**。
  结论：阈值要与障碍角宽度匹配；本场景 30° 有效。距离窗口（10 m）使 map
  在失败/绕行时仍有 ~10k–15k cells，不再被时间窗清空。
- **侧向选择 + 切向 + 目标扇区自由（2026-11-15 最终）**：
  `concave_26_side` 先比较 GA 两侧 4–12 m 可通行点数选外侧，再用切向评分
  取点；退出需相位 ≥30° **且当前**目标扇区 ±1 的 h > h_free。结果 2 个链点
  到 **56.8°** 后恢复目标，**0.361 m 到达（ARRIVED）**，路径 57.5 m。
  仅加“目标扇区自由”而无侧向选择会在脊线近角 ABORT（`concave_26_goalexit`）。
  见 `thesis/ablation/data/concave_26_point/`、`concave_26_chain*/`、
  `concave_26_side/`。
- **尚未完成**：真正“从一旁绕过”。下一步需在 SSLAM 边界/外侧方向采样点，
  或改成“侧面 waypoint 链”，而不是每次回到原目标；
- 简化：
  * D2 默认关闭（仿真 GUI 慢速会误触发）；实车带电流反馈时再启用并做机械卡阻区分；
  * D4 用前向平均 h + 合力门控，尚未启用熵/后向峰值判据；
  * 退出要求距离进展，避免“局部 h 看似自由”导致过早退出。
