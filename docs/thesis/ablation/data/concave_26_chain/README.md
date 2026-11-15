# concave_26_chain：侧面 waypoint 链 + 相位角终止

> 设计（2026-11-15）：启动 ESCAPE 时记录点 A 与目标 G 的相位角
> `phase0 = atan2(A_y-G_y, A_x-G_x)`；逃逸不再“到一个点就恢复目标”，而是在**同一侧
> （GA 直线的同一侧）**连续选点，每到一个点 B 检查
> `|phase(B) - phase0|`；**不到阈值就继续同侧链，达到阈值才恢复原目标**。
> 阈值按你的要求先设 **2°**。

## 1. 实现

| 项 | 值 |
| --- | --- |
| 阈值 | `phase_stop_deg = 2.0°` |
| 链步长 | `chain_step_deg = 0.5°`（下一个点的相位至少再前进 0.5°） |
| 链上限 | `chain_max_points = 10` |
| 同侧 | 点相对 GA 直线的叉积符号与首点一致 |
| 首点 | 15 m SSLAM 后向两侧自由点中，优先靠近 GA 直线（小相位步）起步 |
| 后续点 | 同侧、自由、距离 2–12 m、相位比当前至少大 0.5° 的最近点 |
| 到点判定 | `vp_arrive = 0.8 m` |

状态机：

```
ESCAPE(A, phase0) --点到点--> |phase(B)-phase0| < 2°  ──> 同侧下一个点
                              |phase(B)-phase0| >= 2° ──> NAVIGATE（恢复原目标）
```

## 2. 结果（`concave_26_chain`）

| | 值 |
| --- | ---: |
| 最近目标距离 | **14.49 m** @249.9 s |
| 最大 x / y 范围 | 11.51 m / −0.9…1.9 m |
| 终点 | (6.21, 0.98)，19.82 m |
| 逃逸次数 | 4（前三次单点即达 2°；第四次链 3 点后超时 ABORT） |

日志中的相位终止：

```
ESCAPE D4 → virtual point (5.85, 2.10)
NAVIGATE  chain phase 4.6 deg >= 2.0 deg; resume original goal
ESCAPE D4 → virtual point (6.45, -1.05)
NAVIGATE  chain phase 3.8 deg >= 2.0 deg; resume original goal
ESCAPE D4 → virtual point (8.85, 1.95)
NAVIGATE  chain phase 3.7 deg >= 2.0 deg; resume original goal
ESCAPE D3 → (6.90,1.50) → (11.40,1.20) → (5.40,0.90) → ABORT (120 s)
```

## 3. 关键发现：2° 不足以避开同一个 trap

![phase](../../figures/chain/phase_a3de.png)

![path](../../figures/chain/path3d_a3de.png)

- 机器人始终在目标 G 的 **~180° 相位**（脊线正后方）附近；前三次逃逸的相位变化
  4.6°/3.8°/3.7°，虽然都 >2°，但机器人恢复目标后又回到同一个凹口（trap 的角宽度
  远大于 2°，粗略 ~15–20°）；
- 第四次链式尝试确实连续走了 3 个同侧点，但每个点的相位增量很小、未达到 2°，
  120 s 超时 ABORT；
- 结论：**链机制与相位终止逻辑是对的**，但 `2°` 这个阈值太小；需要把阈值提高到
  trap 的角宽度以上（建议先试 **10–20°**），或把终止条件改成“真实目标扇区恢复自由”，
  否则每次逃逸结束仍会落回同一相位。

## 4. 参数与下一步

- 修改 `a3d_e_params.yaml` 的 `phase_stop_deg` 即可（10/15/20 逐档试）；
- 链步长 `chain_step_deg` 可同时增大（例如 2–3°），避免在 0.5° 小步上耗尽 120 s；
- 若仍回到同一 trap，把“恢复原目标”改为“真实目标扇区 h > h_free 才恢复”，
  让链一直走到绕出脊线。

## 5. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_chain/debug/a3de \
  dump_every:=200 dump_max:=12 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_chain/a3de.csv
```
