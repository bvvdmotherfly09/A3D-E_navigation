# concave_26_tangent：切向虚拟目标点（角度效率优先）

> 本轮把链上选点从“小相位步”改为**切向优先**：对每个候选点算
> `score = |d·t̂| / |d|`（`t̂` 是绕 G 的切向，`d` 是机器人到候选点的位移），
> 0 = 纯径向、1 = 纯切向；同侧 + 相位进展满足后取评分最高者。
> 首点也在“最切向的 25%”里随机。

## 1. 效果：角度效率明显提高

| | 30° 非切向（chain30） | 30° 切向（tangent） |
| --- | ---: | ---: |
| 链点数 | 8 | **2** |
| 链终止相位 | 30.9° | **38.6°** |
| 路径长度 | 70.3 m | **55.7 m** |
| 结果 | **0.353 m ARRIVED（右侧）** | 16.23 m STALLED（左侧） |

- 同样 30° 阈值，切向选点只用 **2 个点**就走完 38.6°，链里程大幅缩短；
- 但这一轮随机首点落在**左侧**，链终点 (8.40, 15.00) 离脊线更近；恢复原目标后
  A3D 在 (13.8, 10.7) 又切入脊线，第二次 ESCAPE 超时 ABORT，没有到达。

![phase](../../figures/tangent/phase_a3de.png)

![path](../../figures/tangent/path3d_a3de.png)

## 2. 说明：切向解决“角度浪费”，不解决“往哪一侧绕”

- 切向评分让每米里程换来的相位角最大，径向来回被抑制——这一点已经达到；
- 但它对**侧向/路线可行性**没有约束：左侧链终点在 y≈15，恢复目标后 A3D 仍会
  朝 G 方向切进脊线；右侧链终点在 y≈−16 时则能绕过右端；
- 因此下一步需要“侧向选择”或“链不提前结束”：
  1. 在首点选择时比较两侧的自由空间/绕行余量（选外侧更开阔的一侧）；
  2. 或把退出条件改成“真实目标扇区 h > h_free 才恢复”，让切向链继续沿同一侧
     走到目标扇区真正打开；
  3. 或对 A3D 的临时目标加一个“先沿切线走到脊线端部”的中间点。

## 3. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_tangent/debug/a3de \
  dump_every:=200 dump_max:=20 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_tangent/a3de.csv
```
