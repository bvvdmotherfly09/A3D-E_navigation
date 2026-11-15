# concave_26_chain10：相位阈值 10° 的侧面 waypoint 链

> 在 `concave_26_chain`（2°）基础上把 `phase_stop_deg` 提到 **10°**，
> `chain_step_deg=2°`、`max_escape_time=240 s`、`chain_max_points=10`。
> 结果：**链成功走出 3 个同侧点、相位 13.2° ≥10° 后才恢复原目标**；
> 但 13.2° 仍不足以绕过脊线左端（约需 27°），机器人随后在 x≈11.4 m 再次触发 D4。

## 1. 结果

| | 值 |
| --- | ---: |
| 最近目标距离 | **14.64 m** @353.1 s |
| 最大 x / y 范围 | 11.37 m / −0.08…**6.25 m** |
| 终点 | (9.89, 0.96)，16.14 m |
| 逃逸 1 | D4 → (-0.15,1.80) → (6.60,2.70) → (-0.45,6.45) → **chain phase 13.2° ≥10°**，恢复原目标 |
| 逃逸 2 | D4 → (3.75,4.50) → (7.35,4.50) → (12.60,3.45) → 520 s 运行截断（链未完成） |

![phase](../../figures/chain10/phase_a3de.png)

![path](../../figures/chain10/path3d_a3de.png)

## 2. 关键几何：13.2° 还不够

- A≈(11.4, 0.5)，G=(26,0)：`phase(A)≈180°`；
- 机器人链到 (-0.45, 6.45)，`phase≈166.8°`，差值 **13.2°**，达到 10° 阈值；
- 但脊线左端在 (10, 8) 附近，`phase(10,8)=atan2(8,-16)≈153.4°`，
  相对 A 需要 **≈27°** 才能到脊线外侧；
- 因此机器人恢复原目标后又朝墙走，在 x≈11.4 m 再次触发 D4，落回同一 trap 盆。

## 3. 建议

1. 把 `phase_stop_deg` 提到 **30°**（覆盖脊线左端的 27°），`chain_max_points` 提到
   15–20，`max_escape_time` 300 s；
2. 若 30° 仍回到同一 trap，把退出条件改成“**真实目标扇区 h > h_free 才恢复**”，
   让链一直走到绕出脊线；
3. 链步长 2° 目前可行（3 点走到 13.2°），到 30° 预计 5–8 个点、约 150–250 s，
   需要把 `max_escape_time` 相应放宽。

## 4. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_chain10/debug/a3de \
  dump_every:=200 dump_max:=16 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_chain10/a3de.csv
```
