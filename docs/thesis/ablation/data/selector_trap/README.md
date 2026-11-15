# selector_trap：E2 四组消融 + V1.2 点链（a3d_trap.sdf）

> 场景：`a3d_trap.sdf`，正对陡丘（丘顶约 x=15, y=0，高约 3.5 m），
> goal (22, 0)，`spawn_z=2.4`，真值里程计 `/odom_true`，20/12/10 稳定域，
> SSLAM 距离窗口 10 m。
>
> 四组按开题 E2 设计：**①A3D 原版 ②+贪心虚拟目标 ③+随机逃逸 ④+SA**。
> 为让差异只来自虚拟目标选择，②③④ 关闭 V1.2 点链（`rear_point=false`），
> 走扇区逃逸；另加 **⑤A3D-E V1.2**（侧向 + 切向 + 目标扇区自由点链）作对照。

## 1. 结果

| 组 | 路径 [m] | 终点误差 [m] | 状态 | 仿真时间 [s] |
| --- | ---: | ---: | --- | ---: |
| ① A3D 原版 | 3.8 | **18.39** | **FAILED** | 176.8 |
| ② + greedy 虚拟目标 | 33.3 | 34.12 | STALLED | 367.5 |
| ③ + random 逃逸 | 24.5 | 20.56 | STALLED | 370.3 |
| ④ + SA（扇区） | 36.0 | 35.72 | STALLED | 350.7 |
| **⑤ A3D-E V1.2（点链）** | **46.8** | **0.36** | **ARRIVED** | 448.2 |

- A3D 在陡丘前 3.6 m 处合力塌缩/看门狗 FAILED（18.39 m）；
- ②③④ 的扇区逃逸都退到 20–36 m 外并 300 s 超时 ABORT，**没有回到目标**；
- ⑤ V1.2 点链：D3 → 虚拟点 (-0.75,−0.30) → (0.00,−10.95)，相位 **30.7° ≥30°**
  且目标扇区 free → 恢复原目标 → 绕过丘体南侧，**0.358 m 到达**（首次 ≤0.5 m
  在 297.4 s）。

## 2. 论文支撑图（`figures/selector_trap/`）

| 图 | 文件 |
| --- | --- |
| 五组轨迹对比 + 结果表 | `comparison.png` |
| 各组 3D 路径（真值） | `path3d_a3d.png`、`path3d_greedy.png`、`path3d_random.png`、`path3d_sa.png`、`path3d_v12.png` |
| 各组 TFSH/TFSF 热力图 + 极坐标 | `tfsf_a3d.png`、`tfsf_greedy.png`、`tfsf_random.png`、`tfsf_sa.png`、`tfsf_v12.png` |
| 各组 SSLAM（单帧 vs 融合） | `slam_a3d.png`、`slam_greedy.png`、`slam_random.png`、`slam_sa.png`、`slam_v12.png` |
| 各组 CELL 吸引力 λ·TI | `cell_a3d.png`、`cell_greedy.png`、`cell_random.png`、`cell_sa.png`、`cell_v12.png` |
| 虚拟目标极坐标（A3D-E） | `virtual_greedy.png`、`virtual_random.png`、`virtual_sa.png`、`virtual_v12.png` |

![comparison](../../figures/selector_trap/comparison.png)

![v12 path](../../figures/selector_trap/path3d_v12.png)

## 3. 结论

- 正对陡丘这类“合力塌缩 + 高坡”trap，**只换虚拟扇区选择器（greedy/random/SA）
  不够**：三组都退到远处超时，SA 也不优于 greedy/random；
- V1.2 的“侧向选择 + 切向取点 + 相位 30° + 目标扇区自由”点链能真正绕过丘体，
  0.36 m 到达；
- 因此论文的 A3D-E 应表述为“虚拟目标点生成 + 同侧相位链 + 目标扇区自由退出”，
  而不仅是“SA 选扇区”。E2 的 SA 对照用于说明仅靠扇区选择器的局限。

## 4. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash

# A3D 基线
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0 v_max:=0.28 spawn_z:=2.4 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false \
  log_csv:=$PWD/docs/thesis/ablation/data/selector_trap/a3d.csv

# ②③④ 扇区组：先把 install 里的 a3d_e_params.yaml 改为对应 selector，
#       并把 rear_point 置 false（节点专属参数段优先于 launch 字典）
# ⑤ V1.2：a3d_e_params.yaml 的 escape_selector: sa、rear_point: true
bash docs/thesis/ablation/run_selector_trap.sh   # ②③④
```

> **参数优先级注意**：`a3d_e_params.yaml` 的 `a3d_e_node` 专属段会覆盖
> `ros2 launch ... escape_selector:=...` 的参数字典。做选择器消融时必须直接改
> install 里的 YAML（`install/a3d_nav/share/a3d_nav/config/a3d_e_params.yaml`），
> 否则节点仍按 YAML 的 `sa` 运行。
