# 五地形 / 多任务 A3D-E 消融

## 1. 第五个地形：内凹陷阱

`heightmap_concave.png` 由以下 Gaussian 脊线叠加生成（4 m 高，160 m 见方）：

- 背墙：x=18，y=-5/0/5，H=1.6/1.8/1.6，σ=1.8 m；
- 两侧墙：x=12..16，y=±5，H=1.4–1.5，σ=1.6 m；
- 开口朝向出生点（x=12），目标在背墙外（x=26/32）；
- (70,70) 远峰 H=3.0，仅用于 Gazebo heightmap 碰撞稳定，不在导航区。

世界：`src/ugv_gazebo/worlds/a3d_concave.sdf`。

![concave terrain](figures/terrain_concave.png)

## 2. 任务

`tasks.json` 共 **8 个任务 × 2 算法**：

| 任务 | 地形 | 目标 | 跨度 | 说明 |
| --- | --- | ---: | --- | --- |
| course_22 | a3d_course | 22 m | 基准 | 主场景 |
| course_32 | a3d_course | 32 m | **长** | 第一个 SDF 长距 |
| course_42 | a3d_course | 42 m | **长** | 第一个 SDF 长距 |
| rolling_26 | rolling | 26 m | 基准 | 起伏 |
| valley_32 | valley | 32 m | 基准 | 走廊 |
| slalom_28 | slalom | 28 m | 基准 | 交替丘 |
| concave_26 | concave | 26 m | 基准 | 内凹陷阱 |
| concave_32 | concave | 32 m | **长** | 内凹陷阱长距 |

A3D-E 默认 `escape_selector=sa`；A3D 使用独立 `a3d_demo`。所有任务：
`control_mode=direct`、`v_max=0.28`、`startup_spin=false`、`spawn_z=0.65`。

## 3. 运行

```bash
source install/setup.bash
python3 docs/thesis/ablation/run_ablation.py --dry-run
python3 docs/thesis/ablation/run_ablation.py
# 只跑一个任务
python3 docs/thesis/ablation/run_ablation.py --only course_22
```

数据：`data/<task>/<a3d|a3de>.csv` + `.log` + `escape.csv`。
3D 路径图：

```bash
python3 docs/thesis/ablation/make_path3d.py
# -> figures/path3d_<task>_<algo>.png
```

## 4. 当前执行状态（重要）

**headless 修正（2026-11-10）**：

`sim.launch.py` 的 `headless:=true` 不再附加 `--headless-rendering`，只使用
`gz sim -s`（server-only，无 Gazebo GUI）。此前 `--headless-rendering` 走 EGL，
在本机报 `OpenGL 3.3 is not supported`；去掉后 server 通过现有 X/GLX 创建离屏
传感器上下文，course 30 s 探针已正常输出 A3D 数据（proc 25–39 ms）。

`--gui` 仅作为旧路径保留，默认应使用 `headless:=true`；不要并行启动多个 Gazebo。

**已产生的数据（2026-11-10）**：

- `data/course_22/a3d.csv`：221.3 s，最终 15.24 m / 目标 22 m，**未到达**（早期 GUI
  慢速 + 路径门控）；仅此一条有效基线；
- A3D-E `course_22` 和 `concave_26/32` 尚未在 headless 下重跑；
- 不要把这一个部分 CSV 当作完整消融。

**concave 探针**：headless 可启动，但 concave 初始 `map≈1177`、`h≈0`、A3D 停住；
这是第五地形/生成位置的独立问题，留到下一步定位，不是 headless 启动问题。

## 5. 消融对照

- `a3d`：`a3d_demo.launch.py`；
- `a3d_e`：`a3d_e_demo.launch.py escape_selector=sa`；
- 可追加 `greedy/random/off` 作为 E2 的二、三、四组基线；`off` 与 A3D 等价但
  仍走 A3D-E 节点代码路径，正式结果建议用独立 A3D launch。
