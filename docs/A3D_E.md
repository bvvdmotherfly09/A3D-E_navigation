# A3D-E 脱困扩展（V1.0 原型）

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
NAVIGATE --D1/D2/D3/D4--> ESCAPE --goal-free/progress--> NAVIGATE
                                  \--Tmax--> ABORT
NAVIGATE --dG<=R_arr--> ARRIVED
```

| 判据 | 实现 |
| --- | --- |
| D1 合力塌缩 | `v_R < 0.05` 持续 3 s |
| D2 位置停滞 | 10 s 窗口累计位移 < 0.5 m |
| D3 航向振荡 | 10 s 内相邻航向变化 >90° 次数 ≥3 |
| D4 前向自由空间塌缩 | 目标半周平均 `h < 0.25` 持续 1 s |

触发后进入 ESCAPE，虚拟目标取 `h_i>=0.20` 且可通行的扇区；SA 能量：

```
E(i) = -( w_h h_i + w_goal cos(β_i-β_G) + w_fail c_i + w_stab m_i )
```

- `c_i=1-min(1,n_i/3)`：逃逸失败记忆，抑制反复绕圈；
- `m_i`：沿径向 cell 的最小稳定性裕度；
- `h_i` 只取一次，避免 TFSF 已用 `h²` 后再次平方；
- SA：K=40、γ=0.90、p0=0.80，T0 按随机邻域能量差自适应，连续若干步无改进提前收敛；
- 候选集是 A3D 已有的离散扇区，无连续空间采样。

## 3. 退出与安全

- 真实目标扇区 ±2 邻域的 `h` 全大于 `h_free=0.30` 持续 2 s，**且有距离进展**
  （比进入 ESCAPE 时近 0.2 m）→ 回到 NAVIGATE；
- ESCAPE 每 5 s 可按当前 h/失败记忆重新选虚拟扇区；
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

- 单元测试：D1 触发、D4 触发、SA/贪心候选、off 恒等、new-low 退出、超时 ABORT；
- Gazebo `a3d_trap.sdf` smoke：D4/D3 已能触发 ESCAPE 并改写虚拟扇区，A3D-E 状态
  与 `/a3d_e/status`、escape CSV 已落盘；
- **尚未完成**：陡丘 trap 中完整绕行到目标（A3D 路径门控使可选虚拟扇区受限）——
  这属于 E2 参数/场景标定，不是接入层问题；
- 简化：
  * D2 默认关闭（仿真 GUI 慢速会误触发）；实车带电流反馈时再启用并做机械卡阻区分；
  * D4 暂用前向平均 h，未启用熵/后向峰值判据；
  * 退出要求距离进展，避免“局部 h 看似自由”导致过早退出。
