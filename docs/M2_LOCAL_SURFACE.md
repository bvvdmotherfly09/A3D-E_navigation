# M2：FAST-LIO 15 m 3D 图（M1）→ 2.5D 地面（M2）

> 日期：2026-12-06　分支：`feat/enu-b2`
> 目的：A3D/A3D-E 不再直接消费 FAST-LIO 的 3D 点云，而是消费一张从 M1 提炼出来的
> **15 m、单值、连贯、去噪后的 2.5D 地面**。M1 原样保留，继续服务 iEKF 与定位。

---

## 1. 为什么需要 M2

V2.1 在 concave 失败的直接原因不是“没有局部图”，而是 **A3D 的 1 m × 0.57 m cell
平面拟合不适合原始 3D 图**：

- 一个 cell 里可能同时有地面、墙面、屋檐、悬空点；
- 0.2 m 体素图在近场（0.6–1.6 m）只有 20 来个点，**一个偏离地面 0.2–0.3 m 的杂点
  就能把 SVD 平面拉出 20°+ 的假滚转**；
- `max_cell_height_range=0.45` 抓不到 0.25 m 的单点异常，MAD 二次拟合也会被已经
  倾斜的平面带偏；
- 任一已观测 cell 的 `ti=0` 会从该 cell 起截断整条 path，所以第一个 cell 坏掉就
  等于整条 path 消失。

V1.5 的 2.5D 图（0.15 m、每格一个高程、replace 而不是平均）不存在这个问题。
M2 就是把 V2 的输入恢复成 A3D 设计时假设的那种表示，同时保留 FAST-LIO 的位姿与
15 m 图。

---

## 2. 数据流

```text
/livox/* ──► FAST-LIO2 ──► M1: /lio/local_map (map, 15 m, 0.2 m voxel)
                 │                    │
                 │                    ├──► TF map→base_link（定位）
                 │                    └──► surface_builder
                 │                             │ M1 常驻内存
                 │                             ▼
                 │                      M2: 2.5D 地面栅格（0.2 m）
                 │                             │ /a3d/local_surface (enu)
                 ▼                             ▼
            enu_bridge ──► TF enu→map ──► A3D / A3D-E
```

- M1 不被修改；`surface_builder` 只读。
- M1 与 M2 同时存在于 `surface_builder` 进程：M1 是最新原始点云，M2 是最新
  `SurfaceResult`（栅格 + cell 中心点）。
- A3D 的 `local_map_topic` 从 `/enu/local_map` 切到 `/a3d/local_surface`；
  `map_frame=enu`、目标/逃逸/到达判定都不变。
- `use_surface_map:=false` 可一键回退到旧的 `/enu/local_map`。

---

## 3. M2 管线

实现：`src/a3d_nav/a3d_nav/surface_map.py`（纯 NumPy，无 ROS、无 scipy）。

| 步骤 | 做法 | 说明 |
| --- | --- | --- |
| S0 | 裁 15 m 球；可选相对机器人 z 带 ±3 m | 去掉远处/过高的屋顶 |
| S1 | 0.2 m 栅格，每格取 **最低点** | 同一格有地面+屋顶时，保留地面；垂直面不会成为“地面高度” |
| S2 | 3×3 **despike** | 与邻域中值差 >0.20 m 且邻域很平（std<0.12 m）的孤立格，用邻域中值替换 |
| S3 | 3×3 **中值平滑**（2 遍） | 中值不是均值：保留坡度、保留台阶跳变，只削掉体素图的细小 z 粗糙度；填充 7/8 邻域都有的单格空洞 |
| S4 | 8 邻域连通分量 | **不按坡度预切**：连续 45° 山坡必须保留，由 A3D 自己的 pitch/roll 门控判断；连通性只用于去掉碎片/悬空块 |
| S5 | 丢掉 <15 格的小分量 | 悬空碎片/噪声；机器人所在分量始终保留 |
| S6 | 输出 cell 中心 `(x,y,z)` | 1 m×0.57 m 的 A3D cell 约 15 个表面点 |

### 3.1 墙/台阶怎么处理

按“A3D 去空旷可通行区域”的口径：**M2 不注入墙点，也不人为保留垂直面**。

- 垂直墙面的点在同一 xy 格里会被“最低点”忽略；
- 墙两侧的地面都保留，因此 2.5D 面在台阶处自然出现高程跳变；
- A3D 的 1 m cell 跨在跳变上时，`max_cell_height_range`/坡度会把它截断，不需要
  M2 额外标记障碍；
- 屋檐/屋顶：如果同一格能看到地面，最低点就是地面，屋顶自动消失；如果完全看不到
  地面（屋檐遮挡），该格会被当成一块高位地面，通常因为与主地面不连通、或面积小，
  被 S5 删除；大面积的“无地面回波屋顶”会作为高位面保留（保守：A3D 会绕开而不是
  从下面穿过）。这是当前 2.5D 表示的已知边界。

### 3.2 遮挡为什么不放在 M2

DBSCAN 的遮挡截断是**视角相关**的：从当前视角被挡住的点，换个视角可能可见。
原文的 DBSCAN 本来就是在 SS-Map 的每条扇区走廊里做的。M2 只做与视角无关的
结构过滤；A3D 现有的 per-sector DBSCAN + `gap_threshold=0.4` 继续负责遮挡/断崖
截断。两者不重复。

---

## 4. 参数（`config/surface_params.yaml`）

| 参数 | 默认 | 说明 |
| --- | ---: | --- |
| `resolution` | 0.20 m | M2 格距；与 M1 体素一致 |
| `radius` | 15.0 m | 与 M1 同球 |
| `max_height_above_robot` | 3.0 m | 去掉高屋顶 |
| `max_depth_below_robot` | 3.0 m | 去掉地下/深坑杂点 |
| `despike_threshold` | 0.20 m | 孤立格判据 |
| `despike_std` | 0.12 m | 只在平坦邻域内 despike，避免削真台阶 |
| `smooth_passes` | 2 | 3×3 中值；**对 concave 失败快照最关键的一个参数** |
| `smooth_min_neighbours` | 7 | 只填 7/8 邻域都有的单格洞，不桥接 0.4 m 遮挡缝 |
| `connect_slope_deg` | 90° | 90=只做碎片连通，不预切陡坡 |
| `min_component_cells` | 15 | 小碎片阈值 |
| `keep_disconnected_components` | true | 保留台阶顶面等大分量，使跳变仍在 |
| `rate_hz` | 5.0 | 与 M1 同频 |

---

## 5. 离线验证（concave 失败快照）

在**同一份**失败 run 的 debug 快照上，只替换 A3D 输入为 M2，其余参数不变
（DBSCAN 开，`A3DParams` 取自快照）：

| 快照 | 原始 M1 | M2 |
| --- | --- | --- |
| snap00（t=25，正常） | 24 候选 / 129 cell，hmax 0.97 | **24 / 128，0.98** |
| snap01（t=54） | 24 / 106，0.93 | **24 / 114，0.95** |
| snap02（t=91，失败前） | **2 / 13，0.61** | **14 / 46，0.77** |
| snap03（t=159，LIO 已散） | 0 / 0 | 8 / 39，0.66 |

用真值 pose + 真实 heightmap 重建的理想地表在同一位置约 **9–12 条候选、hmax 0.74**；
M2 在 snap02 已经恢复到理想水平，snap03 的 8 条不能当作有效结果（LIO 已漂，图与
位姿不一致）。

单帧耗时（本机 4.3 GB VM）：M2 构建 13–21 ms（离线 3 k 点），A3D `evaluate`
11–28 ms；在线 M1 20–37 k 点时构建 50–220 ms，5 Hz 可跑。

---

## 6. 运行

```bash
# 默认 use_surface_map:=true
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=auto

# 回退旧链路
ros2 launch a3d_nav a3d_e_demo.launch.py ... use_surface_map:=false

# 只看 M2 状态
ros2 topic echo /a3d/surface_status
```

实验跑器（`runs/run_one.sh`）默认走 M2；回退时在 launch 参数里加
`use_surface_map:=false`。

---

## 7. 已知限制

1. **LIO 漂移/退化不在 M2 的修复范围**：M2 只能用 M1 已有的几何；如果 FAST-LIO
   在停死/原地转时 x/y 退化，M1 与当前位姿不一致，M2 也跟着错。
2. **无地面回波的大屋顶**：会作为高位面保留（保守阻挡），不会被删除；需要 3D
   语义/射线遮挡才能进一步区分。
3. **近场盲区**：仍受 LIO `blind=0.4 m` 和 A3D `r_min=0.6 m` 限制。
4. **M2 输入仍走 ENU 变换**：`surface_builder` 用最新 `T_enu_map` 把 M2 从 `map`
   变到 `enu`。若 `T` 在两次 M2 发布之间大跳，A3D 会有最多一个 M2 周期的错位；
   当前 5 Hz 下可接受，但应与 ENU 桥的原子时间戳一起观察。
5. **A3D 的 pose predictor**：本轮发现 `predict_max_correction=0.10` 会让
   predictor 在打滑/低 LIO 频率下追不上自己的漂移（concave 脊顶 perr 到 5 m），
   已改为 0（信任 ENU/LIO anchor，硬复位）。LIO 跳变由 `enu_bridge` 门控。

---

## 8. 在线验证（concave seed1，2026-12-06）

命令：

```bash
OUT=$PWD/runs/m2_test/concave/a3de_m2s1c
OUT_BASE=$PWD/runs/m2_test TRUTH_LOG=$OUT/truth.csv INSTANCE=2 \
  ./runs/run_one.sh concave a3de 600 m2s1c 1 auto 26 0
```

结果（手动在 156.5 s 停止；此时已连续 hold）：

| 项 | 值 |
| --- | ---: |
| A3D 终点位姿 | (14.21, 0.29) |
| 真值终点 | (14.35, 0.25) |
| **A3D 位姿误差** | **0.15 m** |
| 距目标 | 11.65 m |
| 路径长度 | 55.4 m |
| 状态 | STALLED / `D4: no candidate; hold` |
| M2 构建 | 35–128 ms（M1 22–34 k 点） |
| fr1 | 5–9 Hz |

时间线：

- 原 V2.1 在 (10.6, -0.6) 附近 `cells=0` 停死；本轮 A3D 在 t≈84 s 也短暂
  `cells=0`，但 M2 让它恢复，继续爬 ridge 西坡。
- t≈139 s 到达 (14.35, 0.25)，位姿误差仅 0.15 m；此时 144 个 cell 全部不可通行。
- t≈149 s 起，A3D-E 反复输出 `D4: no candidate; hold`：ESCAPE 的
  `allowed = candidates & h>=h_min` 为空，回退 `h>=h_min` 也为空，于是
  `_enter_escape` 只 hold，不产生虚拟点，也不倒车。

结论：**M2 输入层已经修好**——位姿与场在停死点之前都是健康的，机器人越过了
V2.1 的原始失败点。剩下的失败是 **A3D 的局部极小 + A3D-E 无候选兜底缺失**：
机器人沿唯一一条 20° 上坡爬进山坳，A3D 的上坡限 20°/下坡限 12° 使它无法原路
退下；全扇区 `h=0` 后 ESCAPE 没有可选点，只能 hold。

## 9. 下一步（不属于 M2）

1. **A3D-E 无候选倒车**（P2）：`cells=0` 持续 N 帧后，不再 hold，而是：
   沿最近走过的、已知可通行的路径反向退出；倒车时临时放宽下坡门控（例如允许
   20°，因为这是来时的上坡），退出到有候选的区域再恢复 NAVIGATE。
2. **可选的可逆性约束**：A3D 的候选只允许“上坡不超过下坡限”的 path，从源头
   避免爬进无法退出的坡；代价是损失部分爬坡能力。
3. **全局/长程路线**：M2 只解决局部图表达；ridge 这种局部极大需要 15 m 图上
   的粗路线或 A3D-E 的相位链，单靠 1 m cell 的力场无法预知山后的陡下坡。

---

## 10. A3D-E 全套模块在 M2 上的盲逃逸（2026-12-06）

M2 接好后，A3D-E 的输入自动变成 M2（`latest_map_world` 就是 `/a3d/local_surface`），
因此后侧点采样、SA、相位链、分级逃逸全部在 M2 上运行。但 concave 的陷阱点
`h=0、candidates=0`，原来的 `_enter_escape` 会直接 hold，逃逸状态机根本进不去。
本轮补了一个**盲逃逸**分支：

- `candidates & h>=h_min` 为空时，不再 hold；`allowed` 放开为全部扇区，
  `field_blind=True`，仍由原来的 SA/greedy 能量选一个后半球扇区；
- 新增 `_blind_aim()`：把 `theta` 指向该扇区/虚拟点，`v_ratio` 取
  `max(h_i, escape_min_v_ratio=0.25)`。这是唯一一处**故意绕过 A3D 稳定性门控**，
  因为车已经在陷阱里；虚拟点本身仍是在 M2 上按 `slope<=18°` 采的；
- 节点照常采样后侧虚拟点并 `set_virtual_point`；`apply_point` 在字段全 0 时也走
  `_blind_aim`，所以虚拟点/相位链/嵌套逃逸都能继续；
- `motion_command` 仍按原逻辑：VP 方位 >60° 先原地转，再低速前进；所以表现为
  “转身、沿来路/后侧点退出”，而不是硬顶墙。

新增参数 `escape_min_v_ratio`（`a3d_e_params.yaml`，默认 0.25）。

---

## 11. ENU 旋转-only ZUPT（2026-12-06）

盲逃逸第一次在线跑（`a3de_m2s1d`）出现了一个新问题：**逃逸确实把车从脊坡上带下来了**
（真值 x 14.35 → 10.50，t=110→170 s），但 FAST-LIO 在长时间原地转/低速掉头时
x/y 弱可观，LIO 积分出数米假平移；ENU EKF 跟着 LIO 增量走，出现
`E=18 → 4.8 → 13` 的摆动，A3D 在真值距目标 15 m 时以为只剩 3 m。

修复（`enu_bridge`）：

- 订阅 `/a3d/motion_setpoint`；
- `|v_cmd| < 0.03` 且 `|w_cmd| < 0.10` → 全 ZUPT：`dx=dy=dpsi=0`；
- `|v_cmd| < 0.03` 且 `|w_cmd| ≥ 0.10` → 只保留 `dpsi`，`dx=dy=0`（原地转）；
- 命令超过 0.5 s 未更新则退回原始 LIO 增量。

纯函数 `zupt_increment()` 在 `enu_kf.py`，带 3 个单测；参数
`zupt_enable/zupt_v_eps/zupt_w_eps/cmd_timeout` 在 launch 的 enu 节点里。
这样 ESCAPE 的原地转不再把假平移灌进 ENU；正常前进（|v|≥0.18）不受影响。

---

## 12. 在线结果：盲逃逸 + ZUPT（`a3de_m2s1e`，2026-12-06）

| 项 | 值 |
| --- | --- |
| 真值轨迹 | 陷阱 (14.35, 0.25) → 南侧 (9.48, −7.94) |
| 结果 | 未到达；t=235 s 手动停止，真值距目标 18.33 m |
| A3D−真值位姿误差 | 0.27 m（t=91）→ 1.58 m（t=235） |
| ESCAPE tick | 1431（first t=92，D2；last `restart`，level 1） |
| M2 输入 | 22.9 k → 3.6 k 点；输出 9.5 k → 0.96 k |
| 关键日志 | `fastlio: No Effective Points!`；`LIO jump rejected d=(-13,+9)` |

解释：

1. **盲逃逸生效**：真值显示车从脊坡 (14.35, 0.25) 退回凹口，再沿南侧走到
   (9.48, −7.94)，即它确实从“全 cell 不可通行”的陷阱里退出来了；
2. **ZUPT 生效**：整段 A3D−真值误差保持在 0.3–1.6 m；同一场景无 ZUPT 的
   `a3de_m2s1d` 在 t=152 已偏 7.6 m；
3. **新的瓶颈是 FAST-LIO 退化**：南坡上 `No Effective Points!` + 10–20 m 跳变，
   M1/M2 点云从 22.9 k 掉到 3.6 k，M2 输出不足 1 k，A3D 只能靠盲逃逸的
   `escape_min_v_ratio=0.25` 继续走；全局目标已不可靠。

因此 A3D-E on M2 的“能 ESCAPE”已经验证；要到达 26,0，下一步必须处理
FAST-LIO 无点/跳变，而不是继续改 M2 或逃逸层。

---

## 13. 关键帧可视化

数据：`runs/keyframe/concave/a3de_kf/`（short run，含 `m1m2/keyframe_*.npz`
与 `debug/snapshot_*.pkl`）。图中取 **keyframe t=131.0 s / snapshot t=134.8 s**：
A3D 处于 ESCAPE（`restart -> ESCAPE sector 12`），h>0 只剩 3/24，hmax=0.67；
M1=29112 点、M2=6783 点。

- `keyframe_3d_env.png`：concave 地形 + 真值轨迹 + M1 + M2 + 机器人/目标/虚拟点。
- `keyframe_a3d.png`：M2 顶视 + SS-Map 扇区、TFSH 极坐标、TFSI/cell 热图、A3D/E 状态。
- `keyframe_m1m2.png`：M1 与 M2 的 3D 对比 + 沿车头剖面（M1 的垂直结构 vs M2 的单值地面）。

`keyframe_approach_*` 是同一套图在 t=50.6 s（正常 NAVIGATE、hmax≈0.77）的对照。

![3D 环境](keyframe_3d_env.png)
![A3D 输出与状态](keyframe_a3d.png)
![M1 vs M2](keyframe_m1m2.png)

---

## 14. 南坡 LIO 丢点/跳变关键帧（复现）

原始 `a3de_m2s1e` 在南坡出现 `No Effective Points!` + 10–27 m LIO 跳变，但那次
没开 M1/M2 dump。为了出图，用调试参数 `force_vp`（默认 0，正常算法不启用）
把逃逸点序列强制为 `(8,1)→(8,-2)→(9,-6)→(10,-8)`，复现南侧路径：
`runs/keyframe/concave/a3de_south6/`。

| 项 | 值 |
| --- | ---: |
| 关键帧 | t=215.0 s（M1=36,600，M2=10,396） |
| A3D snapshot | t=206.6 s（pose 17.07, −10.00；truth 9.50, −7.22；**err 8.06 m**） |
| LIO raw（snapshot） | (35.93, −9.97)，与 A3D 相差 **18.86 m** |
| LIO raw（t=215） | (35.9, −10.0)，与 truth 相差 **26.6 m** |
| t=215 A3D ENU | (8.5, −6.2)，与 truth 相差 1.4 m（ENU 门控/重锚后的值） |
| M2 dump 间隔 | 195.2 → 215.0 s 无新关键帧（该时段 M1 无有效更新） |
| A3D/ESCAPE | NAVIGATE / ESCAPE（restart -> ESCAPE sector 11） |

图：`south_3d_env.png`（地形 + LIO raw 的 26.6 m 跳变 + M1/M2 + truth）、
`south_a3d.png`（snapshot 206.6 的 SS-Map/TFSH/TFSI/状态，含 truth 与 LIO raw 误差）、
`south_m1m2.png`（t=215 的 M1/M2 + 剖面）。

注意：这次复现的是 **26.6 m 跳变**；`No Effective Points!` 日志在原始
`a3de_m2s1e` 中更明显。两次都说明：A3D 的位姿在 ENU 门控前可偏 8–19 m，
M2 与 A3D 场都建立在漂移后的 LIO 图上，这是 P1 需要处理的层。
