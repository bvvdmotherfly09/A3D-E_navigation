# 履带式地面机器人 Gazebo 仿真与 A3D-E 导航

> **V3 部署归档（2026-12-09）：`v3.1-deploy-ready`**。V1.5 2.5D 局部图 +
> P0 零偏补偿航向 + 低频 GNSS ENU，**不引入 LIO**；A3D/A3D-E 直接在 ENU
> 规划。`a3de_deploy` 已由 V2 替换为 V3（`a3de_odom` + V1.5 source，
> preflight/bench 同步更新）。设计见
> **[docs/V3_GNSS_LOCALIZATION.md](docs/V3_GNSS_LOCALIZATION.md)**，上车步骤见
> **[src/a3de_deploy/README.md](src/a3de_deploy/README.md)**。
>
> 仓库采用 **HOSTCOMPUTER / SLAVECOMPUTER / INTEGRATION** 三分支模型；
> V1.0–V1.5 是上位机主线，V2 是并行尝试，V3 继承 V1.5。分支与版本树见
> **[ARCHITECTURE.md](ARCHITECTURE.md)**。
>
> V2 线交付 `v2.1-deploy-ready`（V1.5 + V2 双源 A/B）仍保留；其说明见
> **[docs/DELIVERY_V2.1.md](docs/DELIVERY_V2.1.md)**。它是 V2 线的归档，
> **不是 V3 的父版本**。
>
> 当前分支 `HOSTCOMPUTER`：`source:=localmap_v15` 走 V1.5 的 `/odom` + IMU +
> 2.5D `LocalMap`（`localmap_frame:=odom|enu`），`source:=fastlio_m2` 走
> FAST-LIO2 + M1→M2 + ENU。同条件 A/B（1 m GNSS、1 m 到达、16 Hz、scan off）
> 见 **§0** 与 **[docs/COMPARE_RESULTS.md](docs/COMPARE_RESULTS.md)**。

ROS 2 **Lyrical** + Gazebo **Jetty**（gz-sim 10.5）下的履带差速地面机器人仿真，
包含 **Livox Mid-360 激光雷达 + 雷达内置 IMU + GNSS** 三类虚拟传感器，以及
160 m × 160 m 的起伏地形。

## 0. A3D-E 项目大版本总览（2026-12）

> 本节把当前 `HOSTCOMPUTER` 上的代码、git tag 与仿真数据放在一起做跨版本总结。
> 单版本细节仍在 `docs/` 下；同条件 A/B 的原始汇总见
> [runs/compare/summary.csv](runs/compare/summary.csv)。
> **口径警告**：V1.2–V1.6、V2、统一 A/B 的世界、GNSS 误差、到达阈值、
> scan 开关不同，跨行数字只用于看趋势；同一行才是同口径。
> 版本血缘（V2 并行、V3 继承 V1.5）以 **[ARCHITECTURE.md](ARCHITECTURE.md)** 为准。

### 0.1 一句话结论

1. **算法层在 V1.5 达到可用稳定度**：4 世界 × 3 seeds **12/12**（A3D 基线 2/4）；
   V1.6 扩到 6 世界 × 2 任务 × 4 次，**44/48（92%）**（A3D 40/48）。
   收益集中在死路/凹腔（pocket 4/8→8/8、boulder 7/8→8/8），
   开阔场景与 A3D 同速；**偏置窄门 gate 是短板**（5/8→4/8）。
2. **V2 的瓶颈在定位/局部图，不在 A3D-E**：同一 A3D-E、1 m GNSS、1 m 到达下，
   concave **S15 2/3 规划到达（1/3 严格真值）vs S2 0/3**；
   平地/坡面短任务 S15 **7/7**、S2 **5/7**。
3. **开销**：V1.5 链路轻——A3D 单帧 **28.9 ms** 中位（P95 40.4，20 Hz），
   无 LIO/M2/ENU 额外进程；V2 整机 **3.2–3.5 个核**、RTF 0.96–0.98，
   A3D-E 92–94%（单核百分比），FAST-LIO 24–27%，M2 35–128 ms @5 Hz，
   整机 PSS 约 809 MB，LIO 内存 **+10–13 MB/min**、A3D-E **+5 MB/min**。
4. **稳定性**：V1.5/V1.6 的失败主要是“窄门/绕行策略”，不是位姿；
   V2 的 concave 失败首先是 **3D 图场表达**（垂直墙面让 `h=0`、`cells=0`），
   停死后才触发 FAST-LIO x/y 退化；ENU 重锚只改 E/N，不修复 M1/M2。
   **不要把 V2 的坡面失败归因于 A3D-E 逃逸层。**
5. **推荐**：V3（`localmap_v15` + `localmap_frame=enu` + `yaw_source=fused`）
   作为无 LIO 的 ENU 基线；平地/短程仍可用 V2 `fastlio_m2`；坡面/凹腔/长程
   优先 V3/V1.5，再跑 2 km 现场。V3 设计与测试见
   [`docs/V3_GNSS_LOCALIZATION.md`](docs/V3_GNSS_LOCALIZATION.md)。

### 0.2 版本谱系与各版本要点

**主线是 V1.0 → V1.5；V2 是并行尝试，V3 继承 V1.5。** 下图是算法/代码血缘，
不是 git 提交先后；完整分支说明见 [ARCHITECTURE.md](ARCHITECTURE.md)。

```text
V1.0 A3D-E 原型 (11-09)
  └─ V1.1 多帧 2.5D 局部图 (11 月初, 感知层)
       └─ V1.2 真值里程计 / 10 m SSLAM / 侧向链 (11-15)
            ├─ V1.2.1/1.2.2 D4、虚拟点、包络修正
            └─ V1.3 分级逃逸 + 自动出生高度 (11-17)
                 └─ V1.4 节点级 360° scan + 绕圈兜底 (11-17)
                      └─ V1.5 参数键修复 + 转向增益 + 可复现编排 (11-17)
                           │  ★ 主线算法基线
                           ├─ V1.6 6 世界户外评测集 (11-22, 代码仍 V1.5)
                           │
                           ├─ V2 并行尝试 (11-30): FAST-LIO2 iEKF + 15 m 3D M1
                           │    └─ V2.0-deploy-ready (12-02)
                           │         └─ V2.1 ENU B2 + M2 (12-04/06)
                           │              └─ v2.1-deploy-ready (12-09, V2 线交付)
                           │
                           └─ V3 继承 V1.5 (12-09): 2.5D LocalMap + P0 + GNSS ENU
                                ├─ v3.0 (12-09)
                                └─ v3.1-deploy-ready (12-09, a3de_deploy V3)
```

读法：

- **V1.0–V1.5 是主版本**，V1.5 是算法基线；V1.6 只是评测集，不是新算法。
- **V2 从 V1.5 分出**，换掉定位/局部图（FAST-LIO2 + M1/M2），是并行尝试；
  它没有进入 V1 主线。
- **V3 从 V1.5 分出**，保留 2.5D `LocalMap` 与 `/odom`+IMU，只加 P0 航向和
  低频 GNSS ENU，**不启动 LIO**。
- `v2.1-deploy-ready` 是 V2 线的交付归档，同时打包 `localmap_v15` 源做 A/B；
  它不是 V3 的父版本。git 提交图上 V3 接在它之后，只是为了保持
  A3D/A3D-E 只有一份代码。

| 版本 | 时间 | 定位/局部图 | A3D-E 关键点 | 代表结果 |
| --- | --- | --- | --- | --- |
| **V1.0** | 11-09 | 2.5D LocalMap（早期） | D1–D4、虚拟扇区、SA | trap 可逃逸；concave 到凹口后 ABORT |
| **V1.1** | 11 月初 | 多帧 2.5D（0.15 m / R15 / 时间窗） | —（感知层） | 遮挡有效 cell 40→70–100/140 |
| **V1.2** | 11-15 | `/odom_true` 可切；10 m SSLAM | 侧向链 30°、切向、侧选、目标扇区自由 | concave 0.361 m / 57.5 m |
| **V1.3** | 11-17 | 自动出生高度 | L1→L2→restart 分级逃逸 | concave 1/3；trap 3/3 |
| **V1.4** | 11-17 | 节点级 360° scan | scan + 绕圈兜底 | concave 3/3；trap 2/3 |
| **V1.5** | 11-17 | 参数键 `/**`；转向 1.0 | 固定口径、可复现编排 | 4 世界 12/12 vs A3D 2/4 |
| **V1.6** | 11-22 | 代码同 V1.5 | 评测集（6 世界 × 2 任务 × 4 次） | 44/48 vs 40/48 |
| **V2** | 11-30 | FAST-LIO2 + 15 m 3D | 消费 M1；fr1/fr2 | field/slalom 到达；concave 0/3 |
| **V2.0-deploy** | 12-02 | 同上 | 串口、preflight、correction cap | 故障注入三组全到达 |
| **V2.1 / M2** | 12-04/06 | ENU + M1→M2 2.5D | 盲逃逸、ZUPT、close-goal、goal-side | waypoint 4.70 m；统一 concave 0/3 |
| **v2.1-deploy-ready** | 12-09 | 统一两源 + P0 yaw | ZARU、零偏补偿、按场景选源 | 交付说明见 [docs/DELIVERY_V2.1.md](docs/DELIVERY_V2.1.md) |
| **v3.0** | 12-09 | V1.5 2.5D + GNSS ENU | 1 Hz 中值/门控 GNSS、无 LIO | 规划 12/13；见 [docs/V3_GNSS_LOCALIZATION.md](docs/V3_GNSS_LOCALIZATION.md) |
| **v3.1-deploy-ready** | 12-09 | 同上 + `a3de_deploy` V3 | 指令+陀螺 odom、preflight/bench 重写 | 122 tests；实车 2 km 待跑 |

**V1.0/V1.1（原型与感知层）**：V1.0 把 A3D-E 定为 A3D 的唯一 planning hook，
加入 D1–D4、虚拟目标扇区与 SA 选点；trap 能触发逃逸，但 concave 会退到凹口后 ABORT。
V1.1 不是 A3D-E 版本，而是把单帧图换成多帧 2.5D `LocalMap`（0.15 m、R=15 m、
时间/距离窗），填环间空隙与后向盲区；这是 V1.2 能稳定复跑的前提。

**V1.2（侧向绕行成型）**：加入真值里程计可切换、实车稳定域 20°/12°/10°、
SSLAM 10 m 距离窗；A3D-E 用“侧向 waypoint 链 + 相位终止 30° + 切向取点 +
侧向选择 + 目标扇区自由退出”，concave 单次 **0.361 m / 57.5 m** 到达。
V1.2.1/1.2.2 修 D4 前向塌缩、虚拟点 0°/180°、goal envelope；trap 一次 ESCAPE 后
**0.42 m**。但三 seed 复跑 concave 仍只有 **1/3**，随机性很大。

**V1.3/V1.4（执行层稳定化）**：V1.3 加自动出生高度与 L1→L2→restart 分级逃逸：
concave **1/3**、trap **3/3**。V1.4 加节点级 360° scan（启动/每次 ESCAPE 前）与
绕圈兜底：concave **3/3**（465/564/534 s，末端 0.35–0.48 m），trap 反而 **2/3**
（scan 让 seed1 链相位只到 25.5° 后 ABORT）。代价是每条逃逸多约 9 s 扫描，
到达时间比 V1.3 长 40–140 s，路径 47–74 m。

**V1.5（当前算法基线）**：修三件“让实验可信”的事——
① `a3d_e_params.yaml` 的键从 `a3d_e_node:` 改为 `/**`，此前 `escape_selector`、
`rear_point`、`escape_csv` 等被静默忽略（46 个归档 run 没有 escape CSV）；
② 转向增益 `steering_efficiency 0.5→1.0`，实测偏航从指令的 **2.00×** 修到 **1.00×**，
emulator 不再每条 V 先写零；
③ 固定口径 runner + 中途快照 + 报告生成。
最终 4 世界 × 3 seeds **12/12**（A3D 2/4）：valley 178–181 s、concave 377–645 s、
slalom 187–189 s、trap 347–508 s，末端 0.33–0.45 m。
**V1.5 之前的所有到达率/耗时不可直接对比。**

**V1.6（评测集，不是新算法）**：6 张户外障碍图 × 2 任务 × 2 臂 × 4 次 = 96 组，
代码仍是 V1.5。A3D-E **44/48（92%）** vs A3D **40/48（83%）**；
开阔场景同速（field 75/76 s、corridor 84/83 s、slalom3 85/85 s），
死路 pocket **4/8→8/8**（A3D-E 平均 264 s），boulder A **3/4→4/4**（末端 1.93→0.33 m）；
**偏置窄门 gate 5/8→4/8**，A3D-E 的 wall-follow 会把车带离门口；
gate t1 的 4 次在截断前一直 wall-follow、从未 ESCAPE，加时间不改变结论，按失败计。

**V2 / V2.1（并行尝试：定位与局部图替换）**：V2 从 V1.5 分出，用 FAST-LIO2 iEKF
取代 `/odom` twist + IMU yaw + 高度 ICP，用 15 m 3D `M1` 取代 2.5D `LocalMap`；
V2.0-deploy-ready 加 fr1/fr2 位姿解耦、串口链路、preflight、correction cap，
故障注入三组（理想/扰动/标定预测）全部 ARRIVED（ATE 0.56–0.70 m，预测误差
2.0–2.4 cm）。V2.1 加 ENU B2（1 Hz 门控 GNSS + `[E,N,ψ]` EKF）与 M2
（M1→0.2 m 2.5D 地面）。M2 修好了“垂直墙面让 A3D `h=0`”的场表达，
但没修 FAST-LIO 在停死/原地转时的 x/y 退化；盲逃逸 + ZUPT 能把车退出陷阱，
仍不能稳定到达脊后目标。统一实现还修了 M1 停更时 `surface_builder` 提前
return、M2 冻结导致 A3D `map_timeout` 停摆的问题：现在 M1 stale 时继续重发
缓存 M2。注意：`v2.0-deploy-ready` tag 是 ENU/M2 **之前**的部署硬化版；
ENU/M2 在 `v2.1-deploy-ready` 之前的 V2 源提交中，该 tag 是 V2 线归档，
**不是 V3 的父版本**。

**V3（继承 V1.5，不是 V2 的继任者）**：V3 保留 V1.5 的 `/odom` + IMU +
0.15 m 2.5D `LocalMap`，只加两件事：① P0 航向（ZARU + 零偏补偿，
`yaw_source=fused`），② 低频 GNSS ENU（`[E,N,ψ]` EKF、1 Hz 中值/门控更新，
`enu->odom`）。它**不启动 FAST-LIO/M1/M2**，A3D/A3D-E 直接在 ENU 规划。
同条件仿真（1 m GNSS、1 m 到达）规划 **12/13**、严格真值 **9/13**；
失败集中在 slalom 末端 1.14–1.24 m 与 concave seed1 STALLED，主因是
1 m GNSS 绝对误差和 2 km 现场尚未验收。设计与参数见
[docs/V3_GNSS_LOCALIZATION.md](docs/V3_GNSS_LOCALIZATION.md)。

### 0.3 性能与开销

先给结论：**V1.5 轻，V2 重；V2 的算法大头仍是 A3D 的 20 Hz 重规划，不是 LIO。**

| 项目 | V1.2–V1.5（localmap/odom） | V2（FAST-LIO2 + M2 + ENU） |
| --- | --- | --- |
| 定位 | `/odom` twist + IMU yaw + 高度 ICP | FAST-LIO2 iEKF |
| 局部图 | 0.15 m 2.5D，R=15 m，10 m 距离窗 | M1 15 m 3D（0.2 m）；M2 0.2 m 2.5D |
| A3D 输入 | 6 m 融合点云 | 6 m M2 |
| A3D 单帧 | **28.9 ms** 中位，P95 40.4，20 Hz（V1.5；V1.2 早期 40–70） | **40–52 ms**，P95 53–66；course 掉到 **16.5 Hz** |
| 额外进程 | 无（LocalMap 在节点内） | `fast_lio` 24–27%；`surface_builder` 35–128 ms @5 Hz；`enu_bridge` |
| 整机 | 未单独 profile；8 核 / 3.3 GB | **323–346%**（8 核，即 3.2–3.5 核），RTF 0.96–0.98 |
| 内存 | 未单独 profile | PSS **809 MB** / RSS **1.09 GB**；LIO +10–13 MB/min、A3D-E +5 MB/min |
| 360° scan | **8.9 s/次**（V1.4/V1.5） | **16.2 s/次** @0.6（scan bench） |

读法：

- 表中的 323–346% 是“单核百分比”之和；A3D-E 92–94% 指**一个核的 92–94%**，
  不是整机 92%。分块：Gazebo 25%、A3D 28%、控制链 25%、LIO 7%。
- V2 的 `fast_lio` 只占 24–27%，但 `surface_builder` + ENU + M2 的数据搬运
  另算；M2 单项 35–128 ms @5 Hz，完整 V2+M2 还没有重做整机 profile。
- 仿真控制链（`lower_bridge` 36% + `lower_emulator` 45%）是仿真专用开销，
  实车不背这 81%。
- V1.5 没有 LIO 的 ikd-Tree 无界增长；V2 的 LIO 内存 **+10–13 MB/min**
  （约 0.6–0.8 GB/h），4 GB 机器长跑是真实风险。
- A3D-E 状态机本身开销可忽略；它的代价在**任务时间/路径**：
  V1.4 的 concave/trap 绕行 47–74 m，scan 每次约 +9 s；V2 scan 约 +16 s。

> 上述整机/内存数据来自 **M2 之前**的 V2 链路（`Host_Computer_fastlio @970f1ec`，
> 2026-12-01，8 核 / 4.3 GB VM）；M2 单项耗时另列，完整 V2+M2 未重做整机 profile。

### 0.4 任务性能（仿真）

**V1.x（localmap/odom）**

| 测试集 | 条件 | 成功率 | 时间（仿真） | 末端误差 | 备注 |
| --- | --- | --- | ---: | ---: | --- |
| V1.2 concave 单次 | 0.5 m 到达 | 1/1 | — | 0.361 m | 路径 57.5 m |
| V1.2.x 3 seeds | 0.5 m | concave 1/3；trap 3/3 | trap 292–329；concave 390 | 0.32–0.49 | scan off |
| V1.3 | 0.5 m | concave 1/3；trap 3/3 | 390；292–329 | 0.49；0.32–0.46 | 分级逃逸 |
| V1.4 | 0.5 m | concave 3/3；trap 2/3 | 465/564/534；348–368 | 0.35–0.48；0.34 | scan on；绕行 47–74 m |
| V1.5 | 0.5 m；`/odom_true`；scan on | **12/12**；A3D 2/4 | valley 178–181；concave 377–645；slalom 187–189；trap 347–508 | 0.33–0.45 | 4 世界 × 3 seeds |
| V1.6 | 0.5 m 级；`/odom_true` | **44/48**；A3D 40/48 | 开阔 66–89；pocket 264 | 0.26–0.36 | 6 世界 × 4 次 |

> **V1.5 位姿口径**：12/12 那批固定口径是 `/odom_true` + `use_odom_twist=false`
> + `icp_mode=none`；V1.5 的默认 launch 是 `/odom` + `use_odom_twist=true`；
> 12-06 的 V1.5-vs-V2 对照和当前统一 S15 都用 `/odom`+IMU（ICP 仍 `none`）。
> 所以 12/12 是“真值位姿上界”，S15 的 2/3 才是非真值输入。

**V2 与统一 A/B**

| 测试集 | 条件 | 成功率 | 时间（仿真） | 终点误差 | 备注 |
| --- | --- | --- | ---: | ---: | --- |
| V2 ENU B2 | 5 m GNSS | field 1/1；slalom 1/1；course 0/1 | 68.4；75.2；— | 0.33；0.30；— | course 120 s STALLED |
| 统一 A/B **S15** | 1 m GNSS；1 m 到达；scan off；`/odom`+IMU | 平/坡短任务 **7/7**；concave **2/3 规划**；trap 0/1 | concave 405–560 | 规划 0.886–0.945；真值 0.975–**1.013** | 严格真值 1/3；s3 19.1 m |
| 统一 A/B **S2** | 同上；FAST-LIO+M2+ENU | 平/坡短任务 **5/7**；concave **0/3**；trap 0/2 | concave 191–872 | **10.4–13.9** | A3D−真值 0.41–0.49 m |
| V2 任务 waypoint | 5 m GNSS；4 m 到达 | 1/1 | 284 | 真值 **4.70** | 任务级 waypoint，非自主绕脊 |

### 0.5 稳定性与边界

- **V1.5/V1.6（localmap/odom）**：开阔场景稳（V1.6 field/corridor/slalom3 均 8/8），
  死路/凹腔是 A3D-E 的主要收益（pocket 4/8→8/8、boulder 7/8→8/8）；
  短板是偏置窄门 gate（5/8→4/8）——wall-follow 会把车带离门洞。
  逃逸仍有随机性：V1.2 三 seed 1/3、V1.3 1/3，V1.4 用 scan 换到 3/3，
  但 trap 从 3/3 掉到 2/3；scan 是“用时间换确定性”，不是免费。
- **V2（FAST-LIO2/M2/ENU）**：平地强（统一 5/7；ENU field/slalom 2/2），
  坡面/凹腔弱（concave 0/3，trap 0/2）。失败链：
  ① 3D M1 保留垂直墙面 → A3D `max_cell_height_range`/flatness 把所有 path 截断，
  `counts>0` 但 `ti=0`、`h=0`、`cells=0`；
  ② 停死后 FAST-LIO x/y 不可观，假平移 0.3 m→27 m；
  ③ ENU 门控/重锚只改 E/N，不修复 M1/M2。
  M2 把①修好（离线快照候选 2→14/24），盲逃逸 + ZUPT 能把车退出陷阱，
  但南坡 `No Effective Points!` 时 M1/M2 只剩几百到几千点，仍无法到达。
  S2 的 `escape.csv` 有 2285 tick、多次 L2/restart，最终仍是 ABORT；
  A3D−真值只有 0.41–0.49 m，说明不是逃逸层不会动，而是它拿到的图/位姿已经错了。
- **同一 A3D-E 的直接对照**：concave S15 **2/3 规划到达**（真值 1/3；s1 只差 1.3 cm），
  S2 **0/3**；平/坡短任务 S15 7/7、S2 5/7。S15 的 A3D−真值 0.001–0.013 m（平地）、
  0.13–0.28 m（concave）；S2 为 0.30–0.39 / 0.41–0.49 m。
  **差异只能来自 localmap/odometry**；但 V1.5 不消费 GNSS，S2 消费，
  所以不能把差异全归因于 localmap。
- **trap**：统一 A3D-E 下 S15 0/1、S2 0/2；V1.5 完整栈（scan on、0.5 m）
  曾 3/3。说明 trap 对 scan/参数/预算敏感，不能拿单次失败否定整个逃逸层。
- **V1.5 高度 ICP（`icp_mode=z`，2026-12-08 复测）**：仍用 `/odom`+IMU，
  `obst_field` 上 z 从 0 涨到 **38.3 m**、车停在 5.8 m（`STALLED`）；
  同条件 `icp_mode=none` 则 64.1 s 到达 0.82 m。concave s1 在 119 s 停在
  (13.5, 1.2)，z 已到 4.4 m 且静止时继续上升。原因：`LocalMap.register('z')`
  只用 1.5–5 m 近场点、没有绝对高程基准，岩石/坡面被当成高度观测，
  修正后的 z 又写回建图，形成正反馈；它也不修 x/y。
  **当前不建议把 `icp_mode=z` 用于正式对照**；要打开必须先做地面点筛选/
  绝对 z 约束，这不是改一个参数的事。

### 0.6 推荐与下一步

- **平地/短程**：V2 `fastlio_m2` 可用；ENU field/slalom 到达，统一 S2 平地 5/7。
  但 1 m 到达 + 1 m GNSS 下不要把“规划到达”直接报成“真值到达”。
- **坡面/凹腔/长程**：优先 `localmap_v15`；若要保留 FAST-LIO 位姿，做 P2：
  M1 + V1.5 位姿生成 `M2_fb`，位姿/地图原子切换；不要在退化时复用已含
  LIO 变换的 M2。
- **A3D-E 本身**：先修 V1.5 s3/trap 的 restart 预算与 gate 的 wall-follow，
  不要继续用 V2 的坡面失败去调逃逸层。
- **归因**：Stage 3 的 `S15_truth`、`S2_lio_only`、`S15_scan_on` 还没跑；
  跑完才能把 odom/localmap/GNSS/scan 的贡献分开。
- **现场**：P2 + 2 km；仿真验收不能替代现场。

### 0.7 口径与数据

- 主要数据：[COMPARE_RESULTS.md](docs/COMPARE_RESULTS.md)、
  [summary.csv](runs/compare/summary.csv)、
  [PERF_PROFILE.md](docs/PERF_PROFILE.md)、
  [M2_LOCAL_SURFACE.md](docs/M2_LOCAL_SURFACE.md)、
  [V2_CONCAVE_FAILURE.md](docs/V2_CONCAVE_FAILURE.md)、
  [ENU_B2.md](docs/ENU_B2.md)、
  [A3DE_FASTLIO_MIGRATION.md](docs/A3DE_FASTLIO_MIGRATION.md)、
  [HANDOVER.md](HANDOVER.md)。
- 历史数据：tag `v1.2.0`、`v1.5`、`v2.0-deploy-ready`；V1.5 的 12/12 在 commit
  `8259959`，V1.6 在 `e35afa6`（数据随后被清理，汇总见该 commit 的
  `runs/v16_summary.md`）。
- **口径差异**：V1.2–V1.5/V1.6 多用 `/odom_true`、0.5 m 到达；
  V2 ENU 用 5 m GNSS；统一 A/B 用 1 m GNSS + 1 m 到达 + 16 Hz + scan off；
  V2 waypoint 用 5 m GNSS + 4 m 到达。**这些数字不能直接横向比。**
- 统一 A/B 的 n=3（concave）/2（平地），只能看趋势；V1.6 每个任务 4 次。
- V1.5 的 profile 在 8 核 / 3.3 GB VM；V2 在 8 核 / 4.3 GB VM；
  V2 整机 profile 早于 M2/ENU，M2 单项另测。
- 1 m 到达 + 1 m GNSS 很紧：报告必须分开 `planner_arrived` 与 `truth_arrived`。
  本节口径：`planner_arrived` = 终端 `ARRIVED` 且规划系 `dist<=1.0`；
  `truth_arrived` = 真值终点距目标 `<=1.0`；`mission_success` = 两者同时。
- 当前 `HOSTCOMPUTER`：A3D/A3D-E 一份代码/一套参数，`source` 只提供
  `pose=(x,y,z,yaw)` 与重力对齐世界点，A3D/A3D-E 不感知 source；
  `colcon test` **122/122**。
- **完整论文稿**：[OUTDOOR_LOCALMAP_STABILITY.md](docs/OUTDOOR_LOCALMAP_STABILITY.md)
  ——室外稀疏场景下 2.5D 里程计局部图 vs FAST-LIO2 的受控对照、失效数据与截图。

### 0.8 历史版本注记

以下为按时间保留的版本注记，数据口径以 §0.7 为准。

> **2026-12-01 位姿解耦**：A3D 控制帧（`fr2`，默认 16 Hz）与 FAST-LIO 位姿帧
> （`fr1`，≤10 Hz）解耦——帧间用履带指令递推、每个 LIO 帧硬覆盖，见
> [docs/A3DE_POSE_DECOUPLING.md](docs/A3DE_POSE_DECOUPLING.md)。
>
> **V2（2026-11-30，现为 `fastlio_m2` 源）——定位与局部图换成 FAST-LIO2 紧耦合**。
> 在该源中，A3D/A3D-E 侧原有的混合里程计（轮式 `/odom` twist + IMU yaw +
> 高度 ICP + GNSS 门控）与 2.5D `LocalMap` **已全部删除**；
> 由 `src/fast_lio`（FAST-LIO2 ROS 2 移植，vendored）
> 提供 iEKF 位姿与 **15 m 半径局部点云图**：TF `map→lio_body→base_link`、
> `/lio/odometry`、`/lio/local_map`。A3D 只消费这两者，七模块本身未改。
> 新数据流、参数、验证与已知限制见
> **[docs/A3DE_FASTLIO_MIGRATION.md](docs/A3DE_FASTLIO_MIGRATION.md)**。
> 下方 V1.5/V1.2 的里程计/局部图描述为历史记录；在 `fastlio_m2` 源中，
> `odom_topic:=` / `use_odom_twist:=` / `icp_mode:=` 已不再存在，
> `localmap_v15` 源则由适配器保留 V1.5 的 `/odom`+IMU+2.5D `LocalMap`。
>
> **V1.5（2026-11-17，现为 `localmap_v15` 源）——本轮"可复现性 + 执行层"大版本**。修的是"让实验可信"的那一层，
> 算法主体（SS-Map / SVD 坡度 / TFSI-TFSH-TFSF / λ / 候选选优）未改：
>
> 1. **参数文件键名**：`a3d_e_params.yaml` 由 `a3d_e_node:` 改为 `/**`。此前 launch 的
>    `escape_selector`、`escape_csv`、`rear_point`、`h_min` 等**全部被静默忽略**
>    （46 个归档 run 里没有一个 escape CSV），A/B 实测同一棵树只改键名即可生效。
> 2. **自动出生高度**：`sim.launch.py` 的 `spawn_z` 默认 `auto`——读 world 的 heightmap，
>    在 `(spawn_x, spawn_y)` 采样后 `+0.09+0.20` 释放。valley 原来 0.65 m 会卡死在出生点
>    （0.01 m 位移），auto 给 0.823 m，**189 s 到达 0.44 m**。
> 3. **分级逃逸**：启动逃逸的门控在 ESCAPE 内部复用——虚拟点停滞（10 s 无 0.5 m 改善）
>    或合力塌缩且无进度 → L1→L2（换侧、取更远的点）；L2 再触发则**清空所有逃逸层级、
>    以当前位姿重启新逃逸**；重启上限 3 次后 ABORT。
> 4. **节点级 360° scan**：取代 `lower_bridge` 的 `L,90×4` 动作自转（握手不可靠）。
>    启动前一次、每次 ESCAPE 进入/重启各一次；扫描期间冻结规划并复位所有"无进展"时钟。
> 5. **绕圈兜底**：`d(VP)<3 m` 或 `|VP 方位|>60°` 时原地转（朝虚拟点），3 m 内取消
>    `v_min` 下限。
> 6. **转向增益标定与修复**：实测 Gazebo 实际偏航率是指令的 **2.00×**
>    （`steering_efficiency=0.5` 把 `B/η` 算进了指令换算），前进恰为 1.00×；
>    改为 **1.0** 后 `w_odom/w_cmd=1.00`。同时修掉 emulator 的两处零速写入
>    （每条 V 先写零、idle 时 50 Hz 写零）。
> 7. **实验编排**：`runs/` 提供固定口径的运行器、中途快照、时序/轨迹/热力图与报告生成。
>
> 注意：1–6 改变了执行层与逃逸行为，**V1.5 之前的所有到达率/耗时数字不可直接对比**。

> **V1.2.2（2026-11-16 凌晨）**：按“只改正前向 h/v 塌缩条件”修正——D4 的“前向”不再是
> ±34° 全局 envelope，而是 **0° 正前方这条 path 本身**：`candidates[0]` 不属于候选、或
> `h[0]<0.15`、且 `v_R<0.5`、且 2 m/300 帧无进度，才 ESCAPE。`goal_envelope` 回落 0.0，
> 避免把整个 ±34° 一起挡死。trap 验证：A3D-E 一次 ESCAPE（D3→链 46.6°）后 **0.42 m 到达**；
> A3D 基线仍 FAILED（属于该场景的正常结果）。虚拟点仍限定在侧面 lobes（160–200°）。
>
> **V1.2.1（2026-11-15 深夜）**：修复 ESCAPE 退出后的反复触发（D4 需前向塌缩 **且** 2 m/300 帧
> 进度门控，退出时复位判定点/θ/D1/D4 并给 100 帧宽限）；虚拟点避开 0°/180°（lobes 160–200°）；
> `goal_envelope` 真正生效（±0.6 rad，禁止 −60°/180° 自由路径）。注意：0.6 的 envelope 会让
> 正对陡丘的 A3D 在起步就无候选（v_R=0、FAILED），A3D-E 也停在原地；下一步需要按“前向是否真的
> 被挡”动态放宽 envelope，而不是全局 0.6。
>
> **V1.2（2026-11-15）**：真值里程计 `/odom_true`、实车稳定域 **仰 20°/俯 12°/滚转 ±10°**、
> SSLAM **距离窗口 10 m**、A3D-E **侧面 waypoint 链 + 相位终止 30° + 切向取点 + 侧向选择 +
> 目标扇区自由退出**。concave_26 中 A3D 在凹口 FAILED，A3D-E **2 个链点 / 56.8° / 57.5 m /
> 0.361 m ARRIVED**。完整算法与参数见
> **[docs/A3D_E_V1.2_算法与参数总览.md](docs/A3D_E_V1.2_算法与参数总览.md)**。

**实车部署**：`src/a3de_deploy` 已替换为 **V3**：`a3de_robot.launch.py`（无 LIO）、
`config/robot.yaml`、指令+陀螺里程计 `a3de_odom`、上电自检 `a3de_preflight`、
车上转向标定 `a3de_bench_turn`、systemd/udev 资产；步骤见
**[src/a3de_deploy/README.md](src/a3de_deploy/README.md)** 与
**[docs/V3_GNSS_LOCALIZATION.md](docs/V3_GNSS_LOCALIZATION.md)**。

![terrain](docs/terrain_preview.png)

---

## 1. 环境内容

| 项目 | 实现 |
| --- | --- |
| 底盘 | 双履带差速（`gz-sim-tracked-vehicle-system` + `gz-sim-track-controller-system`），**190 × 280 mm，约 1.8 kg** |
| 激光雷达 | Livox Mid-360 近似：360° × (-7°~+52°)，0.1–40 m，10 Hz，640×32 射线（≈20.5 万点/秒） |
| IMU | 雷达内置 IMU，200 Hz，加速度计 / 陀螺仪带高斯噪声 |
| GNSS | 10 Hz，WGS84，ENU，水平噪声约 1.0 m、高程噪声 1.5 m |
| 地形 | 256×256 高度图，160 m × 160 m，起伏 0–4 m，含岩石与残墙 |
| 接口 | ROS 2 话题、TF、`/cmd_vel` 控制、`/clock` 仿真时钟 |
| 自检 | `sim_selftest.py` 自动检查时钟、点云、IMU、GNSS、TF 与行驶 |

仿真默认使用 **Gazebo 原生物理 + 传感器渲染**（Ogre2）。在 VMware 的软件渲染
（llvmpipe）下也能跑，帧率与实时因子见第 11 节。

---

## 2. 目录结构

```
ugv_tracked_sim/                     # HOSTCOMPUTER 分支
├── ARCHITECTURE.md                 # 三分支模型 + HOSTCOMPUTER 版本树
├── README.md                       # 本文
├── HANDOVER.md                     # 交接手册
├── build.sh                        # 跨 x86_64/arm64 构建入口
├── colcon_defaults.yaml            # Release + ctest 默认参数
├── scripts/check_env.sh            # 环境自检（ROS/gz/Python/依赖）
├── docs/
│   ├── V3_GNSS_LOCALIZATION.md     # V3 设计、参数、测试矩阵、部署
│   ├── YAW_P0.md                   # P0 航向零偏补偿
│   ├── COMPARE_V15_V2.md           # V1.5 vs V2 同条件 A/B 设计
│   ├── COMPARE_RESULTS.md          # 统一 A/B 结果
│   ├── OUTDOOR_LOCALMAP_STABILITY.md  # 论文稿
│   ├── DELIVERY_V2.1.md            # V2.1 历史交付
│   └── ...                         # 复现备忘录、性能、场景图
├── runs/compare/                   # 统一 runner、summary、失败截图
└── src/
    ├── a3d_nav/                    # 一份 A3D/A3D-E + 两套 source
    │   ├── a3d_nav/a3d_core.py     # SS-Map/DBSCAN/SVD/TFSI-TFSH-TFSF/λ
    │   ├── a3d_nav/a3d_e_core.py   # D1–D4、SA、虚拟点、侧链、L1/L2
    │   ├── a3d_nav/a3d_e_node.py   # V3 节点入口
    │   ├── a3d_nav/source_v15.py   # V1.5/V3：odom+IMU+2.5D+GNSS ENU
    │   ├── a3d_nav/local_map_v15.py # V1.5 2.5D LocalMap
    │   ├── a3d_nav/yaw_fusion.py   # P0：ZARU + 零偏补偿
    │   ├── a3d_nav/enu_kf.py       # [E,N,ψ] ENU EKF
    │   ├── a3d_nav/enu_node.py     # V2 ENU bridge
    │   ├── a3d_nav/surface_builder.py # V2 M1→M2
    │   ├── a3d_nav/lio_supervisor.py  # V2 LIO 复位看护
    │   ├── launch/a3d_e_demo.launch.py    # V1.5
    │   ├── launch/a3d_compare.launch.py   # V1.5/V2 统一 A/B
    │   └── config/a3d_e_params.yaml
    ├── a3de_deploy/                # V3 实车部署层
    │   ├── a3de_deploy/odom.py     # a3de_odom：指令 + IMU → /odom
    │   ├── a3de_deploy/preflight.py
    │   ├── a3de_deploy/bench_turn.py
    │   └── launch/a3de_robot.launch.py
    ├── fast_lio/                   # V2 并行源（V3 不启动）
    ├── ugv_description/            # 车体/履带/雷达/IMU/GNSS 模型
    ├── ugv_gazebo/                 # 世界、桥接、启动、自检
    └── livox_mid360_sim/           # 点云清洗（去 inf / 去近距自遮挡）
```

---

## 3. 依赖

当前机器已经装好：

- Ubuntu 26.04，ROS 2 **Lyrical**（`/opt/ros/lyrical`）
- Gazebo Jetty（`gz sim 10.5.0`，由 `ros_gz` 的 vendor 包提供）
- `ros_gz_sim`、`ros_gz_bridge`、`xacro`、`robot_state_publisher`、`rviz2`
- Python：`numpy`、`PIL`

若换机器，需要补：

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro \
                 ros-lyrical-robot-state-publisher ros-lyrical-rviz2
```

可选（做定位/导航时再装）：

```bash
sudo apt install ros-lyrical-robot-localization ros-lyrical-nav2-bringup
sudo apt install ros-lyrical-slam-toolbox ros-lyrical-teleop-twist-keyboard
```

检查 Gazebo 版本：

```bash
gz sim --version      # 应显示 10.5.x
```

---

## 4. 构建

```bash
cd <本目录>                       # ugv_tracked_sim/
./scripts/check_env.sh            # 检查 ROS / gz / Python 依赖
./build.sh                        # 默认 Release、最多 4 并行；arm64 同样可用
source install/setup.bash
```

也可以手工构建：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

> 如果 `colcon` 找不到 `ament_target_dependencies` 等旧接口，本工程已按 Lyrical
> 的现代 CMake 写法（`target_link_libraries` + imported targets）配置，无需处理。

---

## 5. 运行

```bash
# 带 Gazebo GUI（需要桌面环境 / DISPLAY）
ros2 launch ugv_gazebo sim.launch.py

# 无界面（服务器 + 离屏渲染），适合 SSH 或低配虚拟机
ros2 launch ugv_gazebo sim.launch.py headless:=true

# 平地世界 + RViz + 自定义出生点
ros2 launch ugv_gazebo sim.launch.py world:=flat.sdf rviz:=true spawn_z:=0.6
```

启动参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `world` | `terrain.sdf` | 世界文件名（在 `ugv_gazebo/worlds` 下）或绝对路径 |
| `headless` | `false` | 只启动 gz server（`gz sim -s`，不用 `--headless-rendering`） |
| `rviz` | `false` | 同时启动 RViz2（`ugv.rviz`） |
| `spawn_x/y/z/yaw` | `0/0/0.65/0` | 机器人初始位姿；`a3d_course` 地面约 0.5 m，0.65 m 对应 base_link 离地约 0.06 m 的释放高度 |
| `verbose` | `3` | Gazebo 日志等级 |

启动后 Gazebo 里应看到履带车落在起伏地形上；ROS 侧：

```bash
ros2 topic list
ros2 topic hz /livox/lidar/points     # ~10 Hz
ros2 topic hz /livox/imu              # ~200 Hz
ros2 topic hz /gnss/fix               # ~10 Hz
```

---

## 6. 自动自检

```bash
ros2 run ugv_gazebo sim_selftest.py
```

它会等待各话题、检查点云/IMU/GNSS 数值，再以 0.5 m/s 前进 5 s 校验里程计：

```
================ UGV simulation self-test ================
[PASS] clock  sim_time=17.014000000
[PASS] lidar  2375x1 = 2375 points, fields=['intensity', 'ring', 'x', 'y', 'z'], frame=livox_frame, all_finite=True
[PASS] imu    |a|=9.80 m/s^2 (a.z=9.80), gyro=(-0.000,0.002,0.000) rad/s, frame=imu_link
[PASS] gnss   status=0, lat=39.9042011, lon=116.4073991, alt=46.76 m, frame=gnss_link
[PASS] tf     odom->base_link = (0.00, 0.00, 0.00)
[PASS] drive  commanded 0.5 m/s for 5s, odometry moved 2.52 m
=========================================================
RESULT: PASS
```

> 点数会随所处位置/朝向变化；朝天射线无回波，清洗后每帧约 2–5 千点属正常。

---

## 7. 话题与坐标系

### 7.1 话题

| ROS 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | GZ → ROS | 仿真时间，节点需 `use_sim_time:=true` |
| `/livox/lidar/points` | `sensor_msgs/PointCloud2` | GZ → ROS | 清洗后的点云（无 inf），字段 `x y z intensity ring` |
| `/livox/lidar/points_raw` | `sensor_msgs/PointCloud2` | GZ → ROS | 原始点云，无回波射线为 `inf` |
| `/livox/imu` | `sensor_msgs/Imu` | GZ → ROS | 雷达内置 IMU |
| `/gnss/fix` | `sensor_msgs/NavSatFix` | GZ → ROS | GNSS，`status=0`（FIX） |
| `/odom` | `nav_msgs/Odometry` | GZ → ROS | 履带差速里程计（2D，会漂移） |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → GZ | 只使用 `linear.x`、`angular.z` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | ROS | `odom_tf.py` + `robot_state_publisher` |

### 7.2 TF 树

```
map ──(静态, 单位阵)──> odom ──(/odom)──> base_link
                                            ├── left_track
                                            ├── right_track
                                            ├── livox_frame   (雷达)
                                            ├── imu_link      (雷达内 IMU，与 livox_frame 几乎重合)
                                            └── gnss_link     (GNSS 天线)
```

- `map → odom` 仅用于让 RViz 有固定坐标系；有 GNSS/EKF 后应由定位节点接管（见第 12 节）。
- 车体坐标满足 REP-103：x 前、y 左、z 上。

### 7.3 清洗节点 `livox_clean`

Gazebo 的 GPU 雷达对“没打中任何东西”的射线发布 `+inf`，真实 Livox 驱动会丢弃。
`livox_clean` 订阅 `points_raw`，滤除 `inf/NaN` 与 `<0.3 m` 的点，再发布
`/livox/lidar/points`。把 `<samples>` 调大后它依然能实时处理。

---

## 8. 控制

```bash
# 前进 0.3 m/s（当前小底盘；旧大模型可用 0.6）
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.3}, angular: {z: 0.0}}'

# 原地左转 0.8 rad/s
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.8}}'

# 停车
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

键控（需安装 `teleop_twist_keyboard`）：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

差速原理（`TrackedVehicle`）：

```
v_right = v + ω · B / (2 · η)
v_left  = v − ω · B / (2 · η)
```

`B = tracks_separation = 0.15 m`，**`η = steering_efficiency = 1.0`**（2026-11-17 由 0.5 改回：
该系数把 `B/η` 算进指令换算，η=0.5 会让实际偏航率变成指令的 **2 倍**——标定实测
`w_true/w_cmd=1.96–1.98`、`w_odom/w_cmd=2.00`，而前进增益恰为 1.00；改成 1.0 后
`w_odom/w_cmd=1.00`、`w_true/w_cmd=0.97–1.02`）。履带打滑若要建模，请另加显式系数。
左右履带速度限幅 **±0.5 m/s**（对应实车 3 rps × π × 50 mm ≈ 0.47 m/s）。相关参数在
`src/ugv_description/urdf/ugv.urdf.xacro` 末尾的 `<plugin>` 中修改。

> 没有设置 `max_command_age`：单条 `--once` 命令会一直生效。需要“失联停车”时，
> 给两个 `TrackController` 加 `<max_command_age>0.5</max_command_age>` 即可。

---

## 9. 传感器参数

### 9.1 Livox Mid-360（`livox_frame`）

| 参数 | 值 |
| --- | --- |
| 水平视场 | 360°（640 条射线，步进 0.56°） |
| 垂直视场 | −7° ~ +52°（32 线，约 1.9°/线） |
| 测距 | 0.10–40 m，分辨率 1 cm |
| 频率 | 10 Hz（约 20.5 万射线/秒，接近真机 20 万点/秒） |
| 安装 | 车体上方，光学中心离地 **195 mm**，**前倾 5°**（`lidar_pitch=0.0873`） |

**与真机的差异**：Mid-360 是非重复扫描（花瓣形），这里用均匀栅格近似；同时
Gazebo 一次扫描是“瞬时”的，不做运动畸变。对低速履带车（≤1 m/s）影响很小；
做高速 LIO 研究时可把 `<update_rate>` 提高到 20–30 Hz 来减小误差。

195 mm 高度下，水平安装的最低光束 −7° 对应地面 **1.59 m**；5° 前倾后最低光束 −12°，
近场地面约 **0.92 m**，覆盖 A3D 的 `r_min=1.0 m`，同时上方 FOV 仍有 +47°。小倾角不会像
旧 0.70 m/20° 方案那样产生明显的后向盲区。

### 9.2 IMU（`imu_link`，雷达内置）

| 参数 | 值 |
| --- | --- |
| 频率 | 200 Hz |
| 陀螺噪声 | σ = 0.0015 rad/s |
| 加速度噪声 | σ = 0.03 m/s² |
| 静止读数 | `a.z ≈ +9.8 m/s²`（比力，与真实 IMU 一致） |

朝向为相对初始位姿的估计（真机 Mid-360 无磁力计，不提供绝对航向）。
`linear_acceleration` 与 `angular_velocity` 均在 `imu_link` 下，符合 REP-103。

### 9.3 GNSS（`gnss_link`）

| 参数 | 值 |
| --- | --- |
| 频率 | 10 Hz |
| 参考点 | 39.9042°N, 116.4074°E, 43.5 m（北京） |
| 水平噪声 | 9×10⁻⁶ °（≈1.0 m；统一 A/B 用 1.0 m） |
| 高程噪声 | 1.5 m |

> **坑**：gz-sim 的水平位置噪声单位是**度**，不是米。写 `0.8` 会让经纬度
> 抖动 ±80 km。要改噪声请保持 10⁻⁵ 量级。

---

## 10. 地形与修改

`heightmap.png` 为 8 位灰度图，数值 0–255 线性映射到 `heightmap.sdf` 中
`<size>160 160 4.0</size>` 的 0–4 m。原点附近有半径 4 m 的平整区，便于出生。

重新生成（在 `src/ugv_gazebo/worlds` 下执行）：

```bash
cd src/ugv_gazebo/worlds
ros2 run ugv_gazebo gen_heightmap.py --size 160 --pixels 256 --height 4.0 \
    --seed 7 --flat-radius 4 --out heightmap.png --texture terrain_texture.png
```

- `--pixels` 必须是 2 的幂（Ogre2 渲染高度图的限制，256/512 均可）。
- 高度图坐标：`col = (x/160+0.5)·(N−1)`，`row = (0.5−y/160)·(N−1)`（y 轴翻转）。
- 改完重新 `colcon build --symlink-install`（或直接用源目录运行时无需重编）。

地形上的静态物体在 `terrain.sdf` 里：4 块岩石 + 1 段残墙，坐标与高度都按
高度图采样过，可直接增删。**换了随机种子后请重新采样物体高度**，否则石头可能
悬空或埋没。

---

## 11. 性能与 VMware 注意事项

当前虚拟机：8 核、3.3 GB 内存、VMware SVGA（无 GPU 直通），Gazebo 用 llvmpipe
软件渲染。实测（headless）：雷达 10.1 Hz、IMU 200.2 Hz、GNSS 10.0 Hz、里程计
50.0 Hz，行驶 5 s 前进 2.52 m，基本实时。

调优建议：

1. **关 GUI 跑算法**：`headless:=true`，可省大量 CPU。
2. **降雷达密度**：把 `ugv.urdf.xacro` 里 `<samples>640</samples>` 改成 480、
   `<vertical>` 的 32 改成 24；或把 `update_rate` 降到 5–10 Hz。
3. **物理步长**：`terrain.sdf` 的 `max_step_size` 从 0.002 调到 0.004（地形平缓时
   足够），可明显提高实时因子。
4. **内存**：3 GB 偏紧；GUI + RViz + SLAM 同时开容易 OOM，建议加到 6–8 GB。
5. **VMware 3D 加速**：虚拟机设置里勾选 “Accelerate 3D graphics”，并安装
   `open-vm-tools-desktop`；否则 `gz sim` GUI 可能黑屏或极慢。
6. 仅在确实没有显示时用 `headless:=true`；有桌面时 GUI 更直观。

查看实时因子：

```bash
gz topic -e -t /world/terrain/stats -n 1
```

---

## 12. 与定位 / SLAM 集成

TF 已经就绪，所有节点记得加 `use_sim_time:=true`。

### 12.1 GNSS + IMU + 轮式里程计融合（robot_localization）

安装后可用 EKF 输出 `map→odom`，替换 `odom_tf.py` 的静态 `map→odom`：

```bash
sudo apt install ros-lyrical-robot-localization
```

EKF 输入：`/odom`（`vx`, `vyaw`）、`/livox/imu`（角速度/加速度）、`/gnss/fix`
（经纬度）。注意把 `odom_tf.py` 的 `publish_map_to_odom` 设为 `false`，避免与
EKF 抢同一段 TF。

### 12.2 激光惯性里程计

- 点云是标准 `PointCloud2`（`x y z intensity ring`），无逐点时间偏移，
  适合 PointCloud2 接口的 LIO / 建图节点。
- FAST-LIO2 等使用 `livox_ros_driver2/msg/CustomMsg` 的节点需要一个
  PointCloud2 → CustomMsg 的转换（`offset_time` 全 0 即可，因为本仿真扫描是
  瞬时的）；本工程未内置该消息包，避免与真实驱动同名冲突。
- 需要更密点云时，把 `<samples>` 提到 1024、`<vertical>` 提到 48。

### 12.3 典型检查

```bash
ros2 run tf2_tools view_frames          # 生成 frames.pdf
ros2 topic echo --once /gnss/fix
ros2 topic echo --once /livox/imu
ros2 run tf2_ros tf2_echo odom base_link
```

---

## 13. 常见问题

| 现象 | 处理 |
| --- | --- |
| `gz sim` 报 `Unable to find world` / 地形贴图丢失 | 通过 `ros2 launch` 启动（会设置 `GZ_SIM_RESOURCE_PATH`），不要直接 `gz sim terrain.sdf` |
| GUI 黑屏 / 打不开 | 检查 `echo $DISPLAY`；VMware 开启 3D 加速；或先用 `headless:=true` |
| `Failed opening file ~/.gz/sim/log/...` | 家目录只读或无权限；`mkdir -p ~/.gz/sim/log`，或用 `HOME=/tmp/gzhome` 启动 |
| 机器人出生就掉下去 | `spawn_z` 太小或高度图被改；地形原点约 1.92 m，用 `spawn_z:=3` 试 |
| 点云为空 / 全是 inf | 确认订阅的是 `/livox/lidar/points`（清洗后）；`points_raw` 含 inf 属正常 |
| `Entity creation successful` 但仍看不到车 | 模型重名；先关掉旧的 gz 进程，或改 `-name` |
| 仿真很慢、RTF < 0.5 | 见第 11 节；优先 `headless:=true`、降雷达线数、加内存 |
| 车原地打滑/转向不足 | 调大履带碰撞体 `<mu>`；`steering_efficiency` 保持 1.0（改小会放大偏航率，见 §8 标定） |

---

## 14. 已验证结果（旧 0.82 m 大模型）

> 以下是 2026-10 大模型的结果，保留作历史对照；当前 0.19 m 实车尺度见 §18。

在本机（Ubuntu 26.04 + ROS 2 Lyrical + gz-sim 10.5，headless）实测：

- 机器人从 2.6 m 高度落到地形（地面 ≈1.92 m）并稳定，无穿透；
- 前进 0.5 m/s × 5 s，里程计位移 2.52 m；
- 以 0.7 m/s + 0.12 rad/s 绕行 28 s，高程在 1.86–2.42 m 之间变化，
  俯仰/横滚随地形变化（最大约 11°/5°），未翻车、未卡住；
- 雷达 10.1 Hz / 20 480 射线每帧，清洗后全为有限值；
- IMU 200.2 Hz，静止 |a|≈9.8 m/s²；
- GNSS 经度/纬度误差约 1 m，`status=0`；
- `sim_selftest.py` 全部 PASS。

A3D 复现（`a3d_nav`，详见第 15 节与备忘录）：

- 主场景 `a3d_course.sdf`：绕开偏置陡丘，**26.1 m / 118 s 到达，终点误差 1.48 m**；
- 陷阱场景 `a3d_trap.sdf`：正对陡丘时前进 2.4 m 后 **v_R→0.034 原地停住**（A3D 固有局部极小，A3D-E 的基线）；
- 单帧处理 **28.9 ms 中位数（20 Hz，P95 40.4 ms）**（N=24、voxel 0.20 m、DBSCAN + SVD）。
- **V1.1 多帧局部地图**：有效 cell 从 ~40/140 提升到 70–100/140，遮挡场景 DBSCAN 截断 1.8 m 阴影；见 §15 与备忘录 §11。


---

## 15. A3D 吸引力势场寻路复现（`a3d_nav`）

在履带车 + Mid-360 上复现了 A3D 的地形自由空间吸引力与转向因子：SS-Map（**N=24** 条矩形扇区走廊，path 宽 **0.57 m = 3×车宽**）→ 每 cell 的 SVD 坡度 → TFSI/TFSH → TFSF（`h_i²·u_i`）→ 转向因子 λ → 合力 `F_R`、`θ_R`、`v_R`，再经运动学适配层输出 `/cmd_vel`。

```bash
# 主场景：偏置陡丘绕行（默认）
ros2 launch a3d_nav a3d_demo.launch.py

# 无界面 + 记录 CSV
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=22 goal_y:=0 spawn_z:=0.65 \
  log_csv:=$HOME/.ros/a3d_course.csv

# 陷阱对照（正对陡丘）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0

# 结果绘图
ros2 run a3d_nav plot_a3d_run --csv ~/.ros/a3d_course.csv \
  --heightmap src/ugv_gazebo/worlds/heightmap_a3d.png --goal 22 0 --out a3d.png
```

输入 `/livox/lidar/points` + `/livox/imu` + `/odom`，输出 `/cmd_vel`、`/a3d/markers`、`/a3d/status`；RViz 中蓝色/绿色线段为按 `h_i` 着色的扇区，青色箭头为合力，红色箭头为行驶方向。

### 15.1 多帧局部地图与过程可视化（V1.1）

`a3d_nav` 现在带一个机器人中心的 2.5D 局部地图（`0.15 m` 网格、`R=15 m`、`40 s` 时间窗）：IMU 水平化 + 轮式里程计预测 + 高度 ICP，只保留 R 内格子；A3D、DBSCAN、SVD 都在融合点云上运行。这样填补了单帧 Livox 的环间空隙与后向盲区，也避免了“移动后点云偏移”。

```bash
# 融合地图版主场景（默认即开启）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=22 goal_y:=0

# 单帧回退对比
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  use_map_for_a3d:=false dbscan_enabled:=false

# 录制过程快照（每 60 帧一个 pkl，附 params.json）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_occlusion.sdf spawn_z:=0.6 goal_x:=22 goal_y:=0 \
  debug_dir:=$HOME/.ros/a3d_debug dump_every:=60

# 出图：DBSCAN 前后 / TFSF 辐射热力图 / cell SVD / 单帧-地图对比
ros2 run a3d_nav plot_a3d_debug --snapshot ~/.ros/a3d_debug/snapshot_01.pkl \
  --out-prefix docs/a3d --which all
```

相关参数：`map_enabled`、`use_map_for_a3d`、`map_res`、`map_radius`、`map_window`、`icp_mode`（`none`/`z`/`4dof`）、`dbscan_enabled`、`dbscan_eps`、`dbscan_min_samples`、`gap_threshold`、`debug_dir`。

图：![局部地图与单帧对比](docs/a3d_local_map_fusion.png)、![DBSCAN](docs/a3d_dbscan_occlusion.png)、![TFSF 热力图](docs/a3d_tfsf_heatmap.png)、![SVD](docs/a3d_svd_cells.png)。

设计取舍、公式对照、参数、实验结果与局限见 **[docs/A3D复现备忘录.md](docs/A3D复现备忘录.md)**（§11 为本次增补），参数快照见 **[docs/a3d_params_snapshot.json](docs/a3d_params_snapshot.json)**。


---

## 16. 迁移到 Ubuntu ARM 开发板

四个包已统一为 `ament_cmake`（`a3d_nav` 使用 `ament_cmake_python`），没有 x86 专用指令/路径，可在 Ubuntu arm64 板（RK3588、Jetson、树莓派等）上原生编译：

```bash
./scripts/check_env.sh
./build.sh                 # 4 GB 板可用 JOBS=2 ./build.sh
source install/setup.bash
ros2 launch ugv_gazebo sim.launch.py headless:=true
```

CMake 的可移植处理：默认 Release、`cxx_std_17`、无 `-march=native`、`sensor_msgs` 链接三层回退、Python 包用 `ament_python_install_package()` 安装、脚本入口用薄封装。完整环境矩阵、依赖安装、性能调优与常见问题见 **[docs/ARM_DEPLOY.md](docs/ARM_DEPLOY.md)**。


---

## 17. 下位机接口（默认 direct V，兼容 F/L/R）

A3D 发布 `/a3d/motion_setpoint`，`lower_bridge` 默认转成 `V,<l>,<r>` 直控，
30 Hz 下发；`control_mode:=actions` 可退回小步 `F/L/R`。真实 UART1 两种都支持，
当前仿真按用户要求**优先 direct V**。

```bash
# 仿真（默认 direct V）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=6 goal_y:=0 v_max:=0.28

# 平顺性备选：小步动作
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=6 goal_y:=0 v_max:=0.28 control_mode:=actions

# 真实 UART1
ros2 run a3d_nav lower_bridge --ros-args \
  -p transport:=serial -p port:=/dev/ttyUSB0 -p use_sim_time:=false
```

关键参数：`drive_mode`、`lower_transport`、`lower_port`、`lower_rate`、
`control_mode`、`turn_min_deg/turn_max_deg`、`forward_min_mm/forward_max_mm`。
默认启动时 `lower_bridge` 会先让车原地转 **360°**（`L,90`×4），A3D 同时建图，
转完后进入导航；紧空间可设 `startup_spin_deg:=0`、`startup_spin:=false` 关闭。
真实 UART1 为 115200 ASCII；`V` 为左右履带 rps，`F/B/L/R/S` 仍兼容；细节见
**[docs/LOWER_INTEGRATION.md](docs/LOWER_INTEGRATION.md)**。


---

## 18. 实车尺度与 A3D 参数（2026-11 历史；当前统一 A/B 见 §0）

| 项 | 值 |
| --- | --- |
| 车体 | **190 mm（宽）× 280 mm（长）× 100 mm（高，假设）** |
| 履带 | 中心距 **150 mm**，带宽 40 mm，轮径 50 mm，**接地长 130 mm**；限幅左 2.0 rps / 右 1.9 rps（0.314/0.298 m/s） |
| 质量 | 车体 1.2 kg + 两条履带 0.25×2 + 传感器 0.14 ≈ **1.84 kg**（质量/惯量为估算，实测后可改 URDF） |
| 雷达 | Livox Mid-360，光学中心离地 **195 mm**，前倾 **5°** |
| path 宽 | **0.57 m = 3× 车宽**（A3D `robot_width`） |
| path 数 | **N=24**（用户要求降算力）；15°/条 |
| A3D 半径 | `r_min=1.0 m`，`r_max=6.0 m`（局部 SLAM 仍 R=15 m），`cell_size=1.0 m`，M=5 |
| 控制 | `v_max=0.28`，`v_min=0.18`，`lookahead=1.0`，`max_yaw_rate=0.8`，`goal_tolerance=0.5`；**默认 `control_mode=direct`（V 直控）** |
| 地图 | `map_res=0.15 m`，`map_radius=15 m`（不变），`map_window=40 s`，`min_point_range=0.5 m` |
| 转向分布 | **sigmoid**，`lambda_min=0.20`、`lambda_max=2.00`、`sigmoid_k=1.2` |
| 行走策略 | **默认 direct**（`V` 直控，30 Hz）；`control_mode:=actions` 为平顺性备选 |
| 启动 | 360° 自转建图（`L,90`×4），约 30 s（接地 130 mm） |

> 当前统一 A/B 已改为 `goal_tolerance=1.0`、`r_min=0.6`、`control_rate_hz=16`
> （见 §0）；上表是 2026-11 的历史值（0.5 / 1.0 / 20）。

**仿真验证**：`a3d_course.sdf`，目标 `(6,0)`，V 直控；门控 + 目标对齐后 6 m 测试约
54.2 s、终点 **0.46 m**；20 Hz 下 A3D 单帧中位数 **28.9 ms**（N=24，x86）。


---

### 18.1 路径硬门控（2026-11-08）

- 每条 path 从 6 m 势场圆计算；局部 SSLAM 仍 15 m / 100 ms 更新；
- 6 m 点云每个 SSLAM 帧只提取一次；DBSCAN 对 path 做遮挡/断崖截断（`dbscan_enabled=true`）；
- N=24、path 宽 0.57 m；第 0 条 path 严格沿当前车头 +x（0°），其余每 15°；
- 每个 cell 的 SVD pitch/roll 在 **重力水平化后的点云**上计算，是重力学绝对坡度；
- `flatness = cos(pitch)·cos(roll)`；路径平整度取**截断后**可用 cell 的平均值；
- 任一 cell 超限时，从该 cell 起到更远 cell 全部不计入 h/flatness/吸引力；
  近端仍可走，截断后不足 2 个 cell 才不候选；
- 候选条件：至少 2 个有效 cell、`flatness ≥ 0.92`（roll=0 时约 23°）；最近 cell 的
  硬性要求默认关闭（DBSCAN 会去掉近场稀疏点，严格近场门控反而使平地停车）；
  不满足的 path 直接不参与吸引力比较；
- 在候选中选 `λ_i·h_i²·cos²(Δψ_goal)` 最大的 path（含目标方向对齐项）；若没有候选，`v_ratio=0`（停车），
  不允许“强行爬陡坡”；
- 该门控是第四场景“爬上陡山”的修正；阈值可在 `a3d_params.yaml` 调整。

### 18.2 行走策略对比（6 m，N=24/r_max=6）

| 指标 | actions | direct |
| --- | ---: | ---: |
| 完成时间 | 81.2 s | **42.1 s** |
| 终点误差 | 0.80 m | **0.44 m** |
| 速度标准差 | 0.079 | **0.068** |
| 加速度 RMS | **0.052** | 0.077 |
| Jerk RMS | **0.39** | 0.82 |
| 偏航角速度 RMS | **2.8 °/s** | 8.6 °/s |

平顺性上 actions 更优，但按用户指定，Gazebo 仿真**优先 direct V**；actions 作为备选。
详见
[docs/thesis/smoothness/README.md](docs/thesis/smoothness/README.md)。

---

### 18.3 20 Hz 控制频率（第四场景 slalom）

- 雷达回调只更新 15 m SSLAM 和 6 m 点云缓存；`control_rate_hz=20` 定时器用缓存
  重新规划，避免 10 Hz 回调里重复做地图提取；
- 每帧一次 `a3d_voxel=0.20 m` 降采样，20 Hz 定时器复用；
- 实测：控制频率中位数 **20.00 Hz**，A3D 单帧中位数 **28.9 ms**（P95 40.4 ms）；
- slalom 28 m：**0.442 m 到达**，220.1 s，路径 28.22 m；
- 详见 **[docs/thesis/freq20/README.md](docs/thesis/freq20/README.md)**。

![20 Hz control](docs/thesis/freq20/control_performance.png)

## 19. 多地形长距离实验（论文留档）

最新四场景（N=24、r_max=6、sigmoid λ、V 直控、含中途极坐标/SLAM/CELL/3D 路径）
见 **[docs/thesis/latest/README.md](docs/thesis/latest/README.md)**。




四个场景（主场景 22 m + rolling 26 m + valley 32 m + slalom 28 m）在最新配置下重跑，
中途极坐标、局部 SLAM、CELL 吸引力、路径 3D 都在
**[docs/thesis/latest/README.md](docs/thesis/latest/README.md)**。

| 场景 | 路径 | 时间 | 终点误差 | 到达(≤0.5 m) |
| --- | ---: | ---: | ---: | :---: |
| Main course | 22.69 m | 219.3 s | **0.362 m** | ✅ |
| Rolling hills | 25.59 m | 196.1 s | **0.434 m** | ✅ |
| Valley corridor | 31.64 m | 230.8 s | 0.601 m | ❌（终点振荡） |
| Slalom hills | 32.35 m | 209.4 s | **0.470 m** | ✅ |

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_valley.sdf goal_x:=32 goal_y:=0 v_max:=0.28 spawn_z:=0.65 \
  drive_mode:=angle control_mode:=direct startup_spin:=false startup_spin_deg:=0.0 \
  log_csv:=$PWD/docs/thesis/latest/valley/valley.csv
```

![最新四场景](docs/thesis/latest/figures/comparison_latest.png)

> `docs/thesis/latest/` 的四场景数据采集于**路径硬门控之前**（N24/r6/sigmoid/V 直控但
> 未启用 flatness 门控）；当前代码已加入门控，需重跑才能得到门控后的定量结果。
> 2026-11-06 的旧配置数据保留在 [docs/thesis/README.md](docs/thesis/README.md)。

---

## 20. A3D-E 脱困扩展（V1.0 原型）

A3D-E 以 **A3D 的唯一 planning hook** 接入，A3D 基线代码/参数/launch 保持独立：

- 新增 `a3d_e_core.py`（D1–D4、虚拟扇区、SA、退出/ABORT）；
- 新增 `a3d_e_node.py`（继承 A3DNode，覆盖 `evaluate_planning`）；
- 新增 `a3d_e_params.yaml` / `a3d_e_demo.launch.py`；
- A3D 基线只增加一个默认空实现的 hook，行为不变。

```bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0 spawn_z:=2.4 \
  escape_selector:=sa
```

消融：`escape_selector:=off|greedy|random|sa`；A3D 基线仍用 `a3d_demo.launch.py`。

**2026-11-15 concave 验证**：侧向选择 + 切向取点 + 目标扇区自由的
`phase_stop_deg=30°` 链，2 个点/56.8° 从右侧绕过脊线，**0.361 m 到达
（ARRIVED）**，路径 57.5 m；同参数 A3D 在凹口 FAILED。详见
**[side](docs/thesis/ablation/data/concave_26_side/README.md)**；
30° 非切向对照 `concave_26_chain30/`，2°/10°/goalexit 见
`concave_26_chain/`、`concave_26_chain10/`、`concave_26_goalexit/`。
详见 **[docs/A3D_E.md](docs/A3D_E.md)**。

---

## 20.1 完整仿真配置总表

底盘、传感器、接口、SLAM、A3D/A3D-E 参数、SVD pitch/roll 与空间吸引力公式、
稳定性阈值统一整理在 **[docs/SIM_CONFIG.md](docs/SIM_CONFIG.md)**。

## 21. concave 单组 A3D/A3D-E 对照

concave_26 一组（新阈值 + 截断策略）：

| 指标 | A3D | A3D-E |
| --- | ---: | ---: |
| 路径 | 25.88 m | 25.93 m |
| 时间 | 291.0 s | 286.6 s |
| 终点误差 | 0.53 m | 0.69 m |
| 导航状态 | **FAILED @132.05 s** | **NAVIGATE → ABORT** |
| ESCAPE/ABORT | — | 2206 / 523 tick |

A3D 看门狗在 128.1 s 判定 `stuck: 0.48m in 10s` 并停车；A3D-E 关闭基线看门狗，
通过 ESCAPE 未硬失败，但终点仍 0.69 m（未进 0.5 m 容差）。3D 路径、中途极坐标/
CELL/SLAM、watchdog 诊断见 **[docs/thesis/ablation/README.md](docs/thesis/ablation/README.md)**。
