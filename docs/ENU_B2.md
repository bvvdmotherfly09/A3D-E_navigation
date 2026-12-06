# ENU 全局里程计（B2）：FAST-LIO 增量 + 门控 GNSS + 2D EKF

> 目标：把 A3D/A3D-E 从 FAST-LIO 的局部 `map` 系整体切到 **GNSS ENU** 系，
> 用低频 GNSS 抑制 LIO 长程漂移，同时保留 15 m 局部图作为唯一的规划输入。
>
> 适用：单点 GNSS（σ≈1–2 m，偶发 10 m 多径跳变）、无 RTK/双天线、无磁力计。
> 不包含全局建图/回环（后续工作）。

---

## 1. 数据流

```text
/livox/lidar/points ─┐
/livox/imu ──────────┤
                     ▼
              fast_lio (iEKF, map frame)
              ├─ TF map → lio_body → base_link
              ├─ /lio/odometry (10 Hz)
              └─ /lio/local_map (15 m sphere, map frame, 5 Hz)
                     │
/lio/odometry ───────┼──► enu_bridge
/lio/local_map ──────┤      ├─ LIO 帧间增量 (dx,dy,dψ) → EKF 预测
/gnss/fix ───────────┘      ├─ GNSS (E,N) → 新息门控 → EKF 更新
                            ├─ TF enu → map            (A3D 的 map_frame=enu)
                            ├─ /odom_enu               (全局位姿/速度/协方差)
                            ├─ /enu/local_map          (同一 15 m 图，ENU 表达)
                            └─ /gnss/align             (ψ/t/health/门控统计)
                     │
                     ▼
              a3d_node / a3d_e_node
              map_frame=enu, local_map=/enu/local_map, goal 为 ENU
```

关键点：**A3D 的局部行为不变**。`enu_bridge` 把 `pose` 和 `/lio/local_map`
同时乘同一个 `T_enu_map`；`map_to_level_body()` 得到的车体系点云与在 `map`
系里完全一致。改变的是目标、到达判定和 A3D-E 的逃逸相位所在的全局参考系。

**TF 时间戳必须原子**：`enu→map` 用产生它的那帧 LIO 时间戳发布，不能用
`now`。否则 A3D 查 `enu→base_link` 时会把“旧的 enu→map”和“新的 LIO 位姿”拼在
一起；LIO 一漂移，A3D 看到的 ENU 位姿会和 `/odom_enu` 差出几米（course 实测
过）。

---

## 2. 坐标系与状态

- `map`：FAST-LIO 世界系，原点为 LIO 初始化位姿，随运行漂移。
- `enu`：GNSS 局部切平面，`+x` 东、`+y` 北、`+z` 上。
- `base_link`：车体，`+x` 前、`+y` 左、`+z` 上。
- `T_enu_map = (R(ψ), t)`：`p_enu = R(ψ) p_map + t`。
- EKF 状态：`x = [E, N, ψ]`，其中 `ψ` 是 **map 系相对 ENU 的旋转**，不是车体
  航向；全局航向 `yaw_enu = yaw_map + ψ`。

### 2.1 预测（LIO 帧间增量）

```text
E⁻ = E + cosψ·dx − sinψ·dy
N⁻ = N + sinψ·dx + cosψ·dy
ψ⁻ = ψ                     # map 系旋转不随车体转向变化
```

雅可比：

```text
F = [[1, 0, −sinψ·dx − cosψ·dy],
     [0, 1,  cosψ·dx − sinψ·dy],
     [0, 0,  1]]
P⁻ = F P Fᵀ + Q
```

`Q` 随位移增长：`q_pos = (σ_t + σ_r·|d|)²`，`q_ψ` 为很小的随机游走。LIO 单帧
位移 >`max_lio_step` 或航向 >`max_lio_dpsi` 时判为 LIO 跳变，不预测。

**不要**把 LIO 全局位置当作预测值；那会把漂移当成真值。也不要使用
`/lio/odometry.twist`：当前 FAST-LIO 只填 pose/covariance，twist 是空的。

### 2.2 GNSS 更新

```text
z = [E_gnss, N_gnss]
H = [I₂ 0]
y = z − H x⁻
S = H P⁻ Hᵀ + R
d² = yᵀ S⁻¹ y
若 d² > 9.21（2D 99%）→ 拒绝，不更新
否则 K = P⁻ Hᵀ S⁻¹，x = x⁻ + K y
```

- GNSS 更新频率默认 **1 Hz**，不是原始 10 Hz；10 Hz fix 只用来刷新最新值。
- `R` 优先用 `NavSatFix.position_covariance`；为 0 时用 `gnss_sigma`（默认 1.2 m
  仿真 / 1.5 m 实车）。
- `allow_yaw`：默认 `update_psi=false`，`ψ` 完全冻结在 `initial_psi/auto_align`
  的值；即使打开，也要求最近 10 s **净转角** ≥20°。位置新息的互协方差会让噪声
  慢慢旋转全局系；实测在 course 上让 GNSS 自由更新 ψ 会偏到 -25°，故默认关闭。

### 2.3 10 m 跳变与重锚

1. 新息门控先拒绝；
2. 连续拒绝且 `now − last_accept ≥ reanchor_time`（10 s）、LIO 位移
   ≥`reanchor_dist`（2 m）时，才把 GNSS 位置作为新的位置锚点（`reanchor`），
   位置协方差放大、`ψ` 保持；
3. 重锚后 5 s 内 `/gnss/align` 的 `health=REANCHOR`。

这保证单条 10 m 跳变永远不会直接改状态；只有“持续且伴随真实运动”的偏移才会
被接受。

---

## 3. 节点接口

| 项 | 值 |
| --- | --- |
| 可执行 | `ros2 run a3d_nav enu_bridge` |
| 订阅 | `/lio/odometry`（实际用 TF `map→base_link`）、`/lio/local_map`、`/gnss/fix` |
| 发布 | `/odom_enu`、`/enu/local_map`、`/gnss/align` |
| TF | `enu → map`（动态，10 Hz）；FAST-LIO 仍发布 `map → lio_body → base_link` |
| 频率 | EKF 10 Hz；局部图 5 Hz；GNSS 更新 1 Hz |

`/gnss/align` 是 JSON（String），字段包括 `health`、`psi_map_enu`、`tx/ty`、
`pos_sigma`、`d2`、`accepts/rejects`、`reject_streak`、`lio_pose`。

---

## 4. A3D/A3D-E 的改动

| 参数 | 值 |
| --- | --- |
| `map_frame` | `enu` |
| `local_map_topic` | `/enu/local_map` |
| `use_gnss_goal` | `false`（GNSS 只由 enu_bridge 消费） |
| `goal_x/goal_y` | ENU 坐标 |

因此：

- `a3d_node` 的 `dist/bearing` 直接是 ENU 全局量；
- `a3d_e_node` 的 `escape.goal`、相位、后侧点采样都在 ENU，不再受 LIO 漂移影响；
- A3D-E 的 ESCAPE 期间不再需要冻结“移动的 map 目标”（目标在 ENU 固定）。

FAST-LIO 的 `gnss_aid_enable` 已关闭，避免与 enu_bridge 双重修正。

---

## 5. 参数（仿真/实车）

| 参数 | 仿真默认 | 实车默认 | 说明 |
| --- | ---: | ---: | --- |
| `gnss_ref_mode` | `fixed` | `first` | ENU 原点 |
| `gnss_ref_lat/lon` | 39.9042/116.4074 | 0/0 | `fixed` 时使用 |
| `gnss_sigma` | 5.0 | 5.0 | 无 covariance 时的 σ（仿真浮动误差 5 m） |
| `gnss_update_hz` | 1.0 | 1.0 | 低频消费 |
| `initial_psi` | 0.0 | 0.0 | map→ENU 初始旋转 |
| `initial_yaw_sigma_deg` | 10 | 10 | 初始 ψ 不确定度 |
| `auto_align` | `false` | `false` | 5 m 后拟合一次 ψ；仿真 map≈ENU 时不需要 |
| `update_psi` | `false` | `false` | 实验项：足够转弯后让 GNSS 更新 ψ；默认冻结更稳 |
| `reanchor_time` | 10 s | 10 s | 重锚 probation |
| `reanchor_dist` | 2 m | 2 m | 重锚所需真实位移 |

实车首次使用建议：

1. 把车摆在已知朝向（例如车头朝 ENU `+x`），`initial_psi=0`；
2. 或先直行 15–20 m，再 `auto_align:=true` 估 `ψ`；
3. 看 `/gnss/align` 的 `health=GOOD`、`d2` 大多 <9、`pos_sigma` <1 m 再开始任务。

---

## 6. 已知限制

1. **单点 GNSS**：σ 1–2 m，`/odom_enu` 的绝对位置仍有米级误差；局部规划仍由
   LIO + 15 m 图保证，ENU 只负责全局目标/到达。
2. **初始 ψ 弱可观**：低速直线段无法从 GNSS 位置单独估 ψ；靠已知朝向或
   `auto_align` 的 5 m 拟合，后者在 LIO 漂移/GNSS 噪声下可能偏几度，默认关闭。
3. **只输出全局位姿，不做全局建图**：后续可用 `/odom_enu` + 关键帧局部图拼接，
   但回环/位姿图仍是独立工作。
4. **LIO 跳变**：单帧 >0.5 m 或 >0.6 rad 会被拒绝；连续跳变需要重启 LIO 或
   人工干预。
5. **GNSS 失锁**：`health=DEGRADED`，EKF 继续用 LIO 增量递推，误差随时间增长；
   恢复后经门控/重锚收敛。
6. **`a3d_course` 坡面仍是 LIO 的短板**：ENU 层能把目标/到达切到全局系，但
   FAST-LIO 在坡面可能一次漂 6–10 m；此时 GNSS 新息超过门控，EKF 先按 LIO
   递推，10 s 后才重锚。field/slalom 这类平地任务已验证到达；course 需要
   更强的 LIO/回环或更激进的退化检测，不是单靠 ENU 层能解决的。

---

## 7. 验证结果（2026-12-04，ENU B2）

| 场景 | 结果 | 真值终点误差 | 说明 |
| --- | --- | ---: | --- |
| `obst_field` (14,0) | **ARRIVED** 68.4 s | **0.33 m** | 平地，ENU 位姿与真值全程 <0.3 m |
| `obst_slalom3` (16,0) | **ARRIVED** 75.2 s | **0.30 m** | 平面急转，LIO 单独跑曾漂 30 m；ENU 层拉回 |
| `a3d_course` (22,0) | STALLED @120 s | — | 坡面 LIO 漂 6–10 m，GNSS 新息超门控，10 s 后重锚；仍待 LIO/回环改进 |

`obst_field` 与 `obst_slalom3` 的 `/gnss/align` 全程 `GOOD`，`d2` 大多 <2；
`a3d_course` 出现 `DEGRADED/REANCHOR`，属于 LIO 坡面退化的已知边界。

## 8. 命令

```bash
# 单元测试（无 ROS）
python3 -m pytest src/a3d_nav/test/test_gnss_align.py \
                  src/a3d_nav/test/test_enu_kf.py -q

# 仿真短程
OUT_BASE=$PWD/runs/enu_smoke TRUTH_LOG=$PWD/runs/enu_smoke/obst_field/a3de_enu/truth.csv \
  ./runs/run_one.sh obst_field a3de 65 enu 7 auto 14 0

# 看 ENU 状态
ros2 topic echo /gnss/align
ros2 topic hz /enu/local_map
ros2 run tf2_ros tf2_echo enu base_link
```

记录文件：`runs/<map>/<arm>_<tag>/enu.csv`（EKF 每帧状态、GNSS 残差、health）。
