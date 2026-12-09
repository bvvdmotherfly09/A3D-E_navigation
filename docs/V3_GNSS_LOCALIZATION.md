# V3：V1.5 2.5D + P0 yaw + GNSS ENU（无 LIO）

> **定位**：V1.5 的 2.5D 局部图 + P0 零偏补偿航向，输出从 `odom` 改为
> **GNSS ENU**；低频 GNSS 修正，不引入 FAST-LIO / M1 / M2。

## 1. 数据流

```text
/livox/imu ──► YawFusion（P0：ZARU + 零偏补偿）──► yaw
/odom ───────► LocalMap（0.15 m，R=15 m，10 m 距离窗，仍以 odom 为原点）
                    │
                    ├─ pose_odom, world_odom
                    │
/gnss/fix ──► 1 s 中值 ──► EnuEkf [E, N, psi] ──► 1 Hz 门控更新
                    │
                    └─ p_enu = R(psi) p_odom + t
                       yaw_enu = yaw_odom + psi
                    │
                    ├─ A3D/A3D-E：map_frame=enu
                    ├─ /a3d/odometry：frame=enu
                    └─ TF enu -> odom
```

关键点：

- **局部图仍在 odom**，避免 GNSS 噪声每帧扭曲 2.5D 表面；
- **A3D 在 ENU 规划**，`goal_x/goal_y` 是 GNSS ENU 坐标；
- **GNSS 只做低频位置修正**：10 Hz 原始 fix 先做 ~1 s 中值，再 1 Hz 进 EKF；
- **航向仍由 P0 IMU** 提供，GNSS 位置不直接改 `psi`（`gnss_update_psi=false`）；
- **没有 LIO 进程**，`a3d_compare.launch.py` 在 `source:=localmap_v15` 下不启动
  `fast_lio`、`surface_builder`、`enu_bridge`。

## 2. 新增参数

| 参数 | 默认 | 含义 |
| --- | ---: | --- |
| `localmap_frame` | `odom` | `odom` 历史基线；`enu` 为 V3 |
| `gnss_topic` | `/gnss/fix` | NavSatFix |
| `gnss_ref_mode` | `first` | `first` 用前 10 帧中值定原点；`fixed` 用参数经纬度 |
| `gnss_sigma` | `1.0` | 无协方差时的量测 sigma [m] |
| `gnss_min_sigma` | `0.60` | 中值后的下限，避免过度自信 |
| `gnss_update_hz` | `1.0` | 低频修正 |
| `gnss_window` | `10` | 10 Hz × 1 s |
| `gnss_min_fixes` | `5` | 初始化/中值最少帧数 |
| `gnss_max_age` | `0.5` | fix 过期 [s] |
| `gnss_gate_chi2` | `13.8` | 2D 门限（约 3.7σ，适配 1 m GNSS） |
| `initial_psi` | `0.0` | odom→ENU 的初始帧旋转；实车按已知朝向设置 |
| `gnss_update_psi` | `false` | 是否允许 GNSS 更新 `psi` |

> ENU 原点用**前 10 帧中值**而不是第一帧：单帧 1 m 噪声会变成永久全局偏移。
> 实测中值把原点误差从 ~1.2 m 压到 ~0.3–0.5 m。

## 3. 运行

```bash
# 一行 preset
./runs/compare/run_v3.sh obst_field 180 v3 7

# 等价手动
LOCALMAP_FRAME=enu YAW_SOURCE=fused \
  ./runs/compare/run_compare.sh v15 obst_field 180 v3 7
```

日志里应看到：

```text
SourceV15: ... yaw=fused frame=enu
A3D ready: ... frame=enu
V15 ENU origin lat=... lon=... (first)
V15 ENU initialised: E=... N=... psi=+0.0deg
```

## 4. 仿真结果（1 m GNSS，1 m 到达，16 Hz，scan off）

| 世界 | 次数 | 规划到达 | 真值 ≤1 m | 位置 RMSE（对真值） | 备注 |
| --- | ---: | ---: | ---: | ---: | --- |
| `flat` | 4 | 4/4 | 3/4 | 0.12–0.92 m | seed2 真值 1.10 m |
| `obst_field` | 4 | 4/4 | 4/4 | 0.38–1.02 m | 真值 0.26–0.83 m |
| `a3d_course` | 1 | 1/1 | 1/1 | 1.01 m | 真值 0.22 m |
| `obst_slalom3` | 2 | 2/2 | 0/2 | 0.44–0.96 m | 真值 1.14/1.24 m |
| `concave` | 2 | 1/2 | 1/2 | 0.77–1.01 m | seed2 到达 0.53 m；seed1 STALLED |

合计：规划 **12/13**，真值 **9/13**。

**读法**：

- 1 m GNSS 的绝对误差会直接进入“真值到达”，窄门/凹腔末端 1.1–1.2 m
  是正常量级，不是 A3D 不会走；
- V1.5 无 GNSS 时 slalom 真值 0.92 m 更好，因为 odom 局部相对精度高；
  V3 换来的是**全局 ENU 坐标**和**无 LIO 依赖**；
- 凹腔 seed1 仍可能 STALLED，V1.5 本身也有 1/3 失败；V3 不保证消除
  A3D-E 的逃逸随机性。

## 5. 与 V1.5 / V2 的关系

| 版本 | 局部图 | 航向 | 全局坐标 | LIO |
| --- | --- | --- | --- | --- |
| V1.5 | 2.5D odom | IMU/P0 | 无 | 无 |
| V2 | 3D M1 + 2.5D M2 | FAST-LIO | ENU | 有 |
| **V3** | **2.5D odom** | **IMU/P0** | **ENU** | **无** |

V3 是“V1.5 的稳定性 + GNSS 全局坐标”，不是 V2 的替代；V2 在几何丰富场景
仍有优势。

## 6. 实车接入还需要

V3 的 `SourceV15` 需要：

1. 轮速 `/odom`（`nav_msgs/Odometry`，含 `twist.linear/angular`）；
2. `/livox/imu` 与 `/livox/lidar/points`；
3. `/gnss/fix`；
4. `odom -> base_link` TF（或由轮速节点发布）；
5. `enu -> odom` 由 `SourceV15` 发布。

当前 `a3de_deploy` 默认仍是 V2（FAST-LIO2 + M2 + ENU），因为 V2 的部署层已经
有 preflight/串口/标定；V3 的实车 launch 需要先把轮速 odom 接进来，属于下一步
集成工作。**仿真 V3 已确认不启动 LIO。**

## 7. 复现命令

```bash
# V3（ENU）
./runs/compare/run_v3.sh flat 150 v3 7
./runs/compare/run_v3.sh obst_field 180 v3 7
./runs/compare/run_v3.sh a3d_course 300 v3 1

# 对照：V1.5 odom
LOCALMAP_FRAME=odom YAW_SOURCE=fused \
  ./runs/compare/run_compare.sh v15 flat 150 v15 7
```
