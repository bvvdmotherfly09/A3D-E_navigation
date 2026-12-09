# V3：V1.5 2.5D + P0 yaw + GNSS ENU（无 LIO）

> **定位**：V1.5 的 2.5D 局部图 + P0 零偏补偿航向，输出从 `odom` 改为
> **GNSS ENU**；低频 GNSS 修正，不引入 FAST-LIO / M1 / M2。
>
> **部署归档**：`v3.1-deploy-ready`；`src/a3de_deploy/a3de_robot.launch.py` 已替换为 V3。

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

## 6. 实车部署：`a3de_deploy` 已替换为 V3

`src/a3de_deploy/a3de_robot.launch.py` 现在是 V3，不再启动 `fast_lio`、
`surface_builder`、`enu_bridge`。节点只有：

1. `a3de_odom`：`/a3d/motion_setpoint` + `/livox/imu` → `/odom` +
   `TF odom->base_link`；无编码器，指令+陀螺死推算，10–20 m 内可用；
2. `a3d_e_node`：`source=localmap_v15`，`localmap_frame=enu`，
   `yaw_source=fused`；`SourceV15` 发布 `TF enu->odom`；
3. `lower_bridge`：串口 `V,<l>,<r>` / 动作协议。

需要的外部输入：`/livox/lidar`（PointCloud2）、`/livox/imu`、
`/gnss/fix`。Livox 驱动不由此 launch 启动。

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py   # xfer_format:=1
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8 goal_y:=0
ros2 run a3de_deploy a3de_preflight --port /dev/a3de_lower
ros2 run a3de_deploy a3de_bench_turn --pose-topic /odom
```

局限：`a3de_odom` **没有轮速编码器**，打滑/侧滑不可观；P0 只修零偏，没有绝对
航向；1 m GNSS 的全局误差会进入末端真值。实车 2 km 前应换轮速编码器或加
双天线 RTK。详见 [../src/a3de_deploy/README.md](../src/a3de_deploy/README.md)。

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
