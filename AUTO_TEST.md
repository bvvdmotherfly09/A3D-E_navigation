# 底盘自动测试程序说明（前进 2 m → 原地 180° → 前进 2 m）

> 目的：让小车自动跑一段固定动作，验证 M1/M2 双电机、差速底盘、编码器、PID 与方向是否正确。
> 代码在 `Hiwonder/System/app.c` 里，上电自动执行一次。

## 1. 动作序列

| 阶段 | 动作 | 速度 | 目标 | 停止条件 |
|---|---|---|---|---|
| 0 | 上电等待 + IMU 静止校准 | — | — | 最多 5 s（等 yaw 可用） |
| 1 | 直线前进 | 250 mm/s | 2 m | 编码器累计里程 ≥ 2000 mm |
| 2 | 原地旋转（IMU yaw 闭环） | 先按 P 控制 0.25~0.8 rad/s | 从转向开始时的 yaw 起算 180° | yaw 误差 ≤ 1°（停稳后再低速微调） |
| 3 | 直线前进 | 250 mm/s | 2 m | 编码器累计里程 ≥ 2000 mm |
| 4 | 停车 | — | — | 动作结束 |

总耗时约 **25 秒**（含 1~2 s 静止校准、8 s 前进、约 5 s 转向、8 s 前进及稳定时间）。
测试期间状态屏照常刷新，可以看到左右电机实际 rps/PWM/编码值变化。

## 2. 底盘几何参数（按你提供的实测值）

| 参数 | 数值 | 说明 |
|---|---|---|
| 驱动轮半径 | **25 mm** → 轮径 **50 mm** | 直驱轮 |
| 两条履带中心距 | **150 mm** | 差速转向半径 = 75 mm |
| 履带接地长度 | 130 mm | 只影响摩擦/转向阻力，不参与运动学计算 |
| 履带接地总宽 | 190 mm | 两条履带外缘总宽 |
| 两条履带内侧间距 | 110 mm | 单条履带宽 = (190−110)/2 = 40 mm；中心距 = 110+40 = **150 mm**（与上面一致） |

已同步修改到代码：

- `Hiwonder/Chassis/chassis.h:28-30`：`TANKBLACK_WHEEL_DIAMETER=50.0`、`TANKBLACK_SHAFT_LENGTH=150.0`、修正系数 1.0；
- `Hiwonder/Portings/chassis_porting.c:64-69`：`tank_black` 改用 `TANKBLACK_*` 参数，并把 `base.chassis_type` 修正为 `CHASSIS_TYPE_TANKBLACK`。

> 注意：`tank_black` 原来误用了 JETTANK 的 54 mm/203.8 mm，这次一并修正；如果以后换车需要改回对应参数。

## 3. 控制原理（2 m 用编码器；180° 用 IMU yaw）

### 3.1 前进 2 m（编码器里程闭环）

```
轮子周长 = π × 50 mm = 157.08 mm
每圈编码计数 = 1980（JGB37：11 PPR × 4 倍频 × 45 减速比）

左轮：前进时编码递减 → 距离 = -(Δ计数) × 周长 / 1980
右轮：前进时编码递增 → 距离 = +(Δ计数) × 周长 / 1980

前进距离 = (左距离 + 右距离) / 2
```

- 直线段带方向修正：`wz = -1.5 × 左右轮里程差航向角`，限幅 ±0.3 rad/s，抵消两侧履带差异；
- 单段有超时保护（15 s）。

### 3.2 原地 180°（IMU yaw 简单 P 控制）

IMU 任务（`Hiwonder/Portings/imu_porting.c`）用 **Fusion AHRS** 把 QMI8658 的陀螺仪/加速度计融合成姿态：

- QMI8658 原始数据：加速度 m/s²、角速度 rad/s；
- 转成 Fusion 需要的单位：加速度 → g（÷9.80665），角速度 → °/s（×57.2958）；
- `FusionOffset` 先做约 1 s 静止陀螺零偏校准（所以测试开头会静止等待，见下）；
- `FusionAhrsUpdateNoMagnetometer()` 更新姿态，`FusionQuaternionToEuler()` 取 yaw（度）；
- 结果放进 `g_imu_snapshot.yaw_deg / yaw_valid / yaw_tick_ms`，供 app 控制使用。

> 没有磁力计，yaw 是相对角、会缓慢漂移；但这里只做“转向开始→结束”的短时间相对角度，足够准。

转向算法（`app.c: test_rotate()`）：

1. 等 `yaw_valid` 且数据新鲜（更新间隔 < 300 ms），最多等 5 s；
2. **记录转向开始前的 yaw 作为基准** `yaw_start`；
3. **方向探针**：先给 +wz 转 0.4 s（约 10°），看 yaw 变化方向，得到 `dir = ±1`（自动兼容 IMU 安装方向），
   目标角 = `yaw_start + dir × 180°`；
4. 循环（10 ms）：
   - `err = wrap(target - yaw)`（归一化到 ±180°）；
   - 误差 > 8° 用粗调限幅 0.8 rad/s，否则用细调限幅 0.25 rad/s；
   - `wz = dir × Kp × err(rad)`，Kp = 2.0，限幅后调用 `chassis->set_velocity(0, 0, wz)`；
   - `|err| ≤ 1°` 或超时 12 s 结束；
5. 停车等待 300 ms，再在 2 s 内用更低速（≤0.2 rad/s）做一次微调，抵消惯性过冲；
6. 若 IMU 不可用 / yaw 不新鲜 / 方向探针失败 → 自动回退到原来的“编码器差速旋转”算法。

### 3.3 关键代码位置

| 文件/函数 | 内容 |
|---|---|
| `Hiwonder/Portings/imu_porting.c` | Fusion AHRS 初始化、单位换算、yaw 更新到快照 |
| `Hiwonder/System/display_info.h` | 快照新增 `yaw_valid/yaw_deg/yaw_tick_ms` |
| `app.c: test_wrap_deg()` | 角度归一化 |
| `app.c: test_yaw_ready()` | yaw 有效且新鲜判断 |
| `app.c: test_rotate()` | yaw P 控制转向（含方向探针、微调、回退） |
| `app.c: test_rotate_encoder()` | IMU 不可用时的编码器回退算法 |
| `app.c: chassis_self_test()` | 先静止等 yaw 校准，再执行 前进→转向→前进 |
| `app.c: CHASSIS_SELF_TEST_ENABLE` | 自检总开关 |

## 4. 预期串口日志（COM5，115200）

```
[TEST] start: forward 2 m -> rotate 180 deg (IMU yaw) -> forward 2 m
[TEST] yaw ready=1, yaw=xx.xx deg
[TEST] forward done: target=2000.0 mm, actual=2000.x mm (L=2000.x R=2000.x)
[TEST] yaw rotate: start=xx.xx target=xxx.xx dir=+1
[TEST] rotate done (yaw): final=xxx.xx target=xxx.xx err=x.xx deg
[TEST] forward done: target=2000.0 mm, actual=2000.x mm (L=2000.x R=2000.x)
[TEST] all done
```

如果出现 `yaw not ready` / `yaw stale` / `fallback to encoder rotate`，说明 IMU 没有正常输出，
会自动使用编码器旋转（精度差一些），日志里会有对应提示。

（`DISP_DEBUG_LOG=1` 时还会每隔约 6 秒打印屏幕帧日志，属正常。）

## 5. 测试前检查与安全

1. **把车放在空旷地面**，前方/后方至少留 2.5 m，周围不要站人/放东西；
2. 打开**电机电源开关**（板上编号 1 的开关），确认电池电量充足；
3. 上电后**先不要动车**：程序会用 1~2 s 静止做 IMU 陀螺零偏校准（日志出现 `yaw ready=1`），
   随后自动开始前进；急停可直接关电机电源开关；
4. 先确认 M1/M2 接线和编码器方向（你已验证：前进左减右增，符合代码约定）；
5. 如果只想恢复正常遥控、不再每次上电自检：把 `app.c` 里的
   `CHASSIS_SELF_TEST_ENABLE` 改成 `0`，重新构建烧录即可。

## 6. 结果怎么判断 / 需要反馈什么

跑完后请量一下/观察：

1. 第一段和第三段实际前进距离是否约 2 m（用卷尺量履带起点）；
2. 中间是否接近原地旋转 180°（车头方向是否调头）；
3. 行驶是否基本走直线（允许少量偏差）；
4. 串口日志里 `actual` 数值（编码器计算值）。

如果实际距离偏差较大，可能原因与修正方法：

| 现象 | 可能原因 | 修正 |
|---|---|---|
| 实际距离比 2 m 长/短 | `ticks_per_circle`（1980）或轮径 50 mm 与实际不符 | 实测后按比例修正 `motors_param.h` 的 JGB37 ticks 或 `TEST_WHEEL_DIAMETER_MM` |
| 旋转角度不是 180° | 履带中心距不是 150 mm 或打滑 | 修正 `TANKBLACK_SHAFT_LENGTH` / `TEST_TRACK_WIDTH_MM` |
| 前进跑偏 | 两侧摩擦/电机差异 | 增大 `TEST_HEADING_KP`（如 2.0）或检查履带张紧 |
| 原地不动/编码器不变 | 电机电源未开、M1/M2 未接、编码器线松 | 检查供电与 6pin 接线 |

把实测距离、旋转角度和串口日志发我，我再按比例校准参数。
