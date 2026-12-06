# V2.1 在 concave 地形的失败分析

> 日期：2026-12-06  
> 对照实验：V1.5（混合里程计 + 2.5D localmap） vs V2.1（FAST-LIO2 + 15 m 3D localmap + ENU）
> 场景：`a3d_concave.sdf`，目标 `(26, 0)`
> 结论：**V2 在 concave 的失败首先来自 3D localmap 的场表达，其次才是 FAST-LIO 在停死/逃逸时的 x/y 退化；不是 scan 或 ENU 目标层单独造成的。**

---

## 1. 实验条件

- 地形：concave，起点 `(0,0)`，目标 `(26,0)`，`spawn_z=auto`
- 算法：A3D-E（`escape_selector=sa`）
- 控制：两侧统一 **16 Hz**，`drive_mode=angle`，`control_mode=direct`，`v_max=0.28`
- Old（V1.5）：
  - 输入：`/odom` + IMU，`use_odom_twist=true`
  - **不再使用 `/odom_true` 作为算法输入**
  - 2.5D 高程图（0.15 m，R=15 m，距离窗 10 m）
- New（V2.1）：
  - FAST-LIO2 iEKF + 15 m 3D localmap
  - `enu_bridge`：LIO 帧间增量 + 1 Hz 门控 GNSS
  - A3D/A3D-E 在 ENU 下规划
- 真值：`/odom_true` 只由 `truth_log.py` 记录，不进入算法
- 结果目录：`runs/compare_v1v2/concave/`

---

## 2. 结果

| seed | Old V1.5 | New V2.1 |
| ---: | --- | --- |
| 1 | **ARRIVED**，560 s，真值误差 **0.372 m** | **STALLED**，464 s，真值误差 **14.404 m** |
| 2 | **ARRIVED**，538 s，真值误差 **0.389 m** | **wall_timeout**，805 s，真值误差 **15.390 m** |
| 3 | ARRIVED（真值误差 **0.432 m**；meta 因手动停止未写） | 未继续跑 |

Old 3/3 到达；New 0/2 到达，且终点误差 14–15 m。

---

## 3. 关键日志证据

### 3.1 先发生的是 A3D “无候选”，不是 LIO 大漂移

V2 concave s1，约 135 s：

```text
state=STALLED  x=11.13 y=-0.69
cells=0/144  hmax=0.00  map=23810
```

此时 LIO 与真值还只差约 0.5 m，但 A3D 已经 `h=0`、`cells=0`。

debug 快照 `snapshot_03.pkl`：

```text
cloud:  12174 points
counts: max 113 per cell
h:      all 0
ti:     all 0
```

关键点：**点云不是空的，每个 cell 也有点（counts > 0），但 TI 全为 0**。  
说明是 A3D 的坡度/高差门控把 cell 判成不可通行，而不是没有局部图。

相关参数：

- `max_cell_height_range = 0.45 m`
- `r_pitch_up_deg = 20`
- `r_pitch_down_deg = 12`
- `r_roll_deg = 10`
- `flatness_threshold = 0.92`

concave 的脊线/墙面在 3D 点云里保留为垂直结构；2.5D 高程图会把墙面压成顶面，因此 Old 仍能规划，New 在凹口直接失去所有候选。

### 3.2 LIO 漂移发生在 A3D 停死之后

V2 concave s1：

| 时间 | 真值 | LIO | 误差 |
| ---: | --- | --- | ---: |
| 100 s | (11.24, 1.11) | (10.77, 1.38) | 0.54 m |
| 140 s | (10.63, -0.63) | (10.35, -0.61) | 0.28 m |
| 150 s | (10.63, -0.63) | (14.78, -0.59) | **4.15 m** |
| 220 s | (10.63, -0.63) | (17.85, -3.15) | **7.65 m** |
| 400 s | (11.60, -0.01) | (-14.51, 8.11) | **27.3 m** |

V2 concave s2：

| 时间 | 真值 | LIO | 误差 |
| ---: | --- | --- | ---: |
| 100 s | (11.85, 0.97) | (11.34, 0.65) | 0.61 m |
| 140 s | (11.24, 1.76) | (14.23, 1.82) | 2.99 m |
| 220 s | (11.24, 1.76) | (4.87, -0.60) | 6.79 m |
| 800 s | (10.66, 1.29) | (30.61, -10.52) | **23.2 m** |

时间线：

```text
~120–135 s  A3D h 下降到 0，cells=0，机器人停住
~145 s      A3D-E 触发 D2 → ESCAPE
~150 s 起   FAST-LIO x/y 假平移开始累积
~350 s      s1 ABORT / STALLED
~800 s      s2 wall timeout
```

也就是说：**A3D 先因为 3D 图场表达停在凹口；停死后 FAST-LIO 在原地转向/逃逸中发生 x/y 退化，进一步把局部图与位姿拉散。**

### 3.3 ENU 桥没有救回来

V2 concave s1 的 `/gnss/align`：

```text
GOOD       2205 行
DEGRADED    777 行
REANCHOR    353 行
```

GNSS 新息 `d2` 多次达到 10–222；`/gnss/align` 拒绝大跳变并在约 10 s 后重锚：

```text
GNSS re-anchor after 10 rejects: E=10.71 N=0.27
GNSS re-anchor after 9 rejects:  E=11.14 N=-0.86
...
```

但重锚只改 ENU 的 E/N，不修复 FAST-LIO 的 `map` 和局部点云。  
此时 A3D 的 `h=0`、`cells=0` 已经持续，重锚无法恢复规划能力。

### 3.4 不是 scan 的问题

本轮 V2 launch 虽然 `scan_enabled=true`，但实际 `install/.../a3d_params.yaml` 仍是：

```yaml
scan_before_escape: false
```

原因是源码改了 `scan_before_escape: true`，但 **没有重新 build/symlink 安装配置**；`install` 里是旧拷贝。  
所以 V2 只执行了启动时的 360° scan，之后没有 escape scan。

另外单独跑了 **V2 concave + `scan_enabled=false`**：  
同样在约 147 s 出现 `cells=0`、`STALLED`，LIO 随后漂移。  
**因此 scan 不是根因。**

### 3.5 CPU 是次要放大因素

失败前后 V2：

```text
fr1:  10 Hz → 0.5–3 Hz
proc: 40–100 ms → 300–1100 ms
```

这是 FAST-LIO + A3D + Gazebo 在 4.3 GB 机器上的负载反馈，会加剧滞后；但 `cells=0` 在 `fr1≈3 Hz`、`proc≈150–300 ms` 时已经出现，说明它不是初始原因。

---

## 4. 根因层级

| 层级 | 问题 | 证据 |
| --- | --- | --- |
| **主因：3D 图场表达** | V2 的 3D 点云保留垂直墙面；A3D 的 `max_cell_height_range` + flatness 门控把所有 path 截断 | `counts>0` 但 `ti=0`、`h=0`、`cells=0` |
| **A3D-E 兜底不足** | 全扇区无候选后只进入 STALLED，靠 D2 触发 ESCAPE；没有“无候选时倒车/换向/重新观察”的主动兜底 | `best=-1`、`v_ratio=0` 持续 |
| **FAST-LIO 退化** | 凹口停死后原地转向/逃逸，x/y 不可观，产生假平移；局部图与位姿不一致 | LIO 0.3 m → 27 m；真值基本静止 |
| **ENU 桥** | 大漂移被门控拒绝，10 s 后重锚；只改 E/N，不修复 LIO `map` | d2 10–222、DEGRADED/REANCHOR |
| **Old V1.5 对照** | 2.5D 高程图把墙面压成顶面；混合里程计本地一致，凹口仍能规划 | Old 0.37/0.39/0.43 m 到达 |

---

## 5. 对实验的影响

32 组对照矩阵已在 concave 停止：

- Old 完成 3 个 seed；
- New 完成 2 个 seed，均失败；
- 未继续跑 slalom/trap/valley，避免用同一个未解决问题污染全部数据。

当前保留的数据：

```text
runs/compare_v1v2/concave/v1/concave/a3de_s1..s3/
runs/compare_v1v2/concave/v2/concave/a3de_s1..s2/
runs/v2_noscan_test/concave/a3de_s1/     # scan 关闭对照
```

---

## 6. 建议的修复顺序

### P0：先恢复 V2 在 concave 的可通行场

优先方案：**A3D 输入侧做 3D → 2.5D 顶面投影**

- 保留 FAST-LIO 位姿与 ENU 全局层；
- 把 15 m 3D 图按 `map_res` 投影成 2.5D 高度栅格（每格取最高点/中值）；
- A3D 的 `h/TFSI` 在该 2.5D 视图上计算，避免垂直墙面让 `ti` 全 0。

快速参数验证（治标，不作为最终方案）：

- `max_cell_height_range` 0.45 → 0.8/1.0；
- `flatness_threshold` 0.92 → 0.88–0.90；
- 必须在 concave 单场景验证，防止把垂直墙误判为可通行。

### P1：FAST-LIO 退化保护

- **ZUPT / rotation-only**：指令 `v≈0`、`|ω|>0` 时冻结或强约束 LIO x/y；
- **轮速速度先验**：用 `/odom` twist（带打滑协方差）约束平移，不积分位置；
- **跳变检测**：LIO 与 ENU/IMU 预测差超阈值时暂停 A3D、冻结局部图、重置/重建 LIO；
- **ENU 桥**：LIO 跳变时不要继续用跳变后的 `T_enu_map` 变换旧图；保持上一帧 `T` 并标记 `DEGRADED`。

### P2：A3D-E 兜底

- `cells=0` 持续 >N 帧时主动倒车/换向/重新观察，而不是只等 D2；
- `h=0` 时清除无效虚拟点，避免 ABORT 前空转；
- 将 `/gnss/align` 的 `health` 接入 A3D：`DEGRADED/REANCHOR` 时暂停规划或降速。

### P3：重跑顺序

1. 只跑 **V2 concave seed1** 验证修复；
2. 通过后再补 seed2/3，并恢复 32 组矩阵；
3. 若不通过，先解决 FAST-LIO 凹地形退化，不要继续扩实验。

---

## 7. 过程问题记录

- `a3d_params.yaml` 修改后没有重新 `colcon build`；`install` 是拷贝，导致 `scan_before_escape` 仍是 `false`。  
  以后实验前必须核对：
  ```bash
  grep -n "scan_before_escape\|scan_enabled" \
    install/a3d_nav/share/a3d_nav/config/a3d_params.yaml
  ```
- 32 组矩阵由 `runs/run_compare_32.sh` 编排；本次在 concave 后手动停止，未继续跑后续地形。
- 旧 V1.5 跑器 `runs/run_one_v1_odom.sh` 已改为 `/odom` + `use_odom_twist=true` + `control_rate_hz=16`，`/odom_true` 只进 truth log。
