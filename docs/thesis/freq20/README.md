# 20 Hz 控制频率测试（第四场景 slalom）

## 1. 优化

- **规划与 10 Hz 雷达解耦**：`a3d_node` 的雷达回调只做 TF/IMU 水平化、15 m 局部
  SLAM 插入和 6 m 点云缓存；新增 `control_rate_hz=20` 定时器，用最近一帧 6 m
  点云重复规划，避免每个控制周期重做地图提取。
- **每帧一次素降采样**：`a3d_voxel=0.20 m`，在雷达回调里执行一次，20 Hz 定时器
  直接复用；不再对同一帧重复降采样。
- 保留 DBSCAN 遮挡/断崖截断、N=24、r_max=6 m、sigmoid λ、flatness=0.93。
- 下位机默认 `control_mode=direct`，`V` 以 30 Hz 下发。

## 2. 结果（slalom，28 m）

| 指标 | 值 |
| --- | ---: |
| 路径长度 | **28.22 m** |
| 仿真时间 | 220.1 s |
| 终点误差 | **0.442 m** |
| 到达 ≤0.5 m | ✅ |
| 控制频率中位数 | **20.00 Hz** |
| 控制频率均值 / P5 | 19.97 / 19.23 Hz |
| A3D 单帧耗时中位数 | **28.9 ms** |
| 单帧耗时均值 / P95 | 29.55 / 40.36 ms |

- 20 Hz 周期为 50 ms；P95 40.4 ms 仍低于周期，偶尔的 >40 ms 尖峰未造成
  持续掉频；
- 优化前 N=24/r_max=6 的日志为 42–56 ms，本次中位数降到 28.9 ms。

![control](control_performance.png)

![trajectory](trajectory_20hz.png)

## 3. 说明

- 这是**第四个场景 slalom**；使用 `startup_spin=false`、direct V、路径硬门控。
- 旧 `docs/thesis/latest/slalom/` 是 10 Hz、无 flatness 门控的数据，不能直接与
  本次 20 Hz 结果做单变量对比；本次只报告当前策略的性能。
- 峰值耗时出现在 DBSCAN/地图点数较多的时刻；进一步提高到 25–30 Hz 需要把
  DBSCAN 也做成跨路径共享或异步线程，当前 20 Hz 已满足要求。

## 4. 文件

- `slalom_20hz.csv`：20 Hz 全量日志；
- `slalom_20hz.log`：节点/仿真日志（含 proc）；
- `summary.json`：本页指标；
- `make_freq20.py`：复现控制频率/耗时图；
- `control_performance.png`、`trajectory_20hz.png`。
