# Round-3 消融：A3D 基线 vs A3D-E（真值里程计 + 中途快照）

> 本文件里的图是本地产物（`runs/<map>/<arm>/figs/`，被 .gitignore 忽略）。重新生成：`MPLCONFIGDIR=$PWD/runs/.mplconfig python3 runs/make_figs.py <run_dir>`，然后 `python3 runs/make_report.py`。

口径：`/odom_true`、`use_odom_twist=false`、关闭 360° 启动自转、`drive_mode=angle`+`control_mode=direct`、`dump_every=250`（12.5 s 一个快照）。到达判定 `dist<=0.5 m`（首次）。时间均为仿真时间。

| 场景/策略 | 结果 | 路径 m | 时长 s | 首次到达 s | 首次误差 m | 末端误差 m | 最近 m | STALLED 占比 | ESCAPE→ABORT | 诊断 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| valley/a3d | FAILED | 0.01 | 15 | — | — | 32.011 | 32.000 | 0% | — | terminal_FAILED |
| valley/a3d_auto | ARRIVED | 31.69 | 183 | 181 | 0.500 | 0.446 | 0.446 | 1% | — | terminal_ARRIVED |
| valley/a3d_diag12 | ARRIVED | 31.74 | 200 | 195 | 0.495 | 0.439 | 0.439 | 0% | — | terminal_ARRIVED |
| valley/a3d_v15 | ARRIVED | 31.75 | 168 | 167 | 0.496 | 0.396 | 0.396 | 0% | — | terminal_ARRIVED |
| valley/a3de | NAVIGATE | 0.13 | 167 | — | — | 32.126 | 32.000 | 0% | — | 车体不动（规划器仍有输出） |
| valley/a3de_sp12 | ARRIVED | 31.76 | 194 | 190 | 0.492 | 0.444 | 0.444 | 0% | — | terminal_ARRIVED |
| valley/a3de_v15_s1 | ARRIVED | 31.79 | 173 | 171 | 0.463 | 0.332 | 0.332 | 0% | — | terminal_ARRIVED |
| valley/a3de_v15_s2 | ARRIVED | 31.75 | 173 | 169 | 0.493 | 0.412 | 0.412 | 0% | — | terminal_ARRIVED |
| valley/a3de_v15_s3 | ARRIVED | 31.74 | 174 | 174 | 0.492 | 0.449 | 0.449 | 0% | — | terminal_ARRIVED |
| concave/a3d | FAILED | 11.87 | 77 | — | — | 14.396 | 14.372 | 0% | — | terminal_FAILED |
| concave/a3d_v15 | FAILED | 12.16 | 78 | — | — | 14.398 | 14.294 | 0% | — | terminal_FAILED |
| concave/a3de_s1 | STALLED | 45.06 | 352 | — | — | 15.750 | 14.325 | 1% | ESCAPE@99s → ABORT@355s | 逃逸期以 0.9 m 半径原地绕圈 |
| concave/a3de_s2 | STALLED | 31.30 | 349 | — | — | 19.915 | 14.323 | 0% | ESCAPE@80s → ABORT@354s | terminal_STALLED |
| concave/a3de_s3 | ARRIVED | 60.66 | 393 | 390 | 0.487 | 0.426 | 0.426 | 0% | ESCAPE@100s | terminal_ARRIVED |
| concave/a3de_v14_1 | ARRIVED | 65.07 | 465 | 465 | 0.492 | 0.475 | 0.475 | 0% | ESCAPE@128s | terminal_ARRIVED |
| concave/a3de_v14_2 | ARRIVED | 74.20 | 565 | 564 | 0.489 | 0.432 | 0.432 | 0% | ESCAPE@89s | terminal_ARRIVED |
| concave/a3de_v14_3 | ARRIVED | 71.42 | 538 | 534 | 0.494 | 0.346 | 0.345 | 0% | ESCAPE@89s | terminal_ARRIVED |
| concave/a3de_v15_s1 | ARRIVED | 54.86 | 372 | 369 | 0.487 | 0.340 | 0.340 | 0% | ESCAPE@86s | terminal_ARRIVED |
| concave/a3de_v15_s2 | ARRIVED | 67.78 | 501 | 498 | 0.484 | 0.340 | 0.340 | 0% | ESCAPE@89s | terminal_ARRIVED |
| concave/a3de_v15_s3 | ARRIVED | 86.54 | 640 | 637 | 0.436 | 0.379 | 0.379 | 0% | ESCAPE@127s | terminal_ARRIVED |
| slalom/a3d_v15 | ARRIVED | 31.13 | 184 | 182 | 0.485 | 0.336 | 0.336 | 0% | — | terminal_ARRIVED |
| slalom/a3de_v15_s1 | ARRIVED | 31.05 | 184 | 181 | 0.490 | 0.440 | 0.440 | 0% | — | terminal_ARRIVED |
| slalom/a3de_v15_s2 | ARRIVED | 30.93 | 183 | 180 | 0.494 | 0.357 | 0.357 | 0% | — | terminal_ARRIVED |
| slalom/a3de_v15_s3 | ARRIVED | 30.61 | 181 | 179 | 0.494 | 0.364 | 0.364 | 0% | — | terminal_ARRIVED |
| trap/a3d | FAILED | 3.97 | 28 | — | — | 18.135 | 18.133 | 0% | — | terminal_FAILED |
| trap/a3d_v15 | FAILED | 5.87 | 50 | — | — | 18.648 | 18.217 | 0% | — | terminal_FAILED |
| trap/a3de_n1 | ARRIVED | 48.98 | 331 | 331 | 0.495 | 0.457 | 0.457 | 0% | ESCAPE@82s | terminal_ARRIVED |
| trap/a3de_s1 | ARRIVED | 53.65 | 332 | 329 | 0.491 | 0.321 | 0.321 | 0% | ESCAPE@97s | terminal_ARRIVED |
| trap/a3de_s2 | ARRIVED | 46.97 | 316 | 316 | 0.488 | 0.463 | 0.463 | 0% | ESCAPE@100s | terminal_ARRIVED |
| trap/a3de_s3 | ARRIVED | 45.41 | 294 | 292 | 0.489 | 0.322 | 0.321 | 0% | ESCAPE@72s | terminal_ARRIVED |
| trap/a3de_v13 | STALLED | 44.29 | 381 | — | — | 27.394 | 17.554 | 1% | ESCAPE@147s → ABORT@385s | terminal_STALLED |
| trap/a3de_v14_2 | ARRIVED | 48.86 | 372 | 368 | 0.495 | 0.339 | 0.339 | 0% | ESCAPE@94s | terminal_ARRIVED |
| trap/a3de_v14_3 | ARRIVED | 47.51 | 351 | 348 | 0.486 | 0.340 | 0.340 | 0% | ESCAPE@116s | terminal_ARRIVED |
| trap/a3de_v15_s1 | ARRIVED | 50.87 | 341 | 339 | 0.490 | 0.339 | 0.339 | 0% | ESCAPE@132s | terminal_ARRIVED |
| trap/a3de_v15_s2 | ARRIVED | 75.48 | 503 | 499 | 0.494 | 0.369 | 0.369 | 0% | ESCAPE@147s | terminal_ARRIVED |
| trap/a3de_v15_s3 | ARRIVED | 62.59 | 405 | 403 | 0.485 | 0.333 | 0.333 | 0% | ESCAPE@79s | terminal_ARRIVED |

## valley/a3d

- 结论 **FAILED**
- 结束状态 **FAILED**，距目标 32.011 m（最近 32.000 m），路径 0.01 m，15 s，STALLED 占 0%
- 末端位置 (-0.01, -0.00)；stop=`terminal_FAILED`，wall 32 s，seed=7，spawn=0.65

![timeline](valley/a3d/figs/timeline.png)


![traj](valley/a3d/figs/traj.png)


![snapshots](valley/a3d/figs/snapshots.png)


![sectors](valley/a3d/figs/sectors.png)


## valley/a3d_auto

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.446 m（最近 0.446 m），路径 31.69 m，183 s，STALLED 占 1%
- 末端位置 (31.65, 0.27)；stop=`terminal_ARRIVED`，wall 200 s，seed=7，spawn=auto

![timeline](valley/a3d_auto/figs/timeline.png)


![traj](valley/a3d_auto/figs/traj.png)


![snapshots](valley/a3d_auto/figs/snapshots.png)


![sectors](valley/a3d_auto/figs/sectors.png)


## valley/a3d_diag12

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.439 m（最近 0.439 m），路径 31.74 m，200 s，STALLED 占 0%
- 末端位置 (31.61, 0.20)；stop=`terminal_ARRIVED`，wall 215 s，seed=7，spawn=1.2

![timeline](valley/a3d_diag12/figs/timeline.png)


![traj](valley/a3d_diag12/figs/traj.png)


![snapshots](valley/a3d_diag12/figs/snapshots.png)


![sectors](valley/a3d_diag12/figs/sectors.png)


## valley/a3d_v15

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.396 m（最近 0.396 m），路径 31.75 m，168 s，STALLED 占 0%
- 末端位置 (31.65, 0.19)；stop=`terminal_ARRIVED`，wall 185 s，seed=7，spawn=auto

![timeline](valley/a3d_v15/figs/timeline.png)


![traj](valley/a3d_v15/figs/traj.png)


![snapshots](valley/a3d_v15/figs/snapshots.png)


![sectors](valley/a3d_v15/figs/sectors.png)


## valley/a3de

- 结论 **NAVIGATE**（车体不动（规划器仍有输出））
- 结束状态 **NAVIGATE**，距目标 32.126 m（最近 32.000 m），路径 0.13 m，167 s，STALLED 占 0%
- 末端位置 (-0.13, -0.01)；stop=`no_motion_182s`，wall 183 s，seed=7，spawn=0.65
- 状态迁移：8s→NAVIGATE

![timeline](valley/a3de/figs/timeline.png)


![traj](valley/a3de/figs/traj.png)


![snapshots](valley/a3de/figs/snapshots.png)


![sectors](valley/a3de/figs/sectors.png)


## valley/a3de_sp12

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.444 m（最近 0.444 m），路径 31.76 m，194 s，STALLED 占 0%
- 末端位置 (31.67, 0.29)；stop=`terminal_ARRIVED`，wall 210 s，seed=7，spawn=1.2
- 状态迁移：8s→NAVIGATE，198s→ARRIVED

![timeline](valley/a3de_sp12/figs/timeline.png)


![traj](valley/a3de_sp12/figs/traj.png)


![snapshots](valley/a3de_sp12/figs/snapshots.png)


![sectors](valley/a3de_sp12/figs/sectors.png)


## valley/a3de_v15_s1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.332 m（最近 0.332 m），路径 31.79 m，173 s，STALLED 占 0%
- 末端位置 (31.68, 0.08)；stop=`terminal_ARRIVED`，wall 214 s，seed=1，spawn=auto
- 状态迁移：8s→NAVIGATE，179s→ARRIVED

![timeline](valley/a3de_v15_s1/figs/timeline.png)


![traj](valley/a3de_v15_s1/figs/traj.png)


![snapshots](valley/a3de_v15_s1/figs/snapshots.png)


![sectors](valley/a3de_v15_s1/figs/sectors.png)


## valley/a3de_v15_s2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.412 m（最近 0.412 m），路径 31.75 m，173 s，STALLED 占 0%
- 末端位置 (31.65, 0.22)；stop=`terminal_ARRIVED`，wall 200 s，seed=2，spawn=auto
- 状态迁移：8s→NAVIGATE，178s→ARRIVED

![timeline](valley/a3de_v15_s2/figs/timeline.png)


![traj](valley/a3de_v15_s2/figs/traj.png)


![snapshots](valley/a3de_v15_s2/figs/snapshots.png)


![sectors](valley/a3de_v15_s2/figs/sectors.png)


## valley/a3de_v15_s3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.449 m（最近 0.449 m），路径 31.74 m，174 s，STALLED 占 0%
- 末端位置 (31.61, 0.22)；stop=`terminal_ARRIVED`，wall 189 s，seed=3，spawn=auto
- 状态迁移：8s→NAVIGATE，181s→ARRIVED

![timeline](valley/a3de_v15_s3/figs/timeline.png)


![traj](valley/a3de_v15_s3/figs/traj.png)


![snapshots](valley/a3de_v15_s3/figs/snapshots.png)


![sectors](valley/a3de_v15_s3/figs/sectors.png)


## concave/a3d

- 结论 **FAILED**
- 结束状态 **FAILED**，距目标 14.396 m（最近 14.372 m），路径 11.87 m，77 s，STALLED 占 0%
- 末端位置 (11.61, 0.33)；stop=`terminal_FAILED`，wall 92 s，seed=7，spawn=2.75

![timeline](concave/a3d/figs/timeline.png)


![traj](concave/a3d/figs/traj.png)


![snapshots](concave/a3d/figs/snapshots.png)


![sectors](concave/a3d/figs/sectors.png)


## concave/a3d_v15

- 结论 **FAILED**
- 结束状态 **FAILED**，距目标 14.398 m（最近 14.294 m），路径 12.16 m，78 s，STALLED 占 0%
- 末端位置 (11.61, 0.48)；stop=`terminal_FAILED`，wall 118 s，seed=7，spawn=auto

![timeline](concave/a3d_v15/figs/timeline.png)


![traj](concave/a3d_v15/figs/traj.png)


![snapshots](concave/a3d_v15/figs/snapshots.png)


![sectors](concave/a3d_v15/figs/sectors.png)


## concave/a3de_s1

- 结论 **ABORT**（逃逸期以 0.9 m 半径原地绕圈）
- 结束状态 **STALLED**，距目标 15.750 m（最近 14.325 m），路径 45.06 m，352 s，STALLED 占 1%
- 末端位置 (10.26, -0.66)；stop=`terminal_STALLED`，wall 427 s，seed=1，spawn=2.75
- 状态迁移：7s→NAVIGATE，99s→ESCAPE，355s→ABORT
- 逃逸触发原因：`D3 -> ESCAPE sector 9 (sa)`

![timeline](concave/a3de_s1/figs/timeline.png)


![traj](concave/a3de_s1/figs/traj.png)


![snapshots](concave/a3de_s1/figs/snapshots.png)


![sectors](concave/a3de_s1/figs/sectors.png)


## concave/a3de_s2

- 结论 **ABORT**
- 结束状态 **STALLED**，距目标 19.915 m（最近 14.323 m），路径 31.30 m，349 s，STALLED 占 0%
- 末端位置 (7.73, -7.92)；stop=`terminal_STALLED`，wall 394 s，seed=2，spawn=2.75
- 状态迁移：7s→NAVIGATE，80s→ESCAPE，354s→ABORT
- 逃逸触发原因：`D3 -> ESCAPE sector 3 (sa)`

![timeline](concave/a3de_s2/figs/timeline.png)


![traj](concave/a3de_s2/figs/traj.png)


![snapshots](concave/a3de_s2/figs/snapshots.png)


![sectors](concave/a3de_s2/figs/sectors.png)


## concave/a3de_s3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.426 m（最近 0.426 m），路径 60.66 m，393 s，STALLED 占 0%
- 末端位置 (25.68, -0.28)；stop=`terminal_ARRIVED`，wall 433 s，seed=3，spawn=2.75
- 状态迁移：8s→NAVIGATE，100s→ESCAPE，250s→NAVIGATE，398s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 10 (sa)`

![timeline](concave/a3de_s3/figs/timeline.png)


![traj](concave/a3de_s3/figs/traj.png)


![snapshots](concave/a3de_s3/figs/snapshots.png)


![sectors](concave/a3de_s3/figs/sectors.png)


## concave/a3de_v14_1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.475 m（最近 0.475 m），路径 65.07 m，465 s，STALLED 占 0%
- 末端位置 (25.65, -0.32)；stop=`terminal_ARRIVED`，wall 546 s，seed=1，spawn=2.75
- 状态迁移：8s→NAVIGATE，128s→ESCAPE，320s→NAVIGATE，472s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 15 (sa)`

![timeline](concave/a3de_v14_1/figs/timeline.png)


![traj](concave/a3de_v14_1/figs/traj.png)


![snapshots](concave/a3de_v14_1/figs/snapshots.png)


![sectors](concave/a3de_v14_1/figs/sectors.png)


## concave/a3de_v14_2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.432 m（最近 0.432 m），路径 74.20 m，565 s，STALLED 占 0%
- 末端位置 (25.70, -0.31)；stop=`terminal_ARRIVED`，wall 623 s，seed=2，spawn=2.75
- 状态迁移：8s→NAVIGATE，89s→ESCAPE，435s→NAVIGATE，571s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 3 (sa)`

![timeline](concave/a3de_v14_2/figs/timeline.png)


![traj](concave/a3de_v14_2/figs/traj.png)


![snapshots](concave/a3de_v14_2/figs/snapshots.png)


![sectors](concave/a3de_v14_2/figs/sectors.png)


## concave/a3de_v14_3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.346 m（最近 0.345 m），路径 71.42 m，538 s，STALLED 占 0%
- 末端位置 (25.77, -0.25)；stop=`terminal_ARRIVED`，wall 625 s，seed=3，spawn=2.75
- 状态迁移：8s→NAVIGATE，89s→ESCAPE，391s→NAVIGATE，542s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 4 (sa)`

![timeline](concave/a3de_v14_3/figs/timeline.png)


![traj](concave/a3de_v14_3/figs/traj.png)


![snapshots](concave/a3de_v14_3/figs/snapshots.png)


![sectors](concave/a3de_v14_3/figs/sectors.png)


## concave/a3de_v15_s1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.340 m（最近 0.340 m），路径 54.86 m，372 s，STALLED 占 0%
- 末端位置 (25.79, -0.27)；stop=`terminal_ARRIVED`，wall 436 s，seed=1，spawn=auto
- 状态迁移：8s→NAVIGATE，86s→ESCAPE，252s→NAVIGATE，377s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 4 (sa)`

![timeline](concave/a3de_v15_s1/figs/timeline.png)


![traj](concave/a3de_v15_s1/figs/traj.png)


![snapshots](concave/a3de_v15_s1/figs/snapshots.png)


![sectors](concave/a3de_v15_s1/figs/sectors.png)


## concave/a3de_v15_s2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.340 m（最近 0.340 m），路径 67.78 m，501 s，STALLED 占 0%
- 末端位置 (25.76, -0.24)；stop=`terminal_ARRIVED`，wall 557 s，seed=2，spawn=auto
- 状态迁移：8s→NAVIGATE，89s→ESCAPE，375s→NAVIGATE，505s→ARRIVED
- 逃逸触发原因：`D4 -> ESCAPE sector 2 (sa)`

![timeline](concave/a3de_v15_s2/figs/timeline.png)


![traj](concave/a3de_v15_s2/figs/traj.png)


![snapshots](concave/a3de_v15_s2/figs/snapshots.png)


![sectors](concave/a3de_v15_s2/figs/sectors.png)


## concave/a3de_v15_s3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.379 m（最近 0.379 m），路径 86.54 m，640 s，STALLED 占 0%
- 末端位置 (25.79, 0.31)；stop=`terminal_ARRIVED`，wall 746 s，seed=3，spawn=auto
- 状态迁移：8s→NAVIGATE，127s→ESCAPE，501s→NAVIGATE，645s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 18 (sa)`

![timeline](concave/a3de_v15_s3/figs/timeline.png)


![traj](concave/a3de_v15_s3/figs/traj.png)


![snapshots](concave/a3de_v15_s3/figs/snapshots.png)


![sectors](concave/a3de_v15_s3/figs/sectors.png)


## slalom/a3d_v15

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.336 m（最近 0.336 m），路径 31.13 m，184 s，STALLED 占 0%
- 末端位置 (28.10, 0.32)；stop=`terminal_ARRIVED`，wall 213 s，seed=7，spawn=auto

![timeline](slalom/a3d_v15/figs/timeline.png)


![traj](slalom/a3d_v15/figs/traj.png)


![snapshots](slalom/a3d_v15/figs/snapshots.png)


![sectors](slalom/a3d_v15/figs/sectors.png)


## slalom/a3de_v15_s1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.440 m（最近 0.440 m），路径 31.05 m，184 s，STALLED 占 0%
- 末端位置 (28.26, 0.35)；stop=`terminal_ARRIVED`，wall 199 s，seed=1，spawn=auto
- 状态迁移：8s→NAVIGATE，189s→ARRIVED

![timeline](slalom/a3de_v15_s1/figs/timeline.png)


![traj](slalom/a3de_v15_s1/figs/traj.png)


![snapshots](slalom/a3de_v15_s1/figs/snapshots.png)


![sectors](slalom/a3de_v15_s1/figs/sectors.png)


## slalom/a3de_v15_s2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.357 m（最近 0.357 m），路径 30.93 m，183 s，STALLED 占 0%
- 末端位置 (28.05, 0.35)；stop=`terminal_ARRIVED`，wall 208 s，seed=2，spawn=auto
- 状态迁移：8s→NAVIGATE，188s→ARRIVED

![timeline](slalom/a3de_v15_s2/figs/timeline.png)


![traj](slalom/a3de_v15_s2/figs/traj.png)


![snapshots](slalom/a3de_v15_s2/figs/snapshots.png)


![sectors](slalom/a3de_v15_s2/figs/sectors.png)


## slalom/a3de_v15_s3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.364 m（最近 0.364 m），路径 30.61 m，181 s，STALLED 占 0%
- 末端位置 (28.12, 0.34)；stop=`terminal_ARRIVED`，wall 220 s，seed=3，spawn=auto
- 状态迁移：8s→NAVIGATE，187s→ARRIVED

![timeline](slalom/a3de_v15_s3/figs/timeline.png)


![traj](slalom/a3de_v15_s3/figs/traj.png)


![snapshots](slalom/a3de_v15_s3/figs/snapshots.png)


![sectors](slalom/a3de_v15_s3/figs/sectors.png)


## trap/a3d

- 结论 **FAILED**
- 结束状态 **FAILED**，距目标 18.135 m（最近 18.133 m），路径 3.97 m，28 s，STALLED 占 0%
- 末端位置 (3.87, -0.11)；stop=`terminal_FAILED`，wall 41 s，seed=7，spawn=2.4

![timeline](trap/a3d/figs/timeline.png)


![traj](trap/a3d/figs/traj.png)


![snapshots](trap/a3d/figs/snapshots.png)


![sectors](trap/a3d/figs/sectors.png)


## trap/a3d_v15

- 结论 **FAILED**
- 结束状态 **FAILED**，距目标 18.648 m（最近 18.217 m），路径 5.87 m，50 s，STALLED 占 0%
- 末端位置 (3.46, 2.04)；stop=`terminal_FAILED`，wall 73 s，seed=7，spawn=auto

![timeline](trap/a3d_v15/figs/timeline.png)


![traj](trap/a3d_v15/figs/traj.png)


![snapshots](trap/a3d_v15/figs/snapshots.png)


![sectors](trap/a3d_v15/figs/sectors.png)


## trap/a3de_n1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.457 m（最近 0.457 m），路径 48.98 m，331 s，STALLED 占 0%
- 末端位置 (21.72, 0.36)；stop=`terminal_ARRIVED`，wall 347 s，seed=1，spawn=2.4
- 状态迁移：8s→NAVIGATE，82s→ESCAPE，198s→NAVIGATE，339s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 22 (sa)`

![timeline](trap/a3de_n1/figs/timeline.png)


![traj](trap/a3de_n1/figs/traj.png)


![snapshots](trap/a3de_n1/figs/snapshots.png)


![sectors](trap/a3de_n1/figs/sectors.png)


## trap/a3de_s1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.321 m（最近 0.321 m），路径 53.65 m，332 s，STALLED 占 0%
- 末端位置 (21.72, -0.15)；stop=`terminal_ARRIVED`，wall 433 s，seed=1，spawn=2.4
- 状态迁移：8s→NAVIGATE，97s→ESCAPE，204s→NAVIGATE，337s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 5 (sa)`

![timeline](trap/a3de_s1/figs/timeline.png)


![traj](trap/a3de_s1/figs/traj.png)


![snapshots](trap/a3de_s1/figs/snapshots.png)


![sectors](trap/a3de_s1/figs/sectors.png)


## trap/a3de_s2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.463 m（最近 0.463 m），路径 46.97 m，316 s，STALLED 占 0%
- 末端位置 (21.58, -0.19)；stop=`terminal_ARRIVED`，wall 348 s，seed=2，spawn=2.4
- 状态迁移：8s→NAVIGATE，100s→ESCAPE，198s→NAVIGATE，324s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 23 (sa)`

![timeline](trap/a3de_s2/figs/timeline.png)


![traj](trap/a3de_s2/figs/traj.png)


![snapshots](trap/a3de_s2/figs/snapshots.png)


![sectors](trap/a3de_s2/figs/sectors.png)


## trap/a3de_s3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.322 m（最近 0.321 m），路径 45.41 m，294 s，STALLED 占 0%
- 末端位置 (21.78, 0.23)；stop=`terminal_ARRIVED`，wall 327 s，seed=3，spawn=2.4
- 状态迁移：8s→NAVIGATE，72s→ESCAPE，174s→NAVIGATE，300s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 17 (sa)`

![timeline](trap/a3de_s3/figs/timeline.png)


![traj](trap/a3de_s3/figs/traj.png)


![snapshots](trap/a3de_s3/figs/snapshots.png)


![sectors](trap/a3de_s3/figs/sectors.png)


## trap/a3de_v13

- 结论 **ABORT**
- 结束状态 **STALLED**，距目标 27.394 m（最近 17.554 m），路径 44.29 m，381 s，STALLED 占 1%
- 末端位置 (1.74, 18.44)；stop=`terminal_STALLED`，wall 503 s，seed=1，spawn=2.4
- 状态迁移：7s→NAVIGATE，147s→ESCAPE，385s→ABORT
- 逃逸触发原因：`D3 -> ESCAPE sector 16 (sa)`

![timeline](trap/a3de_v13/figs/timeline.png)


![traj](trap/a3de_v13/figs/traj.png)


![snapshots](trap/a3de_v13/figs/snapshots.png)


![sectors](trap/a3de_v13/figs/sectors.png)


## trap/a3de_v14_2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.339 m（最近 0.339 m），路径 48.86 m，372 s，STALLED 占 0%
- 末端位置 (21.73, -0.21)；stop=`terminal_ARRIVED`，wall 544 s，seed=2，spawn=2.4
- 状态迁移：7s→NAVIGATE，94s→ESCAPE，249s→NAVIGATE，375s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 0 (sa)`

![timeline](trap/a3de_v14_2/figs/timeline.png)


![traj](trap/a3de_v14_2/figs/traj.png)


![snapshots](trap/a3de_v14_2/figs/snapshots.png)


![sectors](trap/a3de_v14_2/figs/sectors.png)


## trap/a3de_v14_3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.340 m（最近 0.340 m），路径 47.51 m，351 s，STALLED 占 0%
- 末端位置 (21.73, -0.20)；stop=`terminal_ARRIVED`，wall 415 s，seed=3，spawn=2.4
- 状态迁移：6s→NAVIGATE，116s→ESCAPE，227s→NAVIGATE，354s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 2 (sa)`

![timeline](trap/a3de_v14_3/figs/timeline.png)


![traj](trap/a3de_v14_3/figs/traj.png)


![snapshots](trap/a3de_v14_3/figs/snapshots.png)


![sectors](trap/a3de_v14_3/figs/sectors.png)


## trap/a3de_v15_s1

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.339 m（最近 0.339 m），路径 50.87 m，341 s，STALLED 占 0%
- 末端位置 (21.67, -0.10)；stop=`terminal_ARRIVED`，wall 378 s，seed=1，spawn=auto
- 状态迁移：8s→NAVIGATE，132s→ESCAPE，240s→NAVIGATE，347s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 9 (sa)`

![timeline](trap/a3de_v15_s1/figs/timeline.png)


![traj](trap/a3de_v15_s1/figs/traj.png)


![snapshots](trap/a3de_v15_s1/figs/snapshots.png)


![sectors](trap/a3de_v15_s1/figs/sectors.png)


## trap/a3de_v15_s2

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.369 m（最近 0.369 m），路径 75.48 m，503 s，STALLED 占 0%
- 末端位置 (21.67, -0.17)；stop=`terminal_ARRIVED`，wall 548 s，seed=2，spawn=auto
- 状态迁移：8s→NAVIGATE，147s→ESCAPE，348s→NAVIGATE，508s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 17 (sa)`

![timeline](trap/a3de_v15_s2/figs/timeline.png)


![traj](trap/a3de_v15_s2/figs/traj.png)


![snapshots](trap/a3de_v15_s2/figs/snapshots.png)


![sectors](trap/a3de_v15_s2/figs/sectors.png)


## trap/a3de_v15_s3

- 结论 **ARRIVED**
- 结束状态 **ARRIVED**，距目标 0.333 m（最近 0.333 m），路径 62.59 m，405 s，STALLED 占 0%
- 末端位置 (21.68, -0.09)；stop=`terminal_ARRIVED`，wall 463 s，seed=3，spawn=auto
- 状态迁移：8s→NAVIGATE，79s→ESCAPE，257s→NAVIGATE，411s→ARRIVED
- 逃逸触发原因：`D3 -> ESCAPE sector 15 (sa)`

![timeline](trap/a3de_v15_s3/figs/timeline.png)


![traj](trap/a3de_v15_s3/figs/traj.png)


![snapshots](trap/a3de_v15_s3/figs/snapshots.png)


![sectors](trap/a3de_v15_s3/figs/sectors.png)

