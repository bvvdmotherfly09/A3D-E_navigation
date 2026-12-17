# experiments/ —— 实车与仿真实验记录

每个目录是一次（或一轮）实验的**可复现留档**：测试条件、原始 bag 的校验和、
诊断 CSV、生成脚本、图、以及结论。**原始 bag 一律不进 git**（体积大），
只记录路径 + sha256，需要时从板子 `~/work_space_A3DE/bags/` 取或拷 zip。

| 目录 | 时间 | 内容 | 关键结论 |
|---|---|---|---|
| [`2026-11-29_outdoor`](2026-11-29_outdoor/) | 11-29 室外首跑 | GNSS 门控、状态机时间线 | 三处修复：`yaw_source: auto`、GNSS 新息+重锚、看门狗可自愈 |
| [`2026-11-29_outdoor_run2`](2026-11-29_outdoor_run2/) | 11-29 室外第二跑 | 偏航 vs 里程计对比 | 同上（对照） |
| [`2026-11-30_outdoor`](2026-11-30_outdoor/) | 11-30 室外 | 「离目标 4 m 就不再靠近」的根因排查 | 位姿被 `map.clear()` 清成 (0,0)、启动自转第一段 ERR、`max_cell_height_range=0.45` 误截断 |
| [`2026-12-10_bench_v3`](2026-12-10_bench_v3/) | 12-10 实车（V3 栈） | 两条保留 ROSBAG + 5 张现场截图 | 「不停车」守住（除急停最长完全静止 0.7 s/0.1 s）；均未达目标；bag2 暴露重锚跳 3.5 m 与 yaw 毛刺 |
| [`2026-12-17_outdoor_v3`](2026-12-17_outdoor_v3/) | 12-17 室外（关掉 GNSS 位姿修正后） | 五段 ROSBAG + 自动取景回放截图 15 张 + 指标表 | **4 段全部 ARRIVED**（到点 0.85–0.90 m、ESCAPE/SCAN 0 帧）；改动前那段 ESCAPE 301 帧未达目标作对照；GNSS 位移观测偏小 5–10 倍，只留作 ENU 原点 |

## 通用约定

```
<日期>_<场景>/
├── README.md        测试条件、数据资产（路径 + sha256）、复现命令、结论摘要
├── ANALYSIS.md      详细论证（引用具体时间点与数值）
├── analysis/        脚本：export_csv.py（bag→CSV）、summarize.py、make_figures.py、诊断脚本
├── data/
│   ├── csv/         诊断子集（不落点云，只留统计量）
│   └── summary.json|md
└── figures/         自动生成的图 +（可选）screenshots/ 现场截图
```

复现一律先 `source /opt/ros/humble/setup.bash`（`export_csv.py` 用 rclpy 反序列化），
再按各自 README 的三行命令跑。回看原始数据用仓库根的 `./view_bag.sh`。
