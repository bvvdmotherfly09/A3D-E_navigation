#!/usr/bin/env bash
# ⚠ 仅用于 **旧链路（V2 / FAST-LIO）**。2026-12 起板上跑 V3
# （localmap_v15 + P0 + GNSS ENU，无 LIO），V3 的 a3d_node 里**没有**
# gnss_hold 参数，也不需要 fast_lio —— 对 V3 源码跑本脚本没有意义。
# 保留它只为回退到 V2 时能一键复原那两处上板补丁。
#
# 对 Host_Computer 的源码打"上板必需的补丁"（幂等，可重复跑）
#
#   ./apply_host_patches.sh <host_src_root> [--deskew]
#
#   <host_src_root>  ：origin/Host_Computer 源码根目录（里面有 src/a3d_nav、src/fast_lio）
#   --deskew         ：额外给 preprocess.cpp 的 default_handler 打"逐点时间去畸变"补丁
#
# 打 3 处补丁，导航算法逻辑一行不动：
#   1. fast_lio/CMakeLists.txt：Humble 不导出 ${<pkg>_TARGETS}，换成 ament_target_dependencies
#   2. a3d_node.py：GNSS 新鲜度窗口 0.5 s 硬编码 -> gnss_hold 参数（默认 0.5）。
#      板上 GNSS 固定 1 Hz（硬件能力，不可提频），0.5 s 窗口意味着目标方位校正
#      每秒只有一半时间生效、来回跳；实车把它设成 3.0 s（见 a3d_robot_overlay.yaml）。
#   3. (可选) preprocess.cpp：读 PointCloud2 的 timestamp 字段算 curvature，启用去畸变
set -euo pipefail

SRC="${1:-}"
DESKEW=0
[ "${2:-}" = "--deskew" ] && DESKEW=1
if [ -z "$SRC" ] || [ ! -d "$SRC/src/fast_lio" ]; then
  echo "用法: $0 <host_src_root> [--deskew]（里面应有 src/fast_lio）" >&2
  exit 2
fi

CM="$SRC/src/fast_lio/CMakeLists.txt"
echo "== 1) fast_lio/CMakeLists.txt：Humble 兼容 =="
python3 - "$CM" <<'PY'
import sys, re
p = sys.argv[1]
s = open(p).read()
if 'ament_target_dependencies(fastlio_mapping' in s:
    print('   已打过，跳过')
    raise SystemExit(0)
m = re.search(
    r"target_link_libraries\(fastlio_mapping\s*\n(\s*rclcpp::rclcpp\s*\n"
    r"(?:\s*\$\{\w+_TARGETS\}\s*\n)+)\s*\)", s)
if not m:
    print('   ! 没找到 ${*_TARGETS} 那段，请手工确认'); raise SystemExit(3)
s = s[:m.start()] + (
    "target_link_libraries(fastlio_mapping rclcpp::rclcpp)\n"
    "# ROS 2 Humble does not export ${<pkg>_TARGETS}; use ament_target_dependencies.\n"
    "ament_target_dependencies(fastlio_mapping\n"
    "  rclcpp sensor_msgs nav_msgs geometry_msgs std_srvs tf2_ros pcl_conversions)\n"
) + s[m.end():]
open(p, 'w').write(s)
print('   已改为 Humble 写法')
PY

echo "== 2) a3d_node.py：GNSS 新鲜度窗口 -> gnss_hold 参数 =="
A3DN="$SRC/src/a3d_nav/a3d_nav/a3d_node.py"
python3 - "$A3DN" <<'PY2'
import sys
p = sys.argv[1]
s = open(p).read()
if "gnss_hold" in s:
    print('   已打过，跳过'); raise SystemExit(0)
old_decl = "        self.gnss_topic = self.declare_parameter('gnss_topic', '/gnss/fix').value"
new_decl = (old_decl + "\n"
            "        # A3D: GNSS 新鲜度窗口。上游硬编码 0.5 s，适合 10 Hz GNSS；\n"
            "        # 板上 ATGM336H 固定 1 Hz，0.5 s 窗口会让目标方位校正每半秒\n"
            "        # 生效/失效来回跳。实车设 3.0（见 a3d_robot_overlay.yaml）。\n"
            "        self.gnss_hold = float(self.declare_parameter('gnss_hold', 0.5).value)")
if old_decl not in s:
    print('   ! gnss_topic 声明处与预期不同，请手工确认'); raise SystemExit(3)
s = s.replace(old_decl, new_decl, 1)
old_gate = ("        if self.use_gnss_goal and self.gnss_xy is not None"
            "                 and time.monotonic() - self.gnss_stamp < 0.5:")
new_gate = ("        if self.use_gnss_goal and self.gnss_xy is not None"
            "                 and time.monotonic() - self.gnss_stamp < self.gnss_hold:")
if old_gate not in s:
    print('   ! GNSS 新鲜度判断与预期不同，请手工确认'); raise SystemExit(3)
s = s.replace(old_gate, new_gate, 1)
open(p, 'w').write(s)
print('   已参数化（默认 0.5 s，实车用 gnss_hold: 3.0）')
PY2

if [ "$DESKEW" = "1" ]; then
  PRE="$SRC/src/fast_lio/src/preprocess.cpp"
  echo "== 3) preprocess.cpp：逐点时间去畸变 =="
  python3 - "$PRE" <<'PY'
import sys
p = sys.argv[1]
s = open(p).read()
if 'A3DE deskew patch' in s:
    print('   已打过，跳过'); raise SystemExit(0)
old_head = """  pcl::PointCloud<pcl::PointXYZI> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  if (plsize == 0)
    return;
  pl_surf.reserve(plsize);

  for(uint i = 0; i < plsize; ++i)
  {"""
new_head = """  pcl::PointCloud<pcl::PointXYZI> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  if (plsize == 0)
    return;
  pl_surf.reserve(plsize);

  /* ---- A3DE deskew patch ------------------------------------------------
     The Livox driver puts an absolute per-point 'timestamp' (float64, ns)
     next to x/y/z/intensity.  Reading it lets FAST-LIO undistort the scan
     (curvature is the per-point offset in ms).  Without it every point is
     treated as if captured at the scan end: at 0.8 rad/s a 0.1 s scan skews
     a 6 m point by ~24 cm, which is the same order as the map smear A3D is
     already fighting.  Missing field -> curvature stays 0 (old behaviour). */
  int ts_off = -1;
  for (const auto &f : msg->fields) {
    if (f.name == "timestamp" && f.datatype == 8 /* FLOAT64 */) {
      ts_off = static_cast<int>(f.offset);
    }
  }
  std::vector<double> pt_time;
  bool has_ts = false;
  if (ts_off >= 0 && static_cast<int>(msg->point_step) >= ts_off + 8) {
    pt_time.resize(plsize);
    for (int i = 0; i < plsize; ++i) {
      double v = 0.0;
      std::memcpy(&v, msg->data.data() + static_cast<size_t>(i) * msg->point_step + ts_off,
                  sizeof(double));
      pt_time[i] = v;
    }
    has_ts = (pt_time[plsize - 1] - pt_time[0]) > 1e6;   // >1 ms span
  }
  const double ts0 = has_ts ? pt_time[0] : 0.0;

  for(uint i = 0; i < plsize; ++i)
  {"""
if old_head not in s:
    print('   ! default_handler 结构与预期不同，请手工确认'); raise SystemExit(3)
s = s.replace(old_head, new_head, 1)
old_cur = """    added_pt.intensity = pl_orig.points[i].intensity;
    added_pt.curvature = 0.;"""
new_cur = """    added_pt.intensity = pl_orig.points[i].intensity;
    added_pt.curvature = has_ts ? static_cast<float>((pt_time[i] - ts0) * 1e-6) : 0.f;"""
if old_cur not in s:
    print('   ! 没找到 curvature 赋值，请手工确认'); raise SystemExit(3)
s = s.replace(old_cur, new_cur, 1)
if '#include <cstring>' not in s:
    s = s.replace('#include "preprocess.h"', '#include "preprocess.h"\n#include <cstring>', 1)
open(p, 'w').write(s)
print('   已加逐点时间去畸变')
PY
fi

echo "== 完成。接着编："
echo "   cd <ws> && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \\"
echo "     --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release"
