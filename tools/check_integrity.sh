#!/usr/bin/env bash
# 对照 git 仓库检查工作区「运行完整性」：文件是否漂移、环境是否齐、包能否导入。
#
#   ./check_integrity.sh            # 逐项检查，最后给 PASS/FAIL 汇总
#   ./check_integrity.sh --fix      # 发现漂移时，用 git 里的版本覆盖本地（只覆盖，不删文件）
#
# 判定基准：A3D-E_navigation 仓库的 integration-final 分支（V2 实车基线）。
# **V3（v3-board）与它已经分叉**：拿 integration-final 当基准去比，V3 的
# web_ui.py / run_a3de.sh / a3d_pc_win.py 会一直显示"漂移"，而 `--fix` 会把
# 它们**降级回 V2 版本**（清图/兜底/2.5D 全都消失）。所以：
#   · 基准分支可用 A3DE_BASELINE 覆盖：A3DE_BASELINE=v3-board ./check_integrity.sh
#   · 当检出分支 ≠ 基准分支时，`--fix` 默认**拒绝覆盖**（要 A3DE_ALLOW_DOWNGRADE=1）
# 注：拿 v3-board 当基准时，**V2 遗留树**（a3de_host/src/a3d_nav、ws_lio/src/a3d_bringup）
# 会显示漂移，那是老链路的副本、V3 不加载（env_a3de.sh 故意不 source 它们），忽略即可。
# 本脚本只读工作区 + 必要时覆盖，不会改 git 仓库（不 commit、不 push）。
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"
REPO="$HERE/A3D-E_navigation"
BRANCH=${A3DE_BASELINE:-integration-final}
FIX=0
[ "${1:-}" = "--fix" ] && FIX=1

PASS=0; FAIL=0; WARN=0
ok()   { PASS=$((PASS+1)); printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad()  { FAIL=$((FAIL+1)); printf '   \033[31m✘\033[0m %s\n' "$*"; }
warn() { WARN=$((WARN+1)); printf '   \033[33m!\033[0m %s\n' "$*"; }
say()  { printf '\n\033[1m== %s ==\033[0m\n' "$*"; }

# 用 git 里的版本覆盖本地单个文件（--fix 时）
restore_from_git() {   # restore_from_git <repo相对路径> <本地路径>
  local rel="$1" dst="$2"
  if [ $FIX -eq 1 ]; then
    local cur
    cur=$(git -C "$REPO" rev-parse --abbrev-ref HEAD 2>/dev/null)
    if [ "$cur" != "$BRANCH" ] && [ "${A3DE_ALLOW_DOWNGRADE:-0}" != "1" ]; then
      warn "拒绝用 $BRANCH 覆盖 $dst（当前分支是 $cur）—— 这会把 $cur 的功能降级。"
      warn "  确需降级：A3DE_ALLOW_DOWNGRADE=1 ./check_integrity.sh --fix"
      return 1
    fi
    if git -C "$REPO" show "$BRANCH:$rel" > "$dst.tmp" 2>/dev/null; then
      mv "$dst.tmp" "$dst"; chmod 755 "$dst" 2>/dev/null
      printf '     ↳ 已用 git 版本覆盖 %s\n' "$dst"
      return 0
    else
      rm -f "$dst.tmp"; return 1
    fi
  fi
  return 1
}

say "0. 仓库状态"
if [ -d "$REPO/.git" ] || [ -f "$REPO/.git" ]; then
  cur=$(git -C "$REPO" rev-parse --abbrev-ref HEAD 2>/dev/null)
  sha=$(git -C "$REPO" rev-parse --short "$BRANCH" 2>/dev/null)
  ok "仓库在，当前分支 $cur，基线 $BRANCH=$sha"
  if [ "$(git -C "$REPO" rev-parse "$BRANCH" 2>/dev/null)" = \
       "$(git -C "$REPO" rev-parse "$BRANCH@{u}" 2>/dev/null)" ]; then
    ok "$BRANCH 与远端一致"
  else
    warn "$BRANCH 与 origin 不一致（本地未推或未拉）"
  fi
else
  bad "找不到 $REPO（工作区根应有一个 A3D-E_navigation 检出）"
fi

say "1. 根目录操作脚本 vs git"
DRIFT=""
check_root() {   # check_root <git相对路径> <本地文件名>
  local rel="$1" f="$2"
  if [ ! -f "$f" ]; then bad "缺文件 $f"; return; fi
  if git -C "$REPO" show "$BRANCH:$rel" 2>/dev/null | diff -q - "$f" >/dev/null 2>&1; then
    ok "$f"
  else
    drift "$rel" "$f"
  fi
}
drift() {
  if restore_from_git "$1" "$2"; then ok "$2（已修复）"; else bad "$2 与 git 不一致"; DRIFT="$DRIFT $2"; fi
}
for f in run_a3d.sh web_ui.py bridge_tx.sh env_ros.sh fix_lower_uart.sh \
         start_hotspot.sh gnss_nmea.py A3D_RUNBOOK.md ENVIRONMENT.md \
         SLAM_NAV.md GNSS_README.md; do
  check_root "tools/$f" "$f"
done
# A3DE（Host_Computer 整套）新链路的入口：**可选**——只有拷到工作区根
# 才检查（没上车就不算缺），拷了就必须与 git 一致。
# a3d_ros_cli.py 是 web_ui「清空地图/下发目标」在 ROS 上下文死掉时的兜底进程，
# 必须和 web_ui.py 放**同一个目录**（web_ui 按 __file__ 旁边找它）。
for f in run_a3de.sh env_a3de.sh a3d_ros_cli.py; do
  if [ -f "$f" ]; then check_root "tools/$f" "$f"; else
    warn "$f 未拷到工作区根（A3DE 新链路未启用，老链路不受影响）"
  fi
done
check_root "pc/a3d_pc_win.py" "a3d_pc_win.py"

say "2. 板端 ROS 源码 vs git"
if [ -d "$REPO/.git" ]; then
  TMP=$(mktemp -d)
  for pkg in src/a3d_nav src/a3d_bringup; do
    local_dst=""
    case "$pkg" in
      src/a3d_nav)      local_dst="a3de_host/src/a3d_nav" ;;
      src/a3d_bringup)  local_dst="ws_lio/src/a3d_bringup" ;;
    esac
    rm -rf "$TMP/x"; git -C "$REPO" archive "$BRANCH" "$pkg" 2>/dev/null | tar -x -C "$TMP"
    if [ -d "$TMP/$pkg" ] && [ -d "$local_dst" ]; then
      d=$(diff -r --exclude=__pycache__ --exclude=.pytest_cache "$TMP/$pkg" "$local_dst" 2>&1)
      if [ -z "$d" ]; then ok "$local_dst 与 git 一致"
      else
        bad "$local_dst 与 git 不一致："; echo "$d" | sed 's/^/       /' | head -8
        if [ $FIX -eq 1 ]; then
          rsync -a --delete --exclude __pycache__ --exclude .pytest_cache "$TMP/$pkg/" "$local_dst/" \
            && ok "已用 git 版本覆盖 $local_dst（记得重新 colcon build）"
        fi
      fi
    else
      bad "$local_dst 或 git 里的 $pkg 不存在"
    fi
  done
  rm -rf "$TMP"
fi

say "3. 环境与安装（本脚本会 source env_ros.sh，只影响本进程）"
for p in /opt/ros/humble/setup.bash "$HOME/ws_livox_ros2/install/setup.bash" \
         "$HERE/ws_lio/install/setup.bash" "$HERE/a3de_host/install/setup.bash"; do
  [ -r "$p" ] && ok "${p/$HOME/~}" || bad "缺 ${p/$HOME/~}（source 链断了）"
done
if [ -r "$HERE/env_ros.sh" ]; then
  # shellcheck disable=SC1091
  source "$HERE/env_ros.sh" >/dev/null 2>&1
  ok "env_ros.sh 已 source"
  [ "${ROS_LOCALHOST_ONLY:-}" = "1" ] && ok "ROS_LOCALHOST_ONLY=1（必须，否则收不到 /livox/lidar）" \
    || bad "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-未设置}，必须是 1"
  for pkg in a3d_nav a3d_bringup fast_lio livox_ros_driver2; do
    ros2 pkg prefix "$pkg" >/dev/null 2>&1 && ok "包 $pkg" || bad "找不到包 $pkg"
  done
else
  bad "缺 env_ros.sh"
fi

say "4. 可执行入口与参数文件"
for exe in a3d_node a3d_odom gnss_fix lower_bridge; do
  ros2 pkg executables a3d_nav 2>/dev/null | grep -q " $exe$" \
    && ok "a3d_nav $exe" || bad "缺 a3d_nav $exe（先 colcon build a3d_nav）"
done
for exe in livox_bridge_tx.py cmd_vel_uart.py save_cloud.py; do
  ros2 pkg executables a3d_bringup 2>/dev/null | grep -q " $exe$" \
    && ok "a3d_bringup $exe" || warn "缺 a3d_bringup $exe（只在推 PC 时用到）"
done
CFG="$(ros2 pkg prefix a3d_nav 2>/dev/null)/share/a3d_nav/config/a3d_params.yaml"
[ -r "$CFG" ] && ok "参数文件 $CFG" || bad "参数文件缺失（先 colcon build a3d_nav）"
if [ -r "$CFG" ]; then
  python3 - "$CFG" <<'PYCHK'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
p = (d.get('/**') or {}).get('ros__parameters') or {}
need = {'r_pitch_down_deg': 12.0, 'r_roll_deg': 10.0,
        'flatness_threshold': 0.92, 'require_goal': True}
bad = [f'{k}={p.get(k)}' for k, v in need.items() if p.get(k) != v]
print(('   [32m✔[0m 关键参数: 20/12/10 + 0.92 + require_goal') if not bad
      else '   [31m✘[0m 关键参数不对: ' + ', '.join(bad))
PYCHK
fi

say "5. 单元测试（不碰硬件）"
# 注意两件事（2026-12-05 修正）：
#  1. PYTHONPATH 必须**追加**而不是覆盖 —— 覆盖会把 rclpy/geometry_msgs 的路径挤掉，
#     结果是 test_pose_clear / test_startup_spin 连 import 都失败。
#  2. 只 grep "failed" 会把 pytest 的**收集错误**（errors）当成通过。
if [ -d "$HERE/a3de_host/src/a3d_nav/test" ]; then
  TMP="$(mktemp)"
  PYTHONPATH="$HERE/a3de_host/src/a3d_nav:${PYTHONPATH:-}" \
    python3 -m pytest -p no:cacheprovider -q \
    "$HERE/a3de_host/src/a3d_nav/test" > "$TMP" 2>&1
  if grep -qE "failed|error" "$TMP"; then
    bad "单元测试有失败/收集错误（见下）"
    tail -6 "$TMP" | sed 's/^/     /'
  else
    ok "单元测试全过"
    tail -1 "$TMP" | sed 's/^/     /'
  fi
  rm -f "$TMP"
fi

printf '\n\033[1m===== 汇总 =====\033[0m\n'
printf '  基准分支 %s（V3 请用 A3DE_BASELINE=v3-board）\n' "$BRANCH"
printf '  通过 %d 项，失败 %d 项，警告 %d 项\n' "$PASS" "$FAIL" "$WARN"
[ -n "$DRIFT" ] && printf '  漂移文件:%s\n' "$DRIFT"
if [ "$FAIL" -eq 0 ]; then
  printf '  \033[32mRESULT: PASS\033[0m —— 工作区与 git 一致，可以上车\n'
  exit 0
else
  printf '  \033[31mRESULT: FAIL\033[0m —— 按上面提示处理；要自动覆盖可跑 ./check_integrity.sh --fix\n'
  exit 1
fi
