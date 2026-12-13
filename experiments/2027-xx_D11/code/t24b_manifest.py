#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: build the freeze manifest (hashes) and the snapshot document.

Usage: t24b_manifest.py <pairs_dir> <code_dir> <out_json> <out_md>
Run inside WSL (needs the experiment machine paths).
"""
import hashlib
import json
import os
import subprocess
import sys
import time

HOME = os.path.expanduser("~")
WORLD_DIR = os.path.join(HOME, "RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds")
FUEL = os.path.join(HOME, ".ignition/fuel/fuel.gazebosim.org/openrobotics/models")
CONFIG = os.path.join(HOME, "a3d_ws/install/a3d_nav/share/a3d_nav/config")

SCRIPT_WHITELIST = {
    "t24_run.sh", "t24_batch.py", "t24_recorder.py", "t24b_pairs.py",
    "t24b_patch_world.py", "t24b_fortress_world.py", "t24b_fuel_closure.py",
    "t24b_seedcheck.py", "t24b_manifest.py", "apf_node.py", "fuel_zip2.py",
    "make_nav2_mppi.py", "make_nav2_params.py", "patch_urdf_contact.py",
    "odom_relay.py", "transform_cloud2.py", "read_odom_true.py", "make_seed_offsets.py",
}

FILES = {
    "worlds": [
        os.path.join(WORLD_DIR, "maze.sdf"),
        os.path.join(WORLD_DIR, "rubicon.sdf"),
        "/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/worlds/fortress_terrain.sdf",
        os.path.join(WORLD_DIR, "island.sdf"),
        os.path.join(WORLD_DIR, "simplecave3.sdf"),
    ],
    "fuel": [
        os.path.join(FUEL, "Rubicon/2/model.sdf"),
        os.path.join(FUEL, "Rubicon/2/materials/textures/Heightmap.png"),
        os.path.join(FUEL, "fortress heightmap/2/model.sdf"),
        os.path.join(FUEL, "fortress heightmap/2/materials/textures/fortress_heightmap.png"),
        os.path.join(FUEL, "Null Island/4/model.sdf"),
        os.path.join(FUEL, "Coast Water/3/model.sdf"),
    ],
    "params": [
        os.path.join(CONFIG, "a3d_params.yaml"),
        os.path.join(CONFIG, "a3d_e_params.yaml"),
        "/mnt/d/Dev/Projects/A3D-E/_cache/nav2_dwb_params.yaml",
        "/mnt/d/Dev/Projects/A3D-E/_cache/nav2_mppi_params.yaml",
    ],
    "a3d_nav": [
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/a3d_core.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/a3d_e_core.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/a3d_node.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/a3d_e_node.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/apf_node.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/source_v15.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/local_map_v15.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/surface_map.py"),
        os.path.join(HOME, "a3d_ws/src/a3d_nav/a3d_nav/surface_builder.py"),
    ],
}


def sha256(path):
    if not os.path.isfile(path):
        return None
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def run(cmd):
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        return (out.stdout or out.stderr).strip().splitlines()[0] if (out.stdout or out.stderr) else ""
    except Exception:  # noqa: BLE001
        return ""


def main():
    pairs_dir, code_dir, out_json, out_md = sys.argv[1:5]
    manifest = {"created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "host": run(["hostname"]), "files": {}, "scripts": {}, "pairs": {},
                "env": {}}
    for group, paths in FILES.items():
        for path in paths:
            digest = sha256(path)
            manifest["files"].setdefault(group, {})[os.path.basename(path)] = {
                "path": path, "sha256": digest, "exists": digest is not None}
    for name in sorted(os.listdir(code_dir)):
        if name not in SCRIPT_WHITELIST:
            continue
        digest = sha256(os.path.join(code_dir, name))
        manifest["scripts"][name] = digest
    if os.path.isdir(pairs_dir):
        for name in sorted(os.listdir(pairs_dir)):
            if name.endswith(".json"):
                manifest["pairs"][name] = sha256(os.path.join(pairs_dir, name))
    manifest["pairs"].setdefault("t24b_maze_pairs.json", sha256("/tmp/t24b_maze_pairs.json"))
    base = os.path.dirname(os.path.abspath(out_json))
    for extra in ("order.json", "data_index.csv"):
        path = os.path.join(base, extra)
        if os.path.isfile(path):
            manifest["pairs"][extra] = sha256(path)
    seeds_dir = os.path.join(os.path.dirname(os.path.abspath(pairs_dir)), "seeds")
    manifest["seed_checks"] = {}
    if os.path.isdir(seeds_dir):
        for name in sorted(os.listdir(seeds_dir)):
            if name.endswith(".json"):
                manifest["seed_checks"][name] = sha256(os.path.join(seeds_dir, name))
    # full runtime source tree of the navigation package (MiniMax condition)
    nav_root = os.path.join(HOME, "a3d_ws/src/a3d_nav")
    manifest["a3d_nav_all"] = {}
    for root, dirs, files in os.walk(nav_root):
        dirs[:] = [d for d in dirs if d not in ("__pycache__", "build", "install", "log")]
        for name in sorted(files):
            if name.endswith((".bak", ".pyc", ".so")):
                continue
            path = os.path.join(root, name)
            rel = os.path.relpath(path, nav_root)
            digest = sha256(path)
            if digest:
                manifest["a3d_nav_all"][rel] = digest
    manifest["env"] = {
        "ros_distro": "humble",
        "ign_gazebo": run(["ign", "gazebo", "--versions"]),
        "dart": run(["bash", "-lc", "ls /usr/local/lib/libdart*.so.6.13.2 2>/dev/null | head -1"]),
        "python": run(["python3", "--version"]),
        "cpu": run(["bash", "-lc", "grep -m1 'model name' /proc/cpuinfo"]),
        "kernel": run(["uname", "-r"]),
        "execution_order_seed": "20261213 (t24_batch.py build_plan)",
        "budget_projection": "192 cells; expected 19.6 h / worst 22.8 h (+DWB appendix 24.5-28.5 h); hard cap 30 h",
        "a3d_ws_packages": run(["bash", "-lc",
                                "for p in a3d_nav ugv_description ugv_gazebo livox_mid360_sim a3d_bringup a3d_board_io; do "
                                "d=$HOME/a3d_ws/src/$p; if [ -d $d/.git ]; then echo \"$p $(git -C $d rev-parse --short HEAD) $(git -C $d status --porcelain | wc -l)\"; "
                                "else echo \"$p no-git $(find $d -name '*.py' -o -name '*.xacro' -o -name '*.yaml' -o -name '*.xml' 2>/dev/null | wc -l) files\"; fi; done"]),
    }
    with open(out_json, "w", encoding="utf-8") as handle:
        json.dump(manifest, handle, ensure_ascii=False, indent=2)

    lines = ["# T-24 预注册冻结快照（2026-12-13）", "",
             "| 项 | 内容 |", "|---|---|",
             "| 生成时间 | %s |" % manifest["created"],
             "| 主机 | %s |" % manifest["host"],
             "| 依据 | `T-24_D11主实验_预注册_v0.3_草案.md`；`T-24b_资格门_记录_20261213.md`；`T-24_pilot_记录_20261213.md` |",
             "| 状态 | **待 panel 最终表决 + 用户签收**；签收前不得启动 192 回合主批量 |", "",
             "## 1. 文件哈希（SHA256）", "",
             "| 组 | 文件 | SHA256 | 存在 |", "|---|---|---|---|"]
    for group, items in manifest["files"].items():
        for name, info in items.items():
            lines.append("| %s | `%s` | `%s` | %s |" % (group, name, info["sha256"], "✔" if info["exists"] else "✘"))
    lines += ["", "## 2. 脚本哈希", "", "| 脚本 | SHA256 |", "|---|---|"]
    for name, digest in manifest["scripts"].items():
        lines.append("| `%s` | `%s` |" % (name, digest))
    lines += ["", "## 3. 配对集哈希", "", "| 文件 | SHA256 |", "|---|---|"]
    for name, digest in manifest["pairs"].items():
        lines.append("| `%s` | `%s` |" % (name, digest))
    if manifest.get("seed_checks"):
        lines += ["", "## 3b. 种子净空校验记录", "", "| 文件 | SHA256 |", "|---|---|"]
        for name, digest in manifest["seed_checks"].items():
            lines.append("| `%s` | `%s` |" % (name, digest))
    if manifest.get("a3d_nav_all"):
        lines += ["", "## 3c. a3d_nav 运行时源码（全量 %d 件）" % len(manifest["a3d_nav_all"]),
                  "", "| 文件 | SHA256 |", "|---|---|"]
        for name, digest in manifest["a3d_nav_all"].items():
            lines.append("| `%s` | `%s` |" % (name, digest))
    lines += ["", "## 4. 环境", "", "| 项 | 值 |", "|---|---|"]
    for key, value in manifest["env"].items():
        lines.append("| %s | %s |" % (key, value or "n/a"))
    lines += ["", "## 5. 签名", "",
              "- 用户：__________（签收世界集修订 / v0.3 快照 / 192 回合主批量）",
              "- 领衔：DeepSeek-V4.1-Flash",
              "- panel：Kimi K3.1-Pro / MiniMax-M4 / GLM-5.3-Flash（表决记录见 `T-24_v0.3_表决_<date>.md`）", ""]
    with open(out_md, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines))
    print("manifest ->", out_json)
    print("snapshot ->", out_md)
    missing = [k for group in manifest["files"].values() for k, v in group.items() if not v["exists"]]
    print("missing files:", missing or "none")
    return 0


if __name__ == "__main__":
    sys.exit(main())
