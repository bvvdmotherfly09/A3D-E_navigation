#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: read the UGV world pose from a given world's pose/info topic.

Usage: t24b_worldpose.py <world_topic_name> [out_json]
Reports roll/pitch max and 10 s drift of model 'ugv'.
"""
import json
import math
import re
import subprocess
import sys
import time


def get_pose(world, timeout=3, model="ugv"):
    try:
        out = subprocess.run(
            ["timeout", str(timeout), "ign", "topic", "-e", "-t",
             "/world/%s/pose/info" % world],
            capture_output=True, text=True, timeout=timeout + 3).stdout
    except Exception:  # noqa: BLE001
        return None
    for block in out.split("pose {"):
        if 'name: "%s"' % model not in block:
            continue
        pos = block.split("position {", 1)
        ori = block.split("orientation {", 1)
        if len(pos) < 2 or len(ori) < 2:
            continue

        def grab(pattern, text):
            m = re.search(pattern, text)
            return float(m.group(1)) if m else None

        px = grab(r"x:\s*([-0-9.eE+]+)", pos[1][:200])
        py = grab(r"y:\s*([-0-9.eE+]+)", pos[1][:200])
        pz = grab(r"z:\s*([-0-9.eE+]+)", pos[1][:200])
        ox = grab(r"x:\s*([-0-9.eE+]+)", ori[1][:200])
        oy = grab(r"y:\s*([-0-9.eE+]+)", ori[1][:200])
        oz = grab(r"z:\s*([-0-9.eE+]+)", ori[1][:200])
        ow = grab(r"w:\s*([-0-9.eE+]+)", ori[1][:200])
        if None in (px, py, pz, ox, oy, oz, ow):
            continue
        roll = math.degrees(math.atan2(2 * (ow * ox + oy * oz), 1 - 2 * (ox * ox + oy * oy)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (ow * oy - oz * ox)))))
        return {"pos": [px, py, pz], "roll": roll, "pitch": pitch}
    return None


def main():
    if len(sys.argv) < 2:
        print("usage: t24b_worldpose.py <world_topic_name> [out_json]")
        return 2
    world = sys.argv[1]
    out_path = sys.argv[2] if len(sys.argv) > 2 else "/tmp/t24b_worldpose.json"
    time.sleep(2)
    samples = []
    for _ in range(5):
        pose = get_pose(world)
        if pose:
            samples.append(pose)
        time.sleep(2)
    if not samples:
        result = {"error": "no pose", "world": world}
    else:
        first, last = samples[0], samples[-1]
        disp = math.hypot(last["pos"][0] - first["pos"][0], last["pos"][1] - first["pos"][1])
        result = {
            "world": world,
            "pos_first": [round(v, 3) for v in first["pos"]],
            "pos_last": [round(v, 3) for v in last["pos"]],
            "roll_max_deg": round(max(abs(s["roll"]) for s in samples), 2),
            "pitch_max_deg": round(max(abs(s["pitch"]) for s in samples), 2),
            "drift_10s_m": round(disp, 3),
            "n_samples": len(samples),
        }
    print(json.dumps(result, ensure_ascii=False))
    with open(out_path, "w", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
