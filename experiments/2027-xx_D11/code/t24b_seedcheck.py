#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b seed/spawn clearance verification: teleport the UGV to every
(pair, seed) spawn pose, let it settle, and record attitude/drift from the
world pose topic. Mirrors the T-24a Q5 teleport check at the new long pairs.

Usage: t24b_seedcheck.py <world_topic> <pairs_json> [out_json]
The sim must already be running with the world loaded.
"""
import json
import math
import os
import re
import subprocess
import sys
import time

SEED_TIERS = {
    1: [(0.0, 0.0, 0.0)],
    2: [(0.30, 0.0, math.radians(10.0)), (0.20, 0.0, math.radians(6.0)),
        (0.10, 0.0, math.radians(3.0)), (0.0, 0.0, 0.0)],
    3: [(-0.30, 0.0, math.radians(-10.0)), (-0.20, 0.0, math.radians(-6.0)),
        (-0.10, 0.0, math.radians(-3.0)), (0.0, 0.0, 0.0)],
}
# legacy single-offset table (kept for reference)
SEEDS = {1: (0.0, 0.0, 0.0), 2: (0.30, 0.0, math.radians(10.0)),
         3: (-0.30, 0.0, math.radians(-10.0))}


def get_pose(world, model="ugv", timeout=3):
    try:
        out = subprocess.run(["timeout", str(timeout), "ign", "topic", "-e", "-t",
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
            match = re.search(pattern, text)
            return float(match.group(1)) if match else None

        values = [grab(r"x:\s*([-0-9.eE+]+)", pos[1][:200]),
                  grab(r"y:\s*([-0-9.eE+]+)", pos[1][:200]),
                  grab(r"z:\s*([-0-9.eE+]+)", pos[1][:200]),
                  grab(r"x:\s*([-0-9.eE+]+)", ori[1][:200]),
                  grab(r"y:\s*([-0-9.eE+]+)", ori[1][:200]),
                  grab(r"z:\s*([-0-9.eE+]+)", ori[1][:200]),
                  grab(r"w:\s*([-0-9.eE+]+)", ori[1][:200])]
        if None in values:
            continue
        px, py, pz, ox, oy, oz, ow = values
        roll = math.degrees(math.atan2(2 * (ow * ox + oy * oz), 1 - 2 * (ox * ox + oy * oy)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (ow * oy - oz * ox)))))
        return {"pos": [px, py, pz], "roll": roll, "pitch": pitch}
    return None


def teleport(world, x, y, z, yaw):
    request = ("name: \"ugv\" position {x: %f y: %f z: %f} orientation {z: %f w: %f}"
               % (x, y, z, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
    result = subprocess.run(["ign", "service", "-s", "/world/%s/set_pose" % world,
                             "--reqtype", "ignition.msgs.Pose",
                             "--reptype", "ignition.msgs.Boolean",
                             "--timeout", "3000", "--req", request],
                            capture_output=True, text=True, timeout=15)
    return result.returncode == 0


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    world, pairs_path = argv[1], argv[2]
    out_path = argv[3] if len(argv) > 3 else "/tmp/t24b_seedcheck.json"
    pairs = json.load(open(pairs_path, encoding="utf-8"))["pairs"]
    results = []
    for index, pair in enumerate(pairs, 1):
        sx, sy = pair["start"]
        sx, sy = float(sx), float(sy)
        gx, gy = float(pair["goal"][0]), float(pair["goal"][1])
        yaw = math.atan2(gy - sy, gx - sx)
        z0 = float(pair.get("start_z", 0.0))
        for seed in sorted(SEED_TIERS):
            for tier, (dx, dy, dyaw) in enumerate(SEED_TIERS[seed]):
                wx = sx + math.cos(yaw) * dx - math.sin(yaw) * dy
                wy = sy + math.sin(yaw) * dx + math.cos(yaw) * dy
                spawn_z = z0 + 0.40
                ok = teleport(world, wx, wy, spawn_z, yaw + dyaw)
                time.sleep(6)
                first = get_pose(world)
                time.sleep(2)
                last = get_pose(world)
                if not first or not last:
                    results.append({"pair": index, "seed": seed, "tier": tier,
                                    "teleport_ok": ok, "error": "no world pose"})
                    continue
                drift = math.hypot(last["pos"][0] - first["pos"][0],
                                   last["pos"][1] - first["pos"][1])
                passed = bool(abs(last["roll"]) <= 25 and abs(last["pitch"]) <= 25
                              and drift <= 0.5)
                results.append({
                    "pair": index, "seed": seed, "tier": tier,
                    "offset_m": round(dx, 2), "offset_deg": round(math.degrees(dyaw), 1),
                    "teleport_ok": ok,
                    "settled_pos": [round(v, 3) for v in last["pos"]],
                    "roll_deg": round(last["roll"], 2), "pitch_deg": round(last["pitch"], 2),
                    "drift_2s_m": round(drift, 3), "pass": passed,
                })
                print(results[-1], flush=True)
                if passed:
                    break
    with open(out_path, "w", encoding="utf-8") as handle:
        json.dump(results, handle, ensure_ascii=False, indent=2)
    latest = {}
    for row in results:
        latest[(row["pair"], row["seed"])] = row
    passed = sum(1 for row in latest.values() if row.get("pass"))
    print("passed %d/%d -> %s" % (passed, len(latest), out_path))
    return 0 if passed == len(latest) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
