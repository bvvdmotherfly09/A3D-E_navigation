#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24: build the frozen per-(world,pair,seed) spawn offsets from the seed checks.

The runner must use exactly the offsets that passed the clearance check (Rubicon
P2/s3 needs the tier-1 fallback instead of the nominal +-0.30 m/+-10 deg), so the
table is materialised into seeds/seed_offsets.json and hashed in the manifest.
"""
import json
import os
import sys

SEEDS_DIR = "/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/seeds"
WORLD_FILES = {"maze": "maze_seedcheck.json", "rubicon": "rubicon_seedcheck.json",
               "fortress": "fortress_seedcheck.json"}


def main():
    offsets = {}
    for world, filename in WORLD_FILES.items():
        path = os.path.join(SEEDS_DIR, filename)
        if not os.path.isfile(path):
            print("missing", path)
            continue
        rows = json.load(open(path, encoding="utf-8"))
        latest = {}
        for row in rows:
            latest[(row["pair"], row["seed"])] = row
        table = {}
        for (pair, seed), row in sorted(latest.items()):
            if not row.get("pass"):
                print("WARN: (world=%s pair=%d seed=%d) has no passing tier" % (world, pair, seed))
                continue
            table.setdefault(str(pair), {})[str(seed)] = {
                "dx_m": row.get("offset_m", 0.0),
                "dyaw_deg": row.get("offset_deg", 0.0),
                "tier": row.get("tier", 0),
            }
        offsets[world] = table
    out = os.path.join(SEEDS_DIR, "seed_offsets.json")
    with open(out, "w", encoding="utf-8") as handle:
        json.dump(offsets, handle, ensure_ascii=False, indent=2)
    print("wrote", out)
    for world, table in offsets.items():
        non_default = [(pair, seed, value["tier"])
                       for pair, seeds in table.items() for seed, value in seeds.items()
                       if value["tier"] != 0]
        print(world, "pairs:", len(table), "non-default tiers:", non_default or "none")
    return 0


if __name__ == "__main__":
    sys.exit(main())
