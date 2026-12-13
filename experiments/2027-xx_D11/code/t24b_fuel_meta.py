#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: fetch Fuel model metadata (tip version + zip size) for planned worlds."""
import json
import sys
import urllib.parse
import urllib.request

MODELS = [
    "Null Island", "Coast Water",
    "Cave Starting Area Type B", "Cave Straight 01 Type B", "Cave Straight 04 Type B",
    "Cave 3 Way 01 Type B", "Cave Corner 01 Type B", "Cave Vertical Shaft Type B",
    "Cave Corner 30 Type B", "Cave Cap Type B", "Cave Cavern Split 01 Type B",
    "Cave Cavern Split 02 Type B", "Cave Elevation Type B",
]
BASE = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"


def fetch(name):
    url = BASE + urllib.parse.quote(name)
    req = urllib.request.Request(url, headers={"User-Agent": "curl/8"})
    with urllib.request.urlopen(req, timeout=45) as r:
        meta = json.loads(r.read().decode("utf-8"))
    return meta


def main():
    out = {}
    for name in MODELS:
        try:
            m = fetch(name)
        except Exception as e:  # noqa: BLE001
            out[name] = {"error": str(e)}
            print(name, "ERROR", e, flush=True)
            continue
        versions = m.get("versions") or []
        ver = m.get("version")
        size = m.get("filesize")
        out[name] = {"tip": ver, "size": size}
        print(f"{name!r:45s} tip={ver} size={size}", flush=True)
    with open("/tmp/t24b_fuel_meta.json", "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
    print("saved /tmp/t24b_fuel_meta.json")


if __name__ == "__main__":
    sys.exit(main())
