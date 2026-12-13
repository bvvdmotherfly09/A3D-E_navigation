#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24b: resolve the transitive Fuel-model closure of a world and pre-fetch it.

Ignition caches a Fuel model under `models/<percent-encoded, lower-cased name>/<version>/`,
which does not match a decoded directory name, so models pre-fetched by hand can be
downloaded again at world load time (~53 s each on the throttled server). This
script walks every `<uri>https://fuel.(gazebosim|ignitionrobotics).org/...</uri>`
reference starting from given SDF files/directories, downloads the missing models
with the multi-connection downloader, extracts them into the encoded cache path,
and repeats until the closure is complete.

Usage: t24b_fuel_closure.py <start.sdf-or-dir> [more...]
"""

import json
import os
import re
import shutil
import subprocess
import sys
import urllib.parse
import urllib.request
import zipfile

CACHE_ROOT = os.path.expanduser("~/.ignition/fuel/fuel.gazebosim.org/openrobotics/models")
CFG = "/mnt/d/Dev/Projects/A3D-E/_cache"
DOWNLOADER = os.path.join(CFG, "fuel_zip2.py")
URI_RE = re.compile(
    r"https://fuel\.(?:gazebosim|ignitionrobotics)\.org/1\.0/([^/\"']+)/models/([^/\"'<>]+)(?:/(\d+))?")


def cache_key(model_name):
    return urllib.parse.quote(model_name.lower())


def scan_text(text, found):
    for match in URI_RE.finditer(text):
        owner, raw_name, version = match.group(1), match.group(2), match.group(3)
        name = urllib.parse.unquote(raw_name)
        found.add((owner, name, version))


def scan_path(path, found):
    if os.path.isdir(path):
        for root, _dirs, files in os.walk(path):
            for name in files:
                if name.endswith(".sdf"):
                    scan_path(os.path.join(root, name), found)
        return
    if not os.path.isfile(path):
        return
    with open(path, "r", encoding="utf-8", errors="ignore") as handle:
        scan_text(handle.read(), found)


def latest_version(owner, name):
    url = "https://fuel.gazebosim.org/1.0/%s/models/%s" % (owner, urllib.parse.quote(name))
    request = urllib.request.Request(url, headers={"User-Agent": "curl/8"})
    with urllib.request.urlopen(request, timeout=60) as response:
        meta = json.loads(response.read().decode("utf-8"))
    return int(meta["version"])


def local_dir(owner, name, version):
    owner_dir = owner.lower()
    base = os.path.expanduser(
        "~/.ignition/fuel/fuel.gazebosim.org/%s/models/%s" % (owner_dir, cache_key(name)))
    return base, os.path.join(base, str(version))


def fetch(owner, name, version):
    base, dest = local_dir(owner, name, version)
    encoded = urllib.parse.quote(name.lower())
    zip_path = "/tmp/t24b_%s_%s.zip" % (encoded.replace("%", "_"), version)
    cmd = [sys.executable, DOWNLOADER, encoded, str(version), zip_path, "24"]
    print("  download %s v%s" % (name, version), flush=True)
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0 or not os.path.isfile(zip_path):
        print("  FAILED %s: %s" % (name, (result.stdout or result.stderr)[-300:]), flush=True)
        return False
    os.makedirs(dest, exist_ok=True)
    with zipfile.ZipFile(zip_path) as archive:
        archive.extractall(dest)
    entries = [e for e in os.listdir(dest) if not e.startswith(".")]
    if len(entries) == 1 and os.path.isdir(os.path.join(dest, entries[0])):
        top = os.path.join(dest, entries[0])
        for entry in os.listdir(top):
            shutil.move(os.path.join(top, entry), os.path.join(dest, entry))
        os.rmdir(top)
    os.remove(zip_path)
    return os.path.isfile(os.path.join(dest, "model.sdf"))


def main(argv):
    starts = argv[1:]
    if not starts:
        print(__doc__)
        return 2
    pending = set()
    for path in starts:
        scan_path(path, pending)
    print("initial references:", len(pending), flush=True)

    fetched, failed = [], []
    for round_index in range(1, 5):
        if not pending:
            break
        print("== round %d: %d models to resolve ==" % (round_index, len(pending)), flush=True)
        still = set()
        for owner, name, version in sorted(pending):
            try:
                ver = int(version) if version else latest_version(owner, name)
            except Exception as error:  # noqa: BLE001
                print("  metadata failed %s: %s" % (name, error), flush=True)
                failed.append(name)
                continue
            base, dest = local_dir(owner, name, ver)
            if os.path.isfile(os.path.join(dest, "model.sdf")):
                scan_path(dest, still)
                continue
            ok = fetch(owner, name, ver)
            if ok:
                fetched.append("%s v%d" % (name, ver))
                scan_path(dest, still)
            else:
                failed.append("%s v%d" % (name, ver))
        pending = still
        print("== round %d done: fetched %d, still pending %d =="
              % (round_index, len(fetched), len(pending)), flush=True)

    print("== summary ==")
    print("fetched:", len(fetched))
    for item in fetched:
        print("  +", item)
    if failed:
        print("failed:", len(failed))
        for item in failed:
            print("  -", item)
    if pending:
        print("unresolved:", len(pending))
        for item in sorted(pending):
            print("  ?", item)
    return 0 if not failed and not pending else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
