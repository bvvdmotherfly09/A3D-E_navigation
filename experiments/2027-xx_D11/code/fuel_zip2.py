#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Parallel range downloader for a Fuel model zip, adaptive chunking.

The Fuel server throttles each connection to roughly 7-15 KB/s, so a small file
(<= 4 MB) still needs many short range requests to finish in reasonable time.

Usage: fuel_zip2.py <URL-encoded model name> <version> <out zip> [threads]
"""
import os
import sys
import threading
import time
import urllib.request

OWNER = "OpenRobotics"
NAME = sys.argv[1]
VERSION = sys.argv[2]
OUT = sys.argv[3]
THREADS = int(sys.argv[4]) if len(sys.argv) > 4 else 24
URL = "https://fuel.gazebosim.org/1.0/%s/models/%s/%s/%s.zip" % (OWNER, NAME, VERSION, NAME)
TMPDIR = OUT + ".parts"


def get_size():
    req = urllib.request.Request(URL, headers={"Range": "bytes=0-0"})
    with urllib.request.urlopen(req, timeout=30) as r:
        cr = r.headers.get("Content-Range", "")
        return int(cr.split("/")[-1])


def worker(url, ranges, queue, qlock, results, lock):
    while True:
        with qlock:
            if not queue:
                return
            idx, start, end = queue.pop(0)
        part = os.path.join(TMPDIR, "part_%05d" % idx)
        pos = start
        attempts = 0
        with open(part, "wb") as handle:
            while pos <= end:
                stop = min(pos + 256 * 1024 - 1, end)
                req = urllib.request.Request(url, headers={"Range": "bytes=%d-%d" % (pos, stop)})
                try:
                    with urllib.request.urlopen(req, timeout=60) as response:
                        data = response.read()
                except Exception as error:  # noqa: BLE001
                    attempts += 1
                    if attempts > 10:
                        with lock:
                            results["failed"].append("%d:%d:%s" % (idx, pos, error))
                        return
                    time.sleep(min(2 * attempts, 10))
                    continue
                if not data:
                    break
                handle.write(data)
                pos += len(data)
                with lock:
                    results["done"] += len(data)


def main():
    os.makedirs(TMPDIR, exist_ok=True)
    for stale in os.listdir(TMPDIR):
        os.remove(os.path.join(TMPDIR, stale))
    size = get_size()
    chunk = max(64 * 1024, min(4 * 1024 * 1024, size // max(THREADS, 1)))
    ranges, idx, start = [], 0, 0
    while start < size:
        end = min(start + chunk - 1, size - 1)
        ranges.append((idx, start, end))
        idx += 1
        start = end + 1
    print("%s: %d bytes, %d parts, %d threads" % (NAME, size, len(ranges), THREADS), flush=True)

    results = {"done": 0, "failed": []}
    lock = threading.Lock()
    queue = list(ranges)
    qlock = threading.Lock()
    threads = [threading.Thread(target=worker,
                                args=(URL, ranges, queue, qlock, results, lock),
                                daemon=True) for _ in range(THREADS)]
    [t.start() for t in threads]
    started = time.time()
    last_report = started
    while any(t.is_alive() for t in threads):
        time.sleep(5)
        if time.time() - last_report >= 20:
            last_report = time.time()
            with lock:
                done = results["done"]
            elapsed = max(time.time() - started, 1e-6)
            rate = done / elapsed
            print("%.2f/%.2f MB  %.0f KB/s  ETA %.1f min"
                  % (done / 1e6, size / 1e6, rate / 1e3,
                     (size - done) / max(rate, 1) / 60), flush=True)
    [t.join() for t in threads]
    if results["failed"]:
        print("FAILED", results["failed"][:5], flush=True)
        return 2
    with open(OUT, "wb") as out:
        for i in range(len(ranges)):
            with open(os.path.join(TMPDIR, "part_%05d" % i), "rb") as part:
                while True:
                    block = part.read(1 << 20)
                    if not block:
                        break
                    out.write(block)
    print("assembled %d bytes -> %s" % (os.path.getsize(OUT), OUT), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
