#!/usr/bin/env python3
"""Download Google Scanned Objects (CC BY 4.0) into third_party/gso."""

import argparse
import concurrent.futures
import io
import json
import os
import random
import sys
import urllib.error
import urllib.parse
import urllib.request
import zipfile

API = "https://fuel.gazebosim.org/1.0/GoogleResearch/models"
HEADERS = {"User-Agent": "rrender-fetch-gso"}
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "third_party", "gso")
FILES = {"meshes/model.obj": "model.obj", "meshes/model.mtl": "model.mtl", "materials/textures/texture.png": "texture.png"}


def get(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=300) as r:
        return r.read()


def listing():
    names, page = [], 1
    while True:
        try:
            batch = json.loads(get(f"{API}?per_page=100&page={page}"))
        except urllib.error.HTTPError as e:
            if e.code == 404:
                return names
            raise
        if not batch:
            return names
        names += [m["name"] for m in batch]
        page += 1


def fetch(name):
    out = os.path.join(ROOT, name)
    if all(os.path.exists(os.path.join(out, f)) for f in FILES.values()):
        return False
    q = urllib.parse.quote(name)
    with zipfile.ZipFile(io.BytesIO(get(f"{API}/{q}/tip/{q}.zip"))) as z:
        members = z.namelist()
        data = {dst: z.read(next(m for m in members if m.endswith(src))) for src, dst in FILES.items()}
    os.makedirs(out, exist_ok=True)
    for dst, payload in data.items():
        path = os.path.join(out, dst)
        with open(path + ".part", "wb") as f:
            f.write(payload)
        os.replace(path + ".part", path)
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--count", type=int, default=200)
    p.add_argument("--all", action="store_true")
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()

    names = sorted(set(listing()))
    os.makedirs(ROOT, exist_ok=True)
    with open(os.path.join(ROOT, "index.json"), "w") as f:
        json.dump({n: i for i, n in enumerate(names)}, f, indent=0)
    pick = names if args.all else random.Random(args.seed).sample(names, min(args.count, len(names)))
    print(f"{len(pick)} of {len(names)} Google Scanned Objects -> {os.path.normpath(ROOT)}")
    with concurrent.futures.ThreadPoolExecutor(8) as pool:
        jobs = [pool.submit(fetch, n) for n in sorted(pick)]
        for i, job in enumerate(concurrent.futures.as_completed(jobs), 1):
            try:
                job.result()
            except Exception as e:
                print("  skipped:", e, file=sys.stderr)
            if i % 50 == 0 or i == len(jobs):
                print(f"  {i}/{len(jobs)}", flush=True)


if __name__ == "__main__":
    sys.exit(main())
