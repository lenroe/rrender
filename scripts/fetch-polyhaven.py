#!/usr/bin/env python3
"""Download CC0 HDRIs and PBR textures from Poly Haven into third_party/polyhaven."""

import argparse
import concurrent.futures
import hashlib
import json
import os
import random
import sys
import urllib.request

API = "https://api.polyhaven.com"
HEADERS = {"User-Agent": "rrender-fetch-polyhaven"}
TEXTURE_CATEGORIES = {"floor", "wood", "fabric", "plaster-concrete", "concrete", "rock", "metal", "clean", "indoor"}
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "third_party", "polyhaven")


def get_json(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=60) as r:
        return json.load(r)


def download(url, path, md5):
    if os.path.exists(path) and (md5 is None or hashlib.md5(open(path, "rb").read()).hexdigest() == md5):
        return False
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=300) as r:
        data = r.read()
    if md5 is not None and hashlib.md5(data).hexdigest() != md5:
        raise RuntimeError(f"checksum mismatch for {url}")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + ".part", "wb") as f:
        f.write(data)
    os.replace(path + ".part", path)
    return True


def pick(ids, n, rng):
    ids = sorted(ids)
    return ids if n == "all" else rng.sample(ids, min(int(n), len(ids)))


def hdri_job(asset, res):
    f = get_json(f"{API}/files/{asset}")["hdri"][res]["hdr"]
    return [(f["url"], os.path.join(ROOT, "hdris", f"{asset}.hdr"), f["md5"])]


def texture_job(asset, res, info):
    files = get_json(f"{API}/files/{asset}")
    out = os.path.join(ROOT, "textures", asset)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "info.json"), "w") as f:
        json.dump({"name": info.get("name"), "dimensions_mm": info.get("dimensions"), "categories": info.get("categories")}, f)
    jobs = []
    for key, name in [("Diffuse", "diff"), ("arm", "arm"), ("nor_gl", "nor_gl")]:
        f = files.get(key, {}).get(res, {}).get("jpg")
        if f:
            jobs.append((f["url"], os.path.join(out, f"{name}.jpg"), f["md5"]))
    return jobs


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--hdris", default="100")
    p.add_argument("--textures", default="50")
    p.add_argument("--res", default="1k", choices=["1k", "2k", "4k"])
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()
    rng = random.Random(args.seed)

    hdris = pick(get_json(f"{API}/assets?t=hdris"), args.hdris, rng)
    textures = get_json(f"{API}/assets?t=textures")
    surface_ids = [k for k, v in textures.items() if TEXTURE_CATEGORIES & set(v.get("categories", []))]
    surfaces = pick(surface_ids, args.textures, rng)
    print(f"{len(hdris)} HDRIs and {len(surfaces)} texture sets at {args.res} -> {os.path.normpath(ROOT)}")

    with concurrent.futures.ThreadPoolExecutor(8) as pool:
        listings = [pool.submit(hdri_job, a, args.res) for a in hdris]
        listings += [pool.submit(texture_job, a, args.res, textures[a]) for a in surfaces]
        files = [job for f in listings for job in f.result()]
        done = 0
        for f in concurrent.futures.as_completed([pool.submit(download, *job) for job in files]):
            f.result()
            done += 1
            if done % 50 == 0 or done == len(files):
                print(f"  {done}/{len(files)} files", flush=True)


if __name__ == "__main__":
    sys.exit(main())
