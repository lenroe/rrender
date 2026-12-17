#!/usr/bin/env python3
"""Download CC0 surface-imperfection masks from ambientCG into third_party/ambientcg."""

import argparse
import concurrent.futures
import io
import json
import os
import sys
import urllib.parse
import urllib.request
import zipfile

API = "https://ambientcg.com/api/v2/full_json"
HEADERS = {"User-Agent": "rrender-fetch-ambientcg"}
PREFIXES = ("Fingerprints", "Smear", "SurfaceImperfections")
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "third_party", "ambientcg")


def get(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=120) as r:
        return r.read()


def assets(res):
    found = {}
    for q in ("fingerprints", "smear", "imperfection"):
        query = urllib.parse.urlencode({"type": "Material", "q": q, "include": "downloadData", "limit": 200})
        for a in json.loads(get(f"{API}?{query}"))["foundAssets"]:
            if not a["assetId"].startswith(PREFIXES):
                continue
            for cat in a["downloadFolders"]["default"]["downloadFiletypeCategories"].values():
                for dl in cat["downloads"]:
                    if dl.get("attribute") == f"{res}-JPG":
                        found[a["assetId"]] = dl["downloadLink"]
    return found


def fetch(asset, link):
    out = os.path.join(ROOT, asset, "mask.jpg")
    if os.path.exists(out):
        return False
    with zipfile.ZipFile(io.BytesIO(get(link))) as z:
        names = z.namelist()
        pick = next((n for n in names if n.endswith("_Opacity.jpg")), None) or next((n for n in names if n.endswith("_Roughness.jpg")), None)
        if pick is None:
            return False
        data = z.read(pick)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out + ".part", "wb") as f:
        f.write(data)
    os.replace(out + ".part", out)
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--res", default="1K", choices=["1K", "2K"])
    args = p.parse_args()
    found = assets(args.res)
    print(f"{len(found)} imperfection sets at {args.res} -> {os.path.normpath(ROOT)}")
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        jobs = {pool.submit(fetch, a, link): a for a, link in sorted(found.items())}
        for f in concurrent.futures.as_completed(jobs):
            f.result()
    print("done:", len([d for d in os.listdir(ROOT) if os.path.exists(os.path.join(ROOT, d, "mask.jpg"))]), "masks")


if __name__ == "__main__":
    sys.exit(main())
