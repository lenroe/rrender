#!/usr/bin/env python3
"""Index and download Objaverse-LVIS objects (CC0 and CC BY 4.0 only) into third_party/objaverse.

  index        build index.json from the dataset metadata
  --sample N   download N objects that pass the metadata filter
  --all        download every object that passes the metadata filter
"""

import argparse
import concurrent.futures
import gzip
import io
import json
import os
import random
import re
import sys
import urllib.request

HF = "https://huggingface.co/datasets/allenai/objaverse/resolve/main"
HEADERS = {"User-Agent": "rrender-fetch-objaverse"}
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "third_party", "objaverse")
CATEGORIES = os.path.join(HERE, "objaverse-categories.tsv")
FIRST_ID = 50000

LICENSES = {
    "cc0": ("CC0 1.0", "https://creativecommons.org/publicdomain/zero/1.0/"),
    "by": ("CC BY 4.0", "https://creativecommons.org/licenses/by/4.0/"),
}

MAX_GLB_BYTES = 50 << 20
MIN_FACES = 100
MAX_FACES = 1_500_000
SCENE_WORDS = {
    "scene", "diorama", "environment", "room", "interior", "landscape", "terrain", "island",
    "city", "village", "bedroom", "bathroom", "office", "shop", "store",
    "warehouse", "workshop",
}
PACK_WORDS = {
    "pack", "packs", "kit", "collection", "bundle", "set", "sets", "assets", "props", "assortment",
    "variations", "variants", "pieces", "parts", "modular",
}
CHARACTER_WORDS = {
    "character", "characters", "rigged", "avatar", "npc", "humanoid", "mannequin", "anime", "chibi",
    "mixamo", "vrchat", "vroid", "cosplay",
}
SCENE_TAGS = {"diorama", "scene"}
PACK_TAGS = {"pack", "assetpack", "asset-pack", "collection", "kit"}
CHARACTER_TAGS = {"rigged", "character", "characters", "avatar", "vrchat", "mixamo", "humanoid", "rig"}
PACK_PHRASES = ["asset pack", "props pack", "this pack", "pack of", "collection of"]
SCENE_PHRASES = ["diorama", "game environment", "full scene"]


def get(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=600) as r:
        return r.read()


def cached(name):
    path = os.path.join(ROOT, name)
    if not os.path.exists(path):
        data = get(f"{HF}/{name}")
        with open(path + ".partial", "wb") as f:
            f.write(data)
        os.replace(path + ".partial", path)
    with gzip.open(path) as f:
        return json.load(f)


def category_notes():
    notes = {}
    with open(CATEGORIES) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            category, note = line.rstrip("\n").split("\t")
            notes[category] = note
    return notes


def record(meta):
    glb = (meta.get("archives") or {}).get("glb") or {}
    user = meta.get("user") or {}
    return {
        "name": meta.get("name") or "",
        "user": user.get("displayName") or user.get("username") or "",
        "username": user.get("username") or "",
        "url": meta.get("viewerUrl") or "",
        "license": meta.get("license") or "",
        "glb": glb.get("size") or 0,
        "faces": glb.get("faceCount") or meta.get("faceCount") or 0,
        "vertices": glb.get("vertexCount") or meta.get("vertexCount") or 0,
        "textures": glb.get("textureCount") or 0,
        "texture_res": glb.get("textureMaxResolution") or 0,
        "animations": meta.get("animationCount") or 0,
        "tags": sorted({t.get("slug") or t.get("name") or "" for t in meta.get("tags") or []} - {""}),
        "categories": [c.get("name") or "" for c in meta.get("categories") or []],
        "description": (meta.get("description") or "")[:600],
    }


def words(text):
    return set(re.findall(r"[a-z0-9]+", text.lower().replace("_", " ").replace("-", " ")))


def stage1(o, notes):
    reasons = []
    if o["license"] not in LICENSES:
        reasons.append("license")
    if o["glb"] > MAX_GLB_BYTES:
        reasons.append("glb size")
    if o["faces"] < MIN_FACES:
        reasons.append("few faces")
    if o["faces"] > MAX_FACES:
        reasons.append("many faces")
    if o["animations"] > 0:
        reasons.append("animated")
    note = notes.get(o["category"])
    if note == "soft":
        reasons.append("soft category")
    if note == "other":
        reasons.append("other category")
    name = words(o["name"]) - words(o["category"])
    tags = set(o["tags"])
    description = " ".join(o["description"].lower().split())
    if name & SCENE_WORDS or tags & SCENE_TAGS or any(p in description for p in SCENE_PHRASES):
        reasons.append("scene words")
    if name & PACK_WORDS or tags & PACK_TAGS or any(p in description for p in PACK_PHRASES):
        reasons.append("pack words")
    if name & CHARACTER_WORDS or tags & CHARACTER_TAGS:
        reasons.append("character words")
    return reasons


def build_index(refresh):
    path = os.path.join(ROOT, "index.json")
    old = {}
    if os.path.exists(path):
        with open(path) as f:
            old = json.load(f)["objects"]
    lvis = cached("lvis-annotations.json.gz")
    category = {uid: c for c, uids in lvis.items() for uid in uids}
    uids = sorted(category)
    objects = {}
    if old and not refresh:
        objects = {uid: {k: v for k, v in old[uid].items() if k not in ("stage1",)} for uid in uids if uid in old}
    missing = [uid for uid in uids if uid not in objects]
    if missing:
        paths = cached("object-paths.json.gz")
        shards = sorted({paths[uid].split("/")[1] for uid in missing})
        wanted = set(missing)
        print(f"reading {len(shards)} metadata files for {len(missing)} objects", flush=True)

        def shard(name):
            meta = json.load(gzip.GzipFile(fileobj=io.BytesIO(get(f"{HF}/metadata/{name}.json.gz"))))
            return {uid: record(m) for uid, m in meta.items() if uid in wanted}

        with concurrent.futures.ThreadPoolExecutor(8) as pool:
            for i, part in enumerate(pool.map(shard, shards), 1):
                objects.update(part)
                if i % 20 == 0 or i == len(shards):
                    print(f"  {i}/{len(shards)}", flush=True)
        for uid in missing:
            objects[uid]["glb_path"] = paths[uid]
    notes = category_notes()
    for i, uid in enumerate(uids):
        o = objects.setdefault(uid, {"name": "", "license": "", "glb": 0, "faces": 0, "textures": 0, "animations": 0, "tags": [], "description": ""})
        o["i"] = i
        o["category"] = category[uid]
        if uid in old and "check" in old[uid]:
            o["check"] = old[uid]["check"]
        o["stage1"] = stage1(o, notes)
    os.makedirs(ROOT, exist_ok=True)
    with open(path + ".partial", "w") as f:
        json.dump({"first_id": FIRST_ID, "uids": uids, "objects": {uid: objects[uid] for uid in uids}}, f, separators=(",", ":"))
    os.replace(path + ".partial", path)
    report(uids, objects)
    return uids, objects


def report(uids, objects):
    counts, first = {}, {}
    for uid in uids:
        r = objects[uid]["stage1"]
        for x in r:
            counts[x] = counts.get(x, 0) + 1
        if r:
            first[r[0]] = first.get(r[0], 0) + 1
    print(f"{len(uids)} LVIS objects; stage 1 rules out (any reason / first reason):")
    for x in sorted(counts, key=lambda x: -counts[x]):
        print(f"  {x:18} {counts[x]:6} {first.get(x, 0):6}")
    passing = [objects[u] for u in uids if not objects[u]["stage1"]]
    categories = {o["category"] for o in passing}
    gb = sum(o["glb"] for o in passing) / 1e9
    print(f"passing: {len(passing)} objects in {len(categories)} categories, {gb:.1f} GB of GLB")


def fetch(uid, o):
    out = os.path.join(ROOT, "glbs", f"{uid}.glb")
    if os.path.exists(out):
        return 0
    data = get(f"{HF}/{o['glb_path']}")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out + ".partial", "wb") as f:
        f.write(data)
    os.replace(out + ".partial", out)
    return len(data)


def sample(uids, objects, n, per_category, seed):
    rng = random.Random(seed)
    by_category = {}
    for uid in uids:
        if not objects[uid]["stage1"]:
            by_category.setdefault(objects[uid]["category"], []).append(uid)
    full = sorted(c for c, us in by_category.items() if len(us) >= per_category)
    pick = []
    for c in rng.sample(full, min(len(full), -(-n // per_category))):
        pick += rng.sample(by_category[c], per_category)
    return sorted(pick[:n])


def write_attribution(uids, objects):
    present = [u for u in uids if os.path.exists(os.path.join(ROOT, "glbs", f"{u}.glb"))]
    credits = [credit(u, objects[u]) for u in present]
    with open(os.path.join(ROOT, "attribution.json"), "w") as f:
        json.dump(credits, f, indent=1)
    with open(os.path.join(ROOT, "ATTRIBUTION.md"), "w") as f:
        f.write(
            "# Objaverse objects\n\nFrom Objaverse (Deitke et al., 2023, https://objaverse.allenai.org), "
            "LVIS subset, as uploaded to Sketchfab by their creators. Changes: converted from GLB "
            "and rescaled by rrender.\n\n"
        )
        for c in credits:
            f.write(f'- "{c["title"]}" by {c["creator"]} ({c["url"]}), {c["license"]} ({c["license_url"]}); BOP id {c["obj_id"]}\n')
    print(f"credits of {len(present)} objects -> {os.path.normpath(os.path.join(ROOT, 'ATTRIBUTION.md'))}")


def credit(uid, o):
    name, url = LICENSES[o["license"]]
    return {
        "uid": uid,
        "obj_id": FIRST_ID + o["i"],
        "title": o["name"],
        "creator": o["user"],
        "url": o["url"] or f"https://sketchfab.com/3d-models/{uid}",
        "license": name,
        "license_url": url,
        "changes": "converted, rescaled",
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", nargs="?", choices=["index"])
    p.add_argument("--refresh", action="store_true", help="read the metadata again")
    p.add_argument("--sample", type=int)
    p.add_argument("--per-category", type=int, default=6)
    p.add_argument("--all", action="store_true")
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()
    os.makedirs(ROOT, exist_ok=True)
    if args.command == "index" or not os.path.exists(os.path.join(ROOT, "index.json")):
        uids, objects = build_index(args.refresh)
    else:
        with open(os.path.join(ROOT, "index.json")) as f:
            index = json.load(f)
        uids, objects = index["uids"], index["objects"]
    if args.all:
        pick = [u for u in uids if not objects[u]["stage1"]]
    elif args.sample:
        pick = sample(uids, objects, args.sample, args.per_category, args.seed)
    else:
        return
    gb = sum(objects[u]["glb"] for u in pick) / 1e9
    print(f"{len(pick)} objects ({gb:.2f} GB listed, the files about half) -> {os.path.normpath(os.path.join(ROOT, 'glbs'))}", flush=True)
    with concurrent.futures.ThreadPoolExecutor(8) as pool:
        jobs = [pool.submit(fetch, u, objects[u]) for u in pick]
        for i, job in enumerate(concurrent.futures.as_completed(jobs), 1):
            try:
                job.result()
            except Exception as e:
                print("  skipped:", e, file=sys.stderr)
            if i % 50 == 0 or i == len(jobs):
                print(f"  {i}/{len(jobs)}", flush=True)
    write_attribution(uids, objects)


if __name__ == "__main__":
    sys.exit(main())
