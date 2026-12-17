#!/usr/bin/env python3
"""Render the scenes exported by the `validate` example with Mitsuba 3 and compare with rrender.

    python scripts/validate_mitsuba.py <out> [--variant scalar_rgb] [--bench <validate binary>]
"""
import argparse
import json
import subprocess
import time
from pathlib import Path

import numpy as np
import mitsuba as mi

parser = argparse.ArgumentParser()
parser.add_argument("out", nargs="?", default="out/validate")
parser.add_argument("--variant")
parser.add_argument("--bench", metavar="VALIDATE_BINARY", help="time against rrender's validate example")
parser.add_argument("--rounds", type=int, default=2)
args = parser.parse_args()
out = Path(args.out)
for v in [args.variant] if args.variant else ["metal_ad_rgb", "llvm_ad_rgb", "scalar_rgb"]:
    try:
        mi.set_variant(v)
        break
    except Exception:
        continue
print(f"Mitsuba {mi.__version__} ({mi.variant()})")


def mitsuba_scene(d):
    scene = {
        "type": "scene",
        "integrator": {"type": "path", "max_depth": d["max_depth"]},
        "sensor": {
            "type": "perspective",
            "fov": d["vfov_deg"],
            "fov_axis": "y",
            "to_world": mi.ScalarTransform4f().look_at(origin=d["eye"], target=d["target"], up=[0, 1, 0]),
            "film": {"type": "hdrfilm", "width": d["width"], "height": d["height"], "rfilter": {"type": "box"}, "pixel_format": "rgb"},
            "sampler": {"type": "independent", "sample_count": d["spp"]},
        },
        "env": {"type": "constant", "radiance": {"type": "rgb", "value": d["env"]}},
    }
    for i, o in enumerate(d["objects"]):
        shape = {"type": "obj", "filename": str(out / o["obj"]), "bsdf": o["bsdf"]}
        if o["emitter"] is not None:
            shape["emitter"] = {"type": "area", "radiance": {"type": "rgb", "value": o["emitter"]}}
        scene[f"shape{i}"] = shape
    return mi.load_dict(scene)


def display(img):
    return np.clip((img / (1.0 + img)) ** (1 / 2.2), 0, 1)


def luminance(img):
    return img[..., 0] * 0.2126 + img[..., 1] * 0.7152 + img[..., 2] * 0.0722


def load_exr(path):
    return np.array(mi.Bitmap(str(path)).convert(mi.Bitmap.PixelFormat.RGB, mi.Struct.Type.Float32))


def relative_noise(a, b):
    la, lb = luminance(a), luminance(b)
    return np.std(la - lb) / np.sqrt(2) / (0.5 * (la.mean() + lb.mean()))


def bench():
    print(f"{'scene':10s} {'rrender':>9s} {'Mitsuba':>9s} {'(1st run)':>10s} {'speed':>7s} {'noise rr':>9s} {'noise mi':>9s} {'equal-noise':>12s}")
    totals = [0.0, 0.0]
    for desc in sorted(out.glob("*.json")):
        name, d = desc.stem, json.loads(desc.read_text())
        scene = mitsuba_scene(d)
        t0 = time.perf_counter()
        np.array(mi.render(scene, spp=d["spp"], seed=0))
        first = time.perf_counter() - t0
        t_rr, t_mi, imgs = [], [], {}
        for _ in range(args.rounds):
            res = subprocess.run([args.bench, str(out), str(d["spp"]), "--bench", name], capture_output=True, text=True, check=True)
            t_rr += [float(x) for x in res.stdout.split("BENCH")[1].split()]
            for seed in (1, 2):
                t0 = time.perf_counter()
                imgs[seed] = np.array(mi.render(scene, spp=d["spp"], seed=seed))[..., :3]
                t_mi.append(time.perf_counter() - t0)
        tr, tm = min(t_rr), min(t_mi)
        nr = relative_noise(load_exr(out / f"{name}_rrender_s1.exr"), load_exr(out / f"{name}_rrender_s2.exr"))
        nm = relative_noise(imgs[1], imgs[2])
        efficiency = (tm * nm**2) / (tr * nr**2)
        totals[0] += tr
        totals[1] += tm
        print(f"{name:10s} {tr * 1e3:7.0f}ms {tm * 1e3:7.0f}ms {first * 1e3:8.0f}ms {tm / tr:6.2f}x {nr:9.4f} {nm:9.4f} {efficiency:11.2f}x")
    print(f"{'total':10s} {totals[0] * 1e3:7.0f}ms {totals[1] * 1e3:7.0f}ms {'':>10s} {totals[1] / totals[0]:6.2f}x")
    print("speed = Mitsuba time / rrender time at equal spp; equal-noise = how much faster rrender reaches the same noise.")


if args.bench:
    bench()
    raise SystemExit

for desc in sorted(out.glob("*.json")):
    name = desc.stem
    d = json.loads(desc.read_text())
    ref = np.array(mi.render(mitsuba_scene(d), spp=d["spp"]))[..., :3]
    mi.util.write_bitmap(str(out / f"{name}_mitsuba.exr"), ref)
    ours = load_exr(out / f"{name}_rrender.exr")
    h, w = ours.shape[:2]

    regions = {
        "left object": (slice(h // 4, 3 * h // 4), slice(0, w // 2)),
        "right object": (slice(h // 4, 3 * h // 4), slice(w // 2, w)),
        "floor": (slice(5 * h // 6, h), slice(0, w)),
    }
    lo, lr = luminance(ours), luminance(ref)
    overall = lo.mean() / lr.mean() - 1
    parts = ", ".join(f"{k} {lo[r].mean() / lr[r].mean() - 1:+.1%}" for k, r in regions.items())
    rel_rmse = np.sqrt(np.mean((lo - lr) ** 2)) / lr.mean()
    print(f"{name:10s} mean {overall:+.2%} ({parts}); relative RMSE {rel_rmse:.3f}")

    diff = np.clip((lo - lr) / (lr + 0.05), -0.5, 0.5) / 0.5
    heat = np.stack([np.clip(diff, 0, 1), np.zeros_like(diff), np.clip(-diff, 0, 1)], -1)
    sheet = np.concatenate([display(ours), display(ref), heat], axis=1)
    mi.util.write_bitmap(str(out / f"{name}_compare.png"), sheet, write_async=False)
