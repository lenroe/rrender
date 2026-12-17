#!/usr/bin/env python3
"""Fetch annotations and a sample of images from a remote BOP archive, for `cargo bop-stats`.

  scripts/fetch-bop-sample.py <dataset> <archive> [images] [out dir]
  scripts/fetch-bop-sample.py ycbv ycbv_test_bop19.zip 200
  scripts/fetch-bop-sample.py ycbv ycbv_models.zip
  scripts/fetch-bop-sample.py xyzibd xyzibd_val.zip --list
"""

import io
import os
import re
import sys
import urllib.request
import zipfile

BLOCK = 1 << 20
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "third_party", "bop")


class RemoteFile(io.RawIOBase):

    def __init__(self, url):
        self.url, self.pos, self.blocks = url, 0, {}
        req = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(req) as r:
            self.size = int(r.headers["Content-Length"])
            self.url = r.url
        self.fetched = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = {0: offset, 1: self.pos + offset, 2: self.size + offset}[whence]
        return self.pos

    def block(self, k):
        if k not in self.blocks:
            if len(self.blocks) > 256:
                self.blocks.clear()
            start, end = k * BLOCK, min(self.size, (k + 1) * BLOCK) - 1
            req = urllib.request.Request(self.url, headers={"Range": f"bytes={start}-{end}"})
            with urllib.request.urlopen(req) as r:
                if r.status != 206:
                    raise RuntimeError(f"no range support ({r.status})")
                self.blocks[k] = r.read()
            self.fetched += end - start + 1
        return self.blocks[k]

    def read(self, n=-1):
        if n < 0:
            n = self.size - self.pos
        out = bytearray()
        while n > 0 and self.pos < self.size:
            b = self.block(self.pos // BLOCK)
            off = self.pos % BLOCK
            chunk = b[off:off + n]
            out += chunk
            self.pos += len(chunk)
            n -= len(chunk)
        return bytes(out)

    def readinto(self, buf):
        data = self.read(len(buf))
        buf[: len(data)] = data
        return len(data)


def main():
    args = sys.argv[1:]
    if len(args) < 2:
        sys.exit(__doc__)
    dataset, archive = args[0], args[1]
    url = f"https://huggingface.co/datasets/bop-benchmark/{dataset}/resolve/main/{archive}"
    remote = RemoteFile(url)
    zf = zipfile.ZipFile(io.BufferedReader(remote, BLOCK))
    names = [n for n in zf.namelist() if not n.endswith("/")]
    if len(args) > 2 and args[2] == "--list":
        folders = sorted({re.sub(r"/[^/]*$", "/", re.sub(r"^[^/]*/[^/]*/", "", n)) for n in names})
        print(f"{len(names)} files; per scene:", ", ".join(f for f in folders if f))
        print("top:", sorted({n.split("/")[0] + "/" + n.split("/")[1] for n in names if n.count("/") >= 1})[:5])
        return
    images = int(args[2]) if len(args) > 2 else 200
    out = args[3] if len(args) > 3 else os.path.normpath(ROOT)
    split = os.path.splitext(archive)[0]
    annotations = [n for n in names if re.search(r"(/scene_(gt|gt_info|camera)[^/]*|models_info)\.json$", n)]
    has_gt = set(annotations)

    def annotated(n):
        scene, folder = n.rsplit("/", 2)[:2]
        sensor = re.sub(r"^(rgb|gray)", "", folder)
        return f"{scene}/scene_gt{sensor}.json" in has_gt

    pictures = sorted(n for n in names if re.search(r"/(rgb|gray)[^/]*/\d+\.(png|jpg|tif)$", n) and annotated(n))
    step = max(1, len(pictures) // max(images, 1))
    chosen = pictures[::step][:images] if images else []
    depth = []
    for n in chosen:
        folder, file = n.rsplit("/", 2)[-2:]
        stem = os.path.splitext(file)[0]
        scene = n.rsplit("/", 2)[0]
        dfolder = folder.replace("rgb", "depth").replace("gray", "depth")
        match = [m for m in names if m.startswith(f"{scene}/{dfolder}/{stem}.")]
        depth.extend(match[:1])
    todo = annotations + chosen + depth
    base = os.path.realpath(os.path.join(out, dataset, split))
    for k, n in enumerate(todo):
        path = os.path.realpath(os.path.join(base, n))
        if os.path.commonpath([base, path]) != base:
            sys.exit(f"{n}: archive entry leaves {base}")
        if os.path.exists(path):
            continue
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with zf.open(n) as src, open(path + ".part", "wb") as dst:
            dst.write(src.read())
        os.replace(path + ".part", path)
        if k % 50 == 0:
            print(f"{k}/{len(todo)} files, {remote.fetched / 1e6:.0f} MB fetched", flush=True)
    print(f"{dataset} {split}: {len(annotations)} annotation files, {len(chosen)} images, {len(depth)} depth maps, {remote.fetched / 1e6:.0f} MB fetched -> {out}/{dataset}/{split}")


if __name__ == "__main__":
    main()
