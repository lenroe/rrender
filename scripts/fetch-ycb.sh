#!/usr/bin/env bash
set -euo pipefail

RES="${1:-16k}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/third_party/ycb"
URL=https://ycb-benchmarks.s3.amazonaws.com/data/google
OBJECTS=(
  002_master_chef_can 003_cracker_box 004_sugar_box 005_tomato_soup_can 006_mustard_bottle
  007_tuna_fish_can 008_pudding_box 009_gelatin_box 010_potted_meat_can 011_banana
  019_pitcher_base 021_bleach_cleanser 024_bowl 025_mug 035_power_drill 036_wood_block
  037_scissors 040_large_marker 051_large_clamp 052_extra_large_clamp 061_foam_brick
)

mkdir -p "$DEST"
for o in "${OBJECTS[@]}"; do
  if [ -f "$DEST/$o/google_$RES/textured.obj" ]; then continue; fi
  echo "downloading $o ($RES) ..."
  curl -fsSL "$URL/${o}_google_$RES.tgz" | tar xz -C "$DEST" "$o/google_$RES/textured.obj" \
    "$o/google_$RES/textured.mtl" "$o/google_$RES/texture_map.png"
done
echo "YCB objects in $DEST"
