#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
ROOT="$(cd .. && pwd)"

if [ ! -d "$ROOT/third_party/oidn/lib" ]; then ./fetch-oidn.sh; fi
./fetch-ycb.sh 16k
python3 -I fetch-gso.py --count 200
python3 -I fetch-polyhaven.py "$@"
python3 -I fetch-ambientcg.py
