#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <kitti_seq_root> <times.txt> [out_traj.txt]"
  exit 1
fi

ROOT="$1"
TIMES="$2"
OUT="${3:-trajectory_kitti.txt}"

make -C "$(dirname "$0")/.." -j4
"$(dirname "$0")/../bin/stereo_vo" \
  --mode kitti \
  --kitti_root "$ROOT" \
  --times "$TIMES" \
  --calib "$(dirname "$0")/../data/kitti_00_calib.txt" \
  --out "$OUT"

echo "trajectory written to $OUT"
