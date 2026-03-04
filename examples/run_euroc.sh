#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <cam0_data.csv> <cam1_data.csv> [out_traj.txt]"
  exit 1
fi

LEFT_CSV="$1"
RIGHT_CSV="$2"
OUT="${3:-trajectory_euroc.txt}"

make -C "$(dirname "$0")/.." -j4
"$(dirname "$0")/../bin/stereo_vo" \
  --mode euroc \
  --left_csv "$LEFT_CSV" \
  --right_csv "$RIGHT_CSV" \
  --calib "$(dirname "$0")/../data/euroc_calib.txt" \
  --out "$OUT"

echo "trajectory written to $OUT"
