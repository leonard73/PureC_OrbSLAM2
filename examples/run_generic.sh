#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <sequence.txt> <calib.txt> [out_traj.txt]"
  exit 1
fi

SEQ="$1"
CALIB="$2"
OUT="${3:-trajectory_generic.txt}"

make -C "$(dirname "$0")/.." -j4
"$(dirname "$0")/../bin/stereo_vo" \
  --mode generic \
  --seq "$SEQ" \
  --calib "$CALIB" \
  --out "$OUT"

echo "trajectory written to $OUT"
