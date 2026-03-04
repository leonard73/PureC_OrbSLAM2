#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <input_png_dir> <output_pgm_dir>"
  exit 1
fi

IN_DIR="$1"
OUT_DIR="$2"
mkdir -p "$OUT_DIR"

if command -v magick >/dev/null 2>&1; then
  for f in "$IN_DIR"/*.png; do
    [ -e "$f" ] || continue
    base="$(basename "$f" .png)"
    magick "$f" -colorspace Gray "$OUT_DIR/$base.pgm"
  done
elif command -v ffmpeg >/dev/null 2>&1; then
  for f in "$IN_DIR"/*.png; do
    [ -e "$f" ] || continue
    base="$(basename "$f" .png)"
    ffmpeg -loglevel error -y -i "$f" -pix_fmt gray "$OUT_DIR/$base.pgm"
  done
else
  echo "Need either 'magick' or 'ffmpeg' installed for conversion." >&2
  exit 1
fi

echo "Converted PNG -> PGM in $OUT_DIR"
