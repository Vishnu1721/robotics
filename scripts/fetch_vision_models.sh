#!/usr/bin/env bash
# Fetch the small vision assets into models/ (gitignored). ~1.4 MB total. SHA-256 verified.
#   - YuNet face detector (OpenCV 5.x dynamic-shape export), MIT license, 229,738 bytes
#   - a sample photo with several faces for offline testing (opencv_zoo example output), 1,147,146 bytes
# Source: github.com/opencv/opencv_zoo @ 48b10fa505aeb51fbd127fc60a5c660040e823b7 (Git LFS media)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/models/vision"
COMMIT=48b10fa505aeb51fbd127fc60a5c660040e823b7
BASE="https://media.githubusercontent.com/media/opencv/opencv_zoo/$COMMIT/models/face_detection_yunet"
mkdir -p "$DEST"

fetch() {  # url  file  sha256
  local out="$DEST/$2"
  if [ -f "$out" ] && echo "$3  $out" | shasum -a 256 -c --status; then echo "ok   $2 (cached)"; return; fi
  curl -fsSL -o "$out.part" "$1"
  echo "$3  $out.part" | shasum -a 256 -c --status || { rm -f "$out.part"; echo "SHA-256 mismatch: $2" >&2; exit 1; }
  mv "$out.part" "$out"; echo "ok   $2 ($(stat -f %z "$out") bytes)"
}

fetch "$BASE/face_detection_yunet_2026may.onnx" face_detection_yunet_2026may.onnx \
  ebafce4e3c118d6554634be5c27ab333b4c047a9a8c3faf1d7cf93101c22f0f0
fetch "$BASE/example_outputs/largest_selfie.jpg" sample_faces.jpg \
  ab8413ad9bb4f53068f4fb63c6747e5989991dd02241c923d5595b614ecf2bf6
