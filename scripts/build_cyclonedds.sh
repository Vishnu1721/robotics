#!/usr/bin/env bash
# Build CycloneDDS C 0.10.2 (the version Unitree robots use) into a project-local prefix.
# Needed because cyclonedds==0.10.2 has no macOS arm64 wheel for Python 3.11.
# No sudo, no system-wide install: output goes to .local/cyclonedds (gitignored).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/sdk/cyclonedds"
PREFIX="$ROOT/.local/cyclonedds"
BUILD="$ROOT/.local/build/cyclonedds"

if [ ! -d "$SRC" ]; then
  git clone --depth 1 --branch 0.10.2 https://github.com/eclipse-cyclonedds/cyclonedds.git "$SRC"
fi

cmake -S "$SRC" -B "$BUILD" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PREFIX" \
  -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DBUILD_IDLC_TESTING=OFF \
  -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build "$BUILD"
cmake --install "$BUILD"

echo
echo "Installed to $PREFIX"
echo "Now run:  export CYCLONEDDS_HOME=\"$PREFIX\" && uv sync --extra sim --extra unitree"
