#!/usr/bin/env bash
# build_wasm.sh — compile the embind wrapper to web/flightdyn.{js,wasm} (ES6 module).
#
# Prerequisite: emsdk active in this shell, e.g.
#   git clone https://github.com/emscripten-core/emsdk && cd emsdk
#   ./emsdk install latest && ./emsdk activate latest && source ./emsdk_env.sh
#
# Then from the repo root:
#   ./build_wasm.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="$ROOT/web"
mkdir -p "$OUT_DIR"

if ! command -v emcc >/dev/null 2>&1; then
  echo "error: emcc not found. Activate emsdk first (see header of this script)." >&2
  exit 1
fi

emcc "$ROOT/bindings/flightdyn_bind.cpp" \
  -I"$ROOT/include" \
  -std=c++17 -O3 \
  -Wall -Wextra -Wpedantic \
  --bind \
  -s MODULARIZE=1 \
  -s EXPORT_ES6=1 \
  -s ENVIRONMENT=web \
  -s ALLOW_MEMORY_GROWTH=1 \
  -o "$OUT_DIR/flightdyn.js"

echo "built: $OUT_DIR/flightdyn.js + $OUT_DIR/flightdyn.wasm"
