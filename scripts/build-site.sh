#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

TARGET_DIR="${CARGO_TARGET_DIR:-$REPO_ROOT/target}"
DIST_DIR="$REPO_ROOT/site/dist"
WASM_OUT="$TARGET_DIR/wasm32-wasip1/release/dft-atpg-wasm.wasm"

echo "==> Building dft-atpg-wasm (wasm32-wasip1, release)..."
CARGO_TARGET_DIR="$TARGET_DIR" cargo build \
  -p dft-atpg-wasm \
  --target wasm32-wasip1 \
  --release

if [[ ! -f "$WASM_OUT" ]]; then
  echo "error: expected WASM binary not found at $WASM_OUT" >&2
  exit 1
fi

echo "==> Staging static workbench into $DIST_DIR..."
rm -rf "$DIST_DIR"
mkdir -p "$DIST_DIR/assets/wasm" "$DIST_DIR/assets/brand"

cp "$REPO_ROOT/site/index.html" "$DIST_DIR/index.html"
cp "$REPO_ROOT/site/404.html" "$DIST_DIR/404.html"
if [[ -f "$REPO_ROOT/site/_headers" ]]; then
  cp "$REPO_ROOT/site/_headers" "$DIST_DIR/_headers"
fi
cp "$REPO_ROOT/site/assets/styles.css" "$DIST_DIR/assets/styles.css"
cp "$REPO_ROOT/site/assets/workbench.js" "$DIST_DIR/assets/workbench.js"
cp "$REPO_ROOT/site/assets/workbench-worker.js" "$DIST_DIR/assets/workbench-worker.js"
cp "$REPO_ROOT/site/assets/brand/"*.webp "$DIST_DIR/assets/brand/"
cp "$WASM_OUT" "$DIST_DIR/assets/wasm/dft-atpg-wasm.wasm"

WASM_BYTES="$(wc -c < "$DIST_DIR/assets/wasm/dft-atpg-wasm.wasm" | tr -d ' ')"
echo "==> Staged site/dist (dft-atpg-wasm.wasm: ${WASM_BYTES} bytes)"
