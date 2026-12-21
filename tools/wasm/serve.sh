#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# Builds the hsim site and serves it on this machine only (127.0.0.1), or copies it to a folder
# for the shop PC. Browsers do not run ES modules, workers, or WebAssembly from file:// pages,
# so the folder must be opened through a local static server (any will do; nothing is uploaded).
#
#   tools/wasm/serve.sh                 # build (release) and serve on http://127.0.0.1:8000/
#   tools/wasm/serve.sh 8080            # another port
#   tools/wasm/serve.sh --copy DIR      # build and copy a self-contained folder to DIR
set -euo pipefail
cd "$(dirname "$0")/../.."
bazel build --config=wasm -c opt //tools/wasm:hsim_site
SITE="$(bazel info --config=wasm -c opt bazel-bin)/tools/wasm/hsim_site"
if [[ "${1:-}" == "--copy" ]]; then
  DEST="${2:?usage: serve.sh --copy DIR}"
  mkdir -p "$DEST"
  cp -RL "$SITE/." "$DEST/"
  chmod -R u+w "$DEST"
  echo "hsim copied to $DEST. Serve it with: python3 -m http.server --bind 127.0.0.1 --directory \"$DEST\" 8000"
  exit 0
fi
PORT="${1:-8000}"
echo "hsim: http://127.0.0.1:$PORT/"
exec python3 -m http.server --bind 127.0.0.1 --directory "$SITE" "$PORT"
