#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# Fetches the pinned Clipper2 source archive for the non-Bazel smoke build
# (tools/dev/smoke_build.sh). Bazel uses the http_archive in MODULE.bazel instead; keep the
# version and sha256 here identical to it.
# Usage: fetch_sources.sh <dest-dir>   -> prints the extracted Clipper2Lib directory.
set -euo pipefail
VERSION=2.0.1
SHA256=2a3693aceab4aed3e39b743e038d87701acc53cf05ed7b2013aab3e0aec5287e
URL="https://github.com/AngusJohnson/Clipper2/archive/refs/tags/Clipper2_${VERSION}.tar.gz"
DEST="$1"
LIB="$DEST/Clipper2-Clipper2_${VERSION}/CPP/Clipper2Lib"
if [ ! -f "$LIB/include/clipper2/clipper.h" ]; then
  mkdir -p "$DEST"
  curl -fsSL -o "$DEST/clipper2.tar.gz" "$URL" >&2
  actual=$( (sha256sum "$DEST/clipper2.tar.gz" 2>/dev/null || shasum -a 256 "$DEST/clipper2.tar.gz") | cut -d' ' -f1)
  if [ "$actual" != "$SHA256" ]; then
    echo "clipper2: sha256 mismatch ($actual)" >&2
    rm -f "$DEST/clipper2.tar.gz"
    exit 1
  fi
  tar -xzf "$DEST/clipper2.tar.gz" -C "$DEST"
fi
echo "$LIB"
