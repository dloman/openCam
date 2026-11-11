#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# CI self-test for the boundary guards (task S1F). Plants deliberate violations in a
# throwaway checkout and fails unless each guard rejects them:
#   1. check_boundaries.py: a port header including a third-party header.
#   2. Bazel layering_check: a target including a header from a target it does not depend on.
# Usage: boundary_selftest.sh [--no-bazel]. Run from the repository root. Modifies the working
# tree, so run it only in CI or on a disposable checkout; it cleans up after itself.
set -euo pipefail
cd "$(dirname "$0")/../.."

fail=0
planted_header=engine/ports/zz_selftest_violation.h
planted_pkg=zz_selftest_layering
cleanup() { rm -f "$planted_header"; rm -rf "$planted_pkg"; }
trap cleanup EXIT

# 1. Port header pulling in a third-party header (Clipper2 prefix from the registry).
printf '#pragma once\n#include "clipper2/clipper.h"\n' > "$planted_header"
if python3 tools/checks/check_boundaries.py > /dev/null; then
  echo "SELFTEST FAIL: check_boundaries.py accepted a port header with a third-party include"
  fail=1
else
  echo "selftest ok: check_boundaries.py rejected the planted violation"
fi
rm -f "$planted_header"

# 2. layering_check: include engine/types/vec.h while depending only on a port target.
if [ "${1:-}" != "--no-bazel" ]; then
  mkdir -p "$planted_pkg"
  cat > "$planted_pkg/BUILD.bazel" <<'EOF'
cc_library(
    name = "bad",
    srcs = ["bad.cc"],
    deps = ["//engine/ports:geometry_kernel"],
)
EOF
  printf '#include "engine/types/vec.h"\nint zzSelftest() { return 0; }\n' > "$planted_pkg/bad.cc"
  if bazel build "//$planted_pkg:bad" > selftest_bazel.log 2>&1; then
    echo "SELFTEST FAIL: layering_check accepted an include of an undeclared dependency"
    fail=1
  elif grep -q "does not depend on a module exporting" selftest_bazel.log; then
    echo "selftest ok: layering_check rejected the planted violation"
  else
    echo "SELFTEST FAIL: build failed, but not with a layering_check error:"
    cat selftest_bazel.log
    fail=1
  fi
  rm -f selftest_bazel.log
fi
exit $fail
