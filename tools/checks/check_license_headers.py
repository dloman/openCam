#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Every source file we own carries an SPDX license identifier. Third-party code under
third_party/ keeps its own headers and is checked through the registry instead.
Code ported from another project must keep the original copyright line in addition to ours."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SUFFIXES = {".h", ".hpp", ".cc", ".cpp", ".c", ".py", ".sh", ".bazel", ".js", ".dart"}
SKIP_DIRS = {".git", "third_party", "build-smoke"}


def main():
    missing = []
    for p in ROOT.rglob("*"):
        if not p.is_file() or p.suffix not in SUFFIXES:
            continue
        if any(part in SKIP_DIRS or part.startswith("bazel-") for part in p.relative_to(ROOT).parts):
            continue
        head = p.read_text(errors="replace")[:600]
        if "SPDX-License-Identifier:" not in head:
            missing.append(p.relative_to(ROOT).as_posix())
    for m in missing:
        print("MISSING SPDX HEADER:", m)
    print(f"check_license_headers: {len(missing)} missing")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
