#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Every source file we own carries an SPDX license identifier. Third-party code under
third_party/ keeps its own headers and is checked through the registry instead.
Code ported from another project must keep the original copyright line in addition to ours.
Files we own are AGPL-3.0-or-later, except CAD plugins under plugins/, which are Apache-2.0
(decision 0006)."""
import re
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SUFFIXES = {".h", ".hpp", ".cc", ".cpp", ".c", ".py", ".sh", ".bazel", ".js", ".dart"}
SKIP_DIRS = {".git", ".claude", "third_party", "build-smoke"}  # .claude: agent worktrees
SPDX = re.compile(r"SPDX-License-Identifier:\s*(\S+)")


def expectedLicense(rel):
    return "Apache-2.0" if rel.parts[0] == "plugins" else "AGPL-3.0-or-later"


def main():
    missing = []
    wrong = []
    for p in ROOT.rglob("*"):
        if not p.is_file() or p.suffix not in SUFFIXES:
            continue
        if any(part in SKIP_DIRS or part.startswith("bazel-") for part in p.relative_to(ROOT).parts):
            continue
        rel = p.relative_to(ROOT)
        m = SPDX.search(p.read_text(errors="replace")[:600])
        if not m:
            missing.append(rel.as_posix())
        elif m.group(1) != expectedLicense(rel):
            wrong.append((rel.as_posix(), m.group(1), expectedLicense(rel)))
    for m in missing:
        print("MISSING SPDX HEADER:", m)
    for path, got, want in wrong:
        print(f"WRONG LICENSE: {path}: {got}, expected {want}")
    print(f"check_license_headers: {len(missing)} missing, {len(wrong)} wrong license")
    return 1 if missing or wrong else 0


if __name__ == "__main__":
    sys.exit(main())
