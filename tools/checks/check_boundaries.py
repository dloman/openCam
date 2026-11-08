#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Dependency-isolation checks (build-plan/12). Run from the repository root.

1. Port headers and types may include only the C++ standard library, other port headers, and
   //engine/types headers.
2. No file outside engine/adapters/ or app/adapters/ may include a third-party header
   (prefixes listed per dependency in tools/deps_registry/registry.yaml).
3. No BUILD file outside adapter packages and third_party/ may reference //third_party.

Backs up Bazel `visibility` and `layering_check`, which are the primary enforcement.
Exit code 0 when clean, 1 when violations are found.
"""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.M)
CODE_SUFFIXES = {".h", ".hpp", ".cc", ".cpp", ".c"}
ADAPTER_DIRS = ("engine/adapters/", "app/adapters/")
SCAN_DIRS = ("engine", "app", "post", "viewport", "tools")


def load_prefixes():
    text = (ROOT / "tools/deps_registry/registry.yaml").read_text()
    prefixes = []
    for m in re.finditer(r"include_prefixes:\s*\[([^\]]*)\]", text):
        prefixes += [p.strip().strip('"').strip("'") for p in m.group(1).split(",") if p.strip()]
    return prefixes


def is_std(header):
    # Standard headers have no extension or are C headers in angle brackets.
    return "/" not in header and ("." not in header or header in {"stdint.h", "stddef.h", "string.h", "math.h"})


def main():
    prefixes = load_prefixes()
    violations = []
    for d in SCAN_DIRS:
        base = ROOT / d
        if not base.exists():
            continue
        for path in base.rglob("*"):
            rel = path.relative_to(ROOT).as_posix()
            if path.suffix in CODE_SUFFIXES:
                includes = INCLUDE_RE.findall(path.read_text(errors="replace"))
                in_adapter = rel.startswith(ADAPTER_DIRS)
                if rel.startswith(("engine/ports/", "engine/types/")) and path.suffix == ".h":
                    for inc in includes:
                        if not (is_std(inc) or inc.startswith(("engine/types/", "engine/ports/"))):
                            violations.append(f"{rel}: port/type header includes non-std '{inc}'")
                if not in_adapter:
                    for inc in includes:
                        if any(inc.startswith(p) for p in prefixes):
                            violations.append(f"{rel}: third-party include '{inc}' outside adapters")
            elif path.name in ("BUILD", "BUILD.bazel"):
                if not rel.startswith(ADAPTER_DIRS) and "//third_party" in path.read_text():
                    violations.append(f"{rel}: references //third_party outside an adapter package")
    for v in violations:
        print("BOUNDARY VIOLATION:", v)
    print(f"check_boundaries: {len(violations)} violation(s)")
    return 1 if violations else 0


if __name__ == "__main__":
    sys.exit(main())
