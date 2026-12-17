#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Registry checks (build-plan/12): every //third_party/<lib> package is registered, every
registered dependency uses an approved license. Run from the repository root."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]


def main():
    text = (ROOT / "tools/deps_registry/registry.yaml").read_text()
    approved_block = re.search(r"approved_licenses:\n((?:\s+- .+\n)+)", text).group(1)
    approved = {l.strip()[2:].strip() for l in approved_block.splitlines() if l.strip()}
    registered = set(re.findall(r"package:\s*//third_party/([\w\-]+)", text))
    rejected_block = re.search(r"rejected_licenses:.*?\n((?:\s+- .+\n)+)", text, re.S).group(1)
    rejected = {l.strip()[2:].split("#")[0].strip() for l in rejected_block.splitlines() if l.strip()}
    approved = {a.split("#")[0].strip() for a in approved}
    # Whole SPDX expression up to a trailing comment, e.g. "Apache-2.0 WITH LLVM-exception".
    licenses = re.findall(r"^\s+license:\s*([^#\n]*?)\s*(?:#.*)?$", text, re.M)
    errors = []
    for lic in licenses:
        if lic in rejected:
            errors.append(f"license '{lic}' is incompatible with AGPL-3.0")
        elif lic not in approved:
            errors.append(f"license '{lic}' is not on the approved list")
    tp = ROOT / "third_party"
    for d in sorted(p.name for p in tp.iterdir() if p.is_dir()) if tp.exists() else []:
        if d not in registered:
            errors.append(f"third_party/{d} is not in the registry")
    for e in errors:
        print("REGISTRY ERROR:", e)
    print(f"check_registry: {len(registered)} registered, {len(errors)} error(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
