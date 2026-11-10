#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Generate the top-level NOTICE file from tools/deps_registry/registry.yaml (task LIC1).

NOTICE lists every registered third-party dependency (linked, vendored, or ported), its
license, version or commit, and for ported code the upstream it was derived from. Any
LICENSE*/NOTICE*/COPYING* files found under third_party/<lib>/ are appended verbatim.

Usage (from anywhere):
  python3 tools/notice/generate_notice.py          # rewrite NOTICE
  python3 tools/notice/generate_notice.py --check  # exit 1 if NOTICE is out of date

Output is deterministic: dependencies are sorted by name, files by path, no timestamps.
The registry parser is deliberately small (no PyYAML dependency); it understands the flat
"- name: ..." entries under "dependencies:" used by the registry today."""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
REGISTRY = ROOT / "tools/deps_registry/registry.yaml"
NOTICE = ROOT / "NOTICE"
LICENSE_FILE_RE = re.compile(r"^(LICENSE|LICENCE|NOTICE|COPYING)", re.I)
KIND_TITLES = {
    "library": "Linked libraries",
    "vendored": "Vendored source (third_party/)",
    "ported": "Ported code (translated into this tree)",
}


def parseDependencies(text):
  """Return a list of dicts, one per entry in the registry's dependencies list."""
  m = re.search(r"^dependencies:\s*\n(.*)\Z", text, re.M | re.S)
  if not m:
    return []
  deps, cur = [], None
  for line in m.group(1).splitlines():
    stripped = line.split(" #")[0].rstrip() if not line.lstrip().startswith("#") else ""
    if not stripped.strip():
      continue
    if not line.startswith(" "):
      break  # next top-level key
    item = re.match(r"^\s*-\s+(\w+):\s*(.*)$", stripped)
    field = re.match(r"^\s+(\w+):\s*(.*)$", stripped)
    if item:
      cur = {}
      deps.append(cur)
      key, val = item.groups()
    elif field and cur is not None:
      key, val = field.groups()
    else:
      continue
    cur[key] = val.strip().strip('"').strip("'")
  return deps


def licenseFiles(dep):
  pkg = dep.get("package", "")
  m = re.match(r"^//third_party/([\w\-]+)", pkg)
  if not m:
    return []
  d = ROOT / "third_party" / m.group(1)
  if not d.is_dir():
    return []
  return sorted(p for p in d.rglob("*") if p.is_file() and LICENSE_FILE_RE.match(p.name))


def render(deps):
  out = [
      "NOTICE",
      "",
      "This project is licensed under the GNU Affero General Public License, version 3 or",
      "(at your option) any later version (AGPL-3.0-or-later); see LICENSE.",
      "Copyright (C) 2026 The cam contributors.",
      "",
      "It includes, links, or is derived from the third-party works listed below, each under",
      "its own license. This file is generated from tools/deps_registry/registry.yaml by",
      "tools/notice/generate_notice.py; do not edit it by hand.",
      "",
  ]
  if not deps:
    out += ["No third-party dependencies are registered.", ""]
  for kind in ("library", "vendored", "ported"):
    group = sorted((d for d in deps if d.get("kind") == kind), key=lambda d: d.get("name", ""))
    if not group:
      continue
    title = KIND_TITLES[kind]
    out += [title, "-" * len(title), ""]
    for d in group:
      out.append(f"* {d.get('name', '?')}")
      out.append(f"    License: {d.get('license', 'UNKNOWN')}")
      out.append(f"    Version: {d.get('version', 'unspecified')}")
      if d.get("derived_from"):
        out.append(f"    Derived from: {d['derived_from']}")
      if d.get("package"):
        out.append(f"    Package: {d['package']}")
      if d.get("shipped", "").lower() == "false":
        out.append("    Status: not yet in a released build")
      files = licenseFiles(d)
      out.append("    License files: " +
                 (", ".join(p.relative_to(ROOT).as_posix() for p in files) if files
                  else "none in this repository yet"))
      out.append("")
  unknown = sorted(d.get("name", "?") for d in deps if d.get("kind") not in KIND_TITLES)
  if unknown:
    raise SystemExit("generate_notice: dependency without a valid kind: " + ", ".join(unknown))
  texts = [(p, d) for d in sorted(deps, key=lambda d: d.get("name", "")) for p in licenseFiles(d)]
  if texts:
    out += ["Third-party license texts", "-------------------------", ""]
    for p, _ in texts:
      rel = p.relative_to(ROOT).as_posix()
      out += ["=" * 78, rel, "=" * 78, p.read_text(errors="replace").rstrip("\n"), ""]
  return "\n".join(out).rstrip("\n") + "\n"


def main(argv):
  deps = parseDependencies(REGISTRY.read_text())
  for d in deps:
    if d.get("kind") == "ported" and not d.get("derived_from"):
      print(f"generate_notice: ported dependency '{d.get('name')}' has no derived_from")
      return 1
  text = render(deps)
  if "--check" in argv:
    current = NOTICE.read_text() if NOTICE.exists() else ""
    if current != text:
      print("generate_notice: NOTICE is out of date; run python3 tools/notice/generate_notice.py")
      return 1
    print(f"generate_notice: NOTICE up to date ({len(deps)} dependencies)")
    return 0
  NOTICE.write_text(text)
  print(f"generate_notice: wrote NOTICE ({len(deps)} dependencies)")
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
