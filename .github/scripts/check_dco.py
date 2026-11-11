#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""DCO check (task LIC1, CONTRIBUTING.md): every non-merge commit in a range must carry a
"Signed-off-by: Name <email>" trailer whose email matches the commit author's email
(case-insensitive).

Usage: python3 .github/scripts/check_dco.py <base>..<head>
       python3 .github/scripts/check_dco.py <sha>        # check a single commit
Exit status 1 lists the offending commits. Commits before the DCO policy are not checked
because CI only passes ranges of new commits."""
import re
import subprocess
import sys

SIGNOFF_RE = re.compile(r"^Signed-off-by:\s*.+<([^>]+)>\s*$", re.M)


def git(*args):
  return subprocess.run(["git", *args], check=True, capture_output=True, text=True).stdout


def main(argv):
  if len(argv) != 1:
    print(__doc__)
    return 2
  spec = argv[0]
  revs = (git("rev-list", "--no-merges", spec) if ".." in spec
          else git("rev-list", "--no-merges", "-n", "1", spec)).split()
  bad = []
  for sha in revs:
    author = git("log", "-1", "--format=%ae", sha).strip().lower()
    body = git("log", "-1", "--format=%B", sha)
    emails = {e.strip().lower() for e in SIGNOFF_RE.findall(body)}
    if author not in emails:
      subject = git("log", "-1", "--format=%s", sha).strip()
      reason = "no Signed-off-by" if not emails else f"no Signed-off-by for author <{author}>"
      bad.append(f"{sha[:12]} {subject} ({reason})")
  for b in bad:
    print("DCO FAIL:", b)
  print(f"check_dco: {len(revs)} commit(s) checked, {len(bad)} without a valid sign-off")
  if bad:
    print("Fix with: git rebase --signoff <base>  (see CONTRIBUTING.md)")
  return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
