# Contributing

This project is licensed under AGPL-3.0-or-later. There is no contributor license agreement:
contributions stay under the contributor's copyright and are licensed to everyone under the
project license.

## Your right to contribute

By opening a pull request you confirm that you have the right to submit the work under the
project's license. No `Signed-off-by:` line is required (the DCO sign-off rule was dropped by
the founder on 2026-12-22).

## Reusing code from other projects

Reusing quality open source code is encouraged. Before adding it:

1. Confirm the license is on the approved list in `tools/deps_registry/registry.yaml` and not on
   the rejected list (for example, GPL-2.0-only is incompatible).
2. Add a registry entry (`kind: library | vendored | ported`, license, version or commit, and
   `derived_from` for ported code).
3. Keep the original copyright and license notices. Vendored code keeps its LICENSE file under
   `third_party/<lib>/`; ported files carry the original notice above ours.
4. Reach the code only through a port and adapter (`CLAUDE.md`, architecture rules).

## Before opening a pull request

Run `tools/dev/smoke_build.sh` (or `bazel test //...` once Bazel CI is live) and make sure all
checks pass.
