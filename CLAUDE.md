# CLAUDE.md

Instructions for Claude Code sessions working in this repository. Read this first, then the
task card you were given (`tasks/<ID>.md`) and the spec it links.

## What this is

An open source CAM engine (toolpaths and G-code for CNC milling, later turning), licensed
AGPL-3.0-or-later. The project reuses as much quality open source code as it can.
Plan documents: `cam-reference/` pack (build-plan/00 is the operative plan, 12 the dependency
policy, 13 the parallel work packages).

## Build and test

- Real build: Bazel. `bazel test //...` runs everything; `bazel test //engine/<pkg>/...` runs
  one package. Boundary checks: `python3 tools/checks/check_boundaries.py` and
  `python3 tools/checks/check_registry.py`.
- Fallback without Bazel: `tools/dev/smoke_build.sh` (g++/clang++). Keep it in sync with BUILD
  files until Bazel CI is live.
- Never mark a task done unless its tests and all checks (boundaries, registry, license headers) pass.

## Architecture rules (non-negotiable)

1. **Only our types cross interfaces.** Port headers (`engine/ports/`) and types
   (`engine/types/`) include only the C++ standard library and each other.
2. **Every third-party library sits behind a port**, reached only from its adapter in
   `engine/adapters/<lib>/` (or `app/adapters/<lib>/`). Thin wrappers are fine. Third-party
   headers never appear anywhere else. Register the library in
   `tools/deps_registry/registry.yaml` before using it.
3. **No exceptions across ports.** Return `Result<T>` / `Status` (`engine/types/result.h`).
   Adapters catch library exceptions.
4. **Units:** mm, radians, seconds, mm/min, rpm everywhere inside the engine. Convert only at
   the UI and post boundaries.
5. **Determinism:** same inputs give byte-identical outputs across runs, thread counts, and
   platforms. No unseeded randomness, no iteration over unordered containers into output, no
   wall-clock in results.
6. **Operations are pure functions** of their `OperationContext`. No global state, no I/O.
7. **Strategies never emit G-code.** Operations produce toolpaths; CLData goes to the post.
8. **Interfaces are frozen.** Changing anything in `engine/types/` or `engine/ports/` needs an
   RFC in `docs/decisions/` and updates to every fake and conformance suite in the same change.
   If your task seems to need a port change, stop and say so instead of making it.

## Licensing and reuse

- **Reuse first.** Before writing an algorithm, check `docs/reuse-map.md` and the registry for
  open source code that already does it well (FreeCAD CAM, OpenCAMLib, OpenVoronoi, Clipper2,
  OCCT, CGAL, Fabex, F-Engrave, Kiri:Moto, ...). Prefer adapting proven code over writing new.
- **License compatibility.** Only code whose license can be combined with AGPL-3.0 may enter the
  repository: see `approved_licenses` / `rejected_licenses` in the registry. GPL-2.0-only code
  is never allowed. If a license is unclear, stop and ask.
- **Three ways in, all registered:** `library` (linked, behind a port and adapter), `vendored`
  (copied source under `third_party/<lib>/` with its LICENSE file, behind a port), `ported`
  (translated into our tree). Ported files keep the original copyright and license notice above
  ours and name the upstream path and commit; the registry entry records `derived_from`.
- **Every file we own** starts with `SPDX-License-Identifier: AGPL-3.0-or-later` and the
  copyright line (`tools/checks/check_license_headers.py`).
  Exception: CAD plugins under `plugins/<cad>/` are Apache-2.0 (decision 0006); they hold no
  engine code and talk to openCam only through bundle files.
- **Upstream fixes.** When you fix a bug in reused code, note it in your summary so the fix can
  be sent upstream.

## Working in parallel

- You own only the paths listed on your task card. Do not edit other packages; if you need a
  change elsewhere, write it down in your final summary.
- Test against fakes and fixtures (`engine/fakes/`, `engine/fixtures/`, `fixtures/`), never
  against another in-progress package.
- Every implementation of a port must register and pass that port's conformance suite in
  `engine/conformance/`.

## Code style

- C++23. Google-ish style: 2-space indent, `camelCase` functions, `PascalCase` types,
  `kConstant` constants, `trailing_` members. Headers start with a comment stating purpose and
  contract.
- Tests use the thin wrapper `engine/testing/cam_test.h` (`CAM_TEST`, `CAM_EXPECT`,
  `CAM_EXPECT_NEAR`, `CAM_ASSERT`), never a framework directly.
- Prefer exact analytic test cases with stated tolerances. Add property tests and fuzz cases
  for geometry.

## Golden files and safety

- Never change a golden file (reference CLData, reference G-code) without saying why in the
  commit message; golden diffs need founder review.
- Code that affects posted G-code, heights, linking, or simulation checks is
  **safety-critical**: keep changes small and explain them clearly for line-by-line review.
- Fixture G-code under `fixtures/gcode/` is hand-written and unverified; do not treat it as
  proof that a program is safe to run.

## When finished

Summarize: what changed, tests added, anything you could not do, and any change you need from
another package or a port.
