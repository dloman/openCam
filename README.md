# cam

Open source CAM engine, licensed AGPL-3.0-or-later. Start with `CLAUDE.md`; contributors read
`CONTRIBUTING.md` (DCO sign-off). Reuse plan: `docs/reuse-map.md`.

Status: **spine (S1 to S4) in place, plus O1 (CLData codec), V1 (G-code interpreter), V2 (height-map stock), and the start of V3 (posted-program checks)**. Spine: Bazel skeleton, vocabulary types, all port headers with
contracts, fakes, fixtures, conformance suites, boundary checks. Wave-1 packages can start in
parallel; see `tasks/`.

| Path | Contents |
| --- | --- |
| `engine/types/` | Vocabulary types (the only types allowed in port signatures) |
| `engine/ports/` | Interfaces: GeometryKernel, Region2DOps, CLData, StockModel, PostRuntime, Operation, ToolLibrary |
| `engine/fakes/` | Fake implementations of every port (test-only) |
| `engine/fixtures/` | C++ fixture builders: tools, machine, toolpaths, CLData streams, meshes |
| `engine/conformance/` | Suites every port implementation must pass |
| `engine/testing/` | Thin test wrapper |
| `engine/cldata/` | CLData JSON Lines codec (O1) |
| `engine/sim/` | G-code interpreter (V1) and posted-program checks (V3) |
| `engine/stock/` | Height-map stock model (V2) |
| `app/core_api/` | Stable C interface for UI shells, plus a fake core |
| `third_party/` | Hand-written BUILD files for external libraries (filled by G1, G2) |
| `tools/checks/` | Boundary and registry checks |
| `tools/deps_registry/` | Dependency registry |
| `fixtures/` | File fixtures: G-code, meshes, tools |
| `tasks/` | Task cards for parallel work packages |
| `docs/decisions/` | Decision records and RFCs (0002: AGPL and open source reuse) |
| `docs/reuse-map.md` | Open source code each package starts from |

## Not yet verified

- `LICENSE` is a placeholder until the exact AGPL-3.0 text is added from gnu.org (task LIC1).

- The Bazel files have not been run: this spine was built in a sandbox without Bazel or network
  access. The C++ compiles and all tests pass with g++ 13 via `tools/dev/smoke_build.sh`.
  First job of task S1-finish: install bazelisk, verify versions in `MODULE.bazel` and
  `.bazelversion`, and get `bazel test //...` green on Linux and Windows.
