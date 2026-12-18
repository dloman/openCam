# Task cards

Wave-1 packages can run in parallel after the spine (build-plan/13). Each card lists the paths it owns; two sessions never own the same path. Before writing new code, every package checks `docs/reuse-map.md` for open source code to start from.

| ID | Package | Lane | Review | Status |
| --- | --- | --- | --- | --- |
| [S1F](S1F.md) | Finish Bazel setup | infra | light | open |
| [G1](G1.md) | Clipper2 adapter for Region2DOps | geometry | light | open |
| [G2](G2.md) | OCCT Bazel build | geometry | light | open |
| [G3](G3.md) | OCCT GeometryKernel adapter | geometry | light | done (pending CI) |
| [G4](G4.md) | Arc and helix fitting | geometry | automatic | done (pending CI) |
| [P1](P1.md) | Heights and containment | toolpath | safety-critical | open |
| [P2](P2.md) | Linking v1 | toolpath | safety-critical | open |
| [O1](O1.md) | CLData codec | output | automatic | done |
| [O2](O2.md) | Post runtime | output | safety-critical | done (pending CI and review) |
| [O3](O3.md) | Haas (or Fanuc) post | output | safety-critical | open |
| [V1](V1.md) | G-code interpreter (Haas/Fanuc subset) | verification | light | done (M1 subset) |
| [LIC1](LIC1.md) | License text and compliance setup | infra | light | open |
| [R1](R1.md) | Vendor libadaptive behind Adaptive2D | toolpath | light | open |
| [V2](V2.md) | Height-map stock | verification | light | done except materialAtZ |
| [V3](V3.md) | Verification checks on posted code | verification | safety-critical | in progress |
| [V4](V4.md) | Machine kinematic simulation of posted code (R3) | verification | safety-critical | open (needs RFC 0007, 0008) |
| [V5](V5.md) | Interpreter: rotary axes, tilted plane, TCP (R3) | verification | safety-critical | open |
| [A1](A1.md) | Project file and CLI skeleton | app | light | open |
| [A2](A2.md) | Tool library and speeds/feeds | app | automatic | done (pending CI) |
| [A3](A3.md) | Viewer prototype and viewport spike | app | automatic | open |
| [I1](I1.md) | Dependency registry tooling | infra | automatic | open |
| [I2](I2.md) | FreeCAD oracle harness | infra | light | open |
| [X1](X1.md) | Exchange bundle import and face remapping | app | safety-critical | open |
| [X2](X2.md) | SolidCraft "Send to openCam" plugin | app | light | open (after X1) |
| [X3](X3.md) | FreeCAD "Send to openCam" add-on | app | light | open (after X1) |

## Human tasks (founder)

- **H1 Benchmark parts:** choose 5 parts you can cut on your Haas/Fanuc machine; record stock, fixturing, and expected features in `benchmarks/`.
- **H2 People and machine:** line up a part-time CNC programmer (reviews O3 goldens, P1/P2, first article) and a lawyer (AGPL choice and compatibility list, LIC1 checklist); prepare work offsets, fixtures, and test stock.
- **H3 Decide post language:** decided: Python run sandboxed in Wasmtime, porting FreeCAD's posts ([decision 0004](../docs/decisions/0004-python-posts.md)).
- **H4 CAD integration:** decided: standalone app fed by thin "Send to openCam" plugins for every CAD, through one exchange bundle ([decision 0006](../docs/decisions/0006-cad-integration.md)). Open: plugin licensing (Apache-2.0 proposed) and plugin order.

## Suggested first batch (3 to 5 sessions)

S1F (Bazel), LIC1 (license setup), G1 (Clipper2), A2 (tools), G2 (OCCT build). O1, V1, and V2 are already done: independent, mostly light or automatic review, and they unblock wave 2 fastest. Start G2 (OCCT build) as soon as S1F is green because it is the slowest.
