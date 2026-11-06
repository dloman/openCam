# Task cards

Wave-1 packages can run in parallel after the spine (build-plan/13). Each card lists the paths it owns; two sessions never own the same path.

| ID | Package | Lane | Review |
| --- | --- | --- | --- |
| [S1F](S1F.md) | Finish Bazel setup | infra | light |
| [G1](G1.md) | Clipper2 adapter for Region2DOps | geometry | light |
| [G2](G2.md) | OCCT Bazel build | geometry | light |
| [G3](G3.md) | OCCT GeometryKernel adapter | geometry | light |
| [G4](G4.md) | Arc and helix fitting | geometry | automatic |
| [P1](P1.md) | Heights and containment | toolpath | safety-critical |
| [P2](P2.md) | Linking v1 | toolpath | safety-critical |
| [O1](O1.md) | CLData codec | output | automatic |
| [O2](O2.md) | Post runtime | output | safety-critical |
| [O3](O3.md) | Haas (or Fanuc) post | output | safety-critical |
| [V1](V1.md) | G-code interpreter (Haas/Fanuc subset) | verification | light |
| [V2](V2.md) | Height-map stock | verification | light |
| [A1](A1.md) | Project file and CLI skeleton | app | light |
| [A2](A2.md) | Tool library and speeds/feeds | app | automatic |
| [A3](A3.md) | Viewer prototype and viewport spike | app | automatic |
| [I1](I1.md) | Dependency registry tooling | infra | automatic |
| [I2](I2.md) | FreeCAD oracle harness | infra | light |

## Human tasks (founder)

- **H1 Benchmark parts:** choose 5 parts you can cut on your Haas/Fanuc machine; record stock, fixturing, and expected features in `benchmarks/`.
- **H2 People and machine:** line up a part-time CNC programmer (reviews O3 goldens, P1/P2, first article) and a lawyer (LGPL and license terms); prepare work offsets, fixtures, and test stock.

## Suggested first batch (3 to 5 sessions)

S1F (Bazel), G1 (Clipper2), O1 (CLData codec), V1 (interpreter), A2 (tools): independent, mostly light or automatic review, and they unblock wave 2 fastest. Start G2 (OCCT build) as soon as S1F is green because it is the slowest.
