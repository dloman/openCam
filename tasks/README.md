# Task cards

Wave-1 packages can run in parallel after the spine (build-plan/13). Each card lists the paths it owns; two sessions never own the same path. Before writing new code, every package checks `docs/reuse-map.md` for open source code to start from.

| ID | Package | Lane | Review | Status |
| --- | --- | --- | --- | --- |
| [S1F](S1F.md) | Finish Bazel setup | infra | light | done |
| [G1](G1.md) | Clipper2 adapter for Region2DOps | geometry | light | done |
| [G2](G2.md) | OCCT Bazel build | geometry | light | done |
| [G3](G3.md) | OCCT GeometryKernel adapter | geometry | light | done (pending CI) |
| [G4](G4.md) | Arc and helix fitting | geometry | automatic | done (pending CI) |
| [P1](P1.md) | Heights and containment | toolpath | safety-critical | done (pending review) |
| [P2](P2.md) | Linking v1 | toolpath | safety-critical | open |
| [O1](O1.md) | CLData codec | output | automatic | done |
| [O2](O2.md) | Post runtime | output | safety-critical | done (pending CI and review) |
| [O3](O3.md) | Haas (or Fanuc) post | output | safety-critical | done (pending machinist review) |
| [V1](V1.md) | G-code interpreter (Haas/Fanuc subset) | verification | light | done (M1 subset) |
| [LIC1](LIC1.md) | License text and compliance setup | infra | light | done |
| [R1](R1.md) | Vendor libadaptive behind Adaptive2D | toolpath | light | open |
| [V2](V2.md) | Height-map stock | verification | light | done except materialAtZ |
| [V3](V3.md) | Verification checks on posted code | verification | safety-critical | in progress |
| [V4](V4.md) | Machine kinematic simulation of posted code (R3) | verification | safety-critical | milestone 1 done (3-axis Haas, engine only; not yet in the web app); milestone 2 open |
| [V5](V5.md) | Interpreter: rotary axes, tilted plane, TCP (R3) | verification | safety-critical | open |
| [V6](V6.md) | Haas dialect interpreter for any program (hsim) | verification | safety-critical | in progress (subprograms, cutter comp done) |
| [V7](V7.md) | Shop setup: machine, offsets, tools, fixtures (hsim) | verification | safety-critical | done except real shop data (placeholders, H5) |
| [V8](V8.md) | Cycle time with acceleration (hsim) | verification | light | open |
| [V9](V9.md) | hsim qualification and release gate | verification | safety-critical | in progress (9/20 in the runner; V4's own test finds its 9 targets) |
| [A4](A4.md) | hsim web app and WebAssembly engine build | app | light / safety-critical | in progress (wasm build, playback, issues done) |
| [A1](A1.md) | Project file and CLI skeleton | app | light | open |
| [A2](A2.md) | Tool library and speeds/feeds | app | automatic | done (pending CI) |
| [A3](A3.md) | Viewer prototype and viewport spike | app | automatic | open |
| [I1](I1.md) | Dependency registry tooling | infra | automatic | open |
| [I2](I2.md) | FreeCAD oracle harness | infra | light | open |
| [B1](B1.md) | Benchmark part library | quality | light | done (pending CI and review) |
| [X1](X1.md) | Exchange bundle import and face remapping | app | safety-critical | done (zip pending) |
| [X2](X2.md) | SolidCraft "Send to openCam" plugin | app | light | open (after X1) |
| [X3](X3.md) | FreeCAD "Send to openCam" add-on | app | light | open (after X1) |

## Priority 1: Haas simulator (hsim)

The shop's Haas has no graphics mode, so a robust simulator comes first
([decision 0009](../docs/decisions/0009-haas-web-simulator.md)): browser app, any program, real
offsets and fixtures, accelerated playback through the kinematic chain, non-flute, fixture, and
machine contact, travel, offset sanity, cycle time. Fail closed: "cannot verify" rather than a
silent pass.

Order:
1. Founder: accept RFC 0007 and 0008; send control details, settings pages, machine measurements,
   and 30+ shop programs (H5 below). V9 starts writing fault cases at once.
2. In parallel: V6 (interpreter), V7 (setup), S1F + A4 (Bazel, WebAssembly, app on today's V1-V3),
   V4 milestone 1 (machine model and contact, with the RFC 0008 adapter).
3. Then V8 (cycle time) and the V3 axis-limit and gouge items.
4. V9 release gate; until it passes, hsim is an extra check, not the first one.

## Human tasks (founder)

- **H5 hsim inputs:** Haas model and control generation/software version; photos of the settings
  pages; whether it has a 4th axis; X/Y/Z travel and the tool-change position; measurements of the
  table, spindle nose, head, and enclosure; typical vises and clamps; 30+ programs that ran fine
  (with their offsets if recorded); stopwatch times for five of them.
  Received 2026-12-21: settings pages (classic control, set to inch, no 4th/5th axis), recorded in
  `docs/hsim/shop-haas-settings.md`. Still needed: model, software version, parameter pages
  (travels, rates), offset pages for one job, measurements, programs, times.

- **H1 Benchmark parts:** choose 5 parts you can cut on your Haas/Fanuc machine; record stock, fixturing, and expected features in `benchmarks/`.
- **H2 People and machine:** line up a part-time CNC programmer (reviews O3 goldens, P1/P2, first article) and a lawyer (AGPL choice and compatibility list, LIC1 checklist); prepare work offsets, fixtures, and test stock.
- **H3 Decide post language:** decided: Python run sandboxed in Wasmtime, porting FreeCAD's posts ([decision 0004](../docs/decisions/0004-python-posts.md)).
- **H4 CAD integration:** decided: standalone app fed by thin "Send to openCam" plugins for every CAD, through one exchange bundle ([decision 0006](../docs/decisions/0006-cad-integration.md)). Plugins are Apache-2.0 (accepted). Open: plugin order.

## Suggested first batch (3 to 5 sessions)

S1F (Bazel), LIC1 (license setup), G1 (Clipper2), A2 (tools), G2 (OCCT build). O1, V1, and V2 are already done: independent, mostly light or automatic review, and they unblock wave 2 fastest. Start G2 (OCCT build) as soon as S1F is green because it is the slowest.
