# Reviewing PR #20 (hsim): where to start

PR #20 is large (about 290 files, 42k added lines), but most of it is tests, fixtures, docs and
generated licence texts. This guide puts the files in the order they need a human, with what each
one guarantees and which tests pin it. CLAUDE.md asks for line-by-line review of code that
affects posted G-code, heights, linking or simulation checks: that is tier 1 below, about 10k lines of code.

The one property to check everywhere: **hsim never says "verified" when the program could crash,
and never uses a placeholder or "unset" value as if it were measured.** Any doubt is "cannot
verify" (fail closed). A false "issues found" is an annoyance; a false "verified" is the bug.

Read the contract first: [docs/decisions/0009-haas-web-simulator.md](../decisions/0009-haas-web-simulator.md),
then [docs/formats/hsim-setup.md](../formats/hsim-setup.md) and the header of
`engine/sim/machine/machine_sim.h`.
Rotary axes and 5-axis machines (the InfiMaker K1) are not simulated yet; the plan is
[docs/decisions/0010-five-axis-hsim.md](../decisions/0010-five-axis-hsim.md) (proposed).
The interpreter's G/M-code vocabulary is a hardcoded Haas dialect today. The list of every
such assumption is [haas-hardcoding-inventory.md](haas-hardcoding-inventory.md), and the plan to
move it into data files is [docs/decisions/0011-controller-profiles.md](../decisions/0011-controller-profiles.md)
(accepted 2026-12-23). Its first two steps are in: the profile format
([docs/formats/hsim-controller.md](../formats/hsim-controller.md), `engine/sim/controller/`,
`controllers/`; not wired into the simulator yet) and the parity gate below.

## Tier 1: line by line (safety-critical)

Suggested sittings of about 1,500 lines each, in this order.

| # | File | Lines | What it guarantees | Pinned by |
|---|---|---|---|---|
| 1 | `engine/ports/collision_world.h` | 79 | The port contract: distance is a lower bound within the query clearance, contact means touching or inside. Frozen interface (RFC 0008). | `engine/conformance/collision_world_conformance.cc` (run by the FCL adapter and the fake) |
| 2 | `engine/adapters/fcl/fcl_collision_world.cc` | 935 | FCL behind the port: meshes and solids of revolution, poses, groups, the `fastPaths` option. Must never report "far" for touching bodies. | `fcl_collision_world_test.cc`, the conformance suite, the wasm test |
| 3 | `engine/sim/machine/tool_bodies.cc` | 158 | Tool assembly as flutes / shank / holder solids that **contain** the real shapes (ball corners circumscribed). Non-flute contact is decided on these. | `machine_sim_fcl_test.cc`, `machine_boring_test.cc` |
| 4 | `engine/sim/machine/kinematics.cc` | 158 | Joint values to link poses for the machine file's chain (RFC 0007). | `kinematics_test.cc` |
| 5 | `engine/sim/machine/heightmap_mesh.cc` | 372 | Stock height map exported as a closed mesh that contains the material. | `heightmap_mesh_test.cc` |
| 6 | `engine/sim/machine/height_bound.{h,cc}` | 115 | Level-1 "far away" test: an upper bound on stock height over a rectangle. Exact checks are skipped on its strength. | `height_bound_test.cc`, `machine_fast_path_test.cc` (fast vs reference path byte-identical) |
| 7 | `engine/sim/machine/machine_sim.cc` + `.h` | 3,250 | V4 itself: replay on the kinematic chain, swept contact checks, non-flute contact, rapids and positioning feeds into stock, travel, tool changer at M06, stock tracking, status. Read `provablyFar`, `checkToolChanger`, the issue/status code and every `cannot(...)` call with care. | `machine_sim_fake_test.cc`, `machine_sim_fcl_test.cc`, `machine_sim_state_test.cc`, `machine_tool_changer_test.cc`, `machine_fast_path*_test.cc`, `tests/fault_injection/machine` |
| 8 | `engine/sim/machine/tool_changer.{h,cc}`, `line_words.cc` | ~250 | Carousel envelope mesh; the axis words a block names (an axis not named does not move). | `machine_tool_changer_test.cc` |
| 8a | `engine/sim/machine/rotary_replay.{h,cc}` | ~1,070 | V13: contact checks and stock on rotary machines. Every motion with the posed bodies (proven sampled sweep while a joint turns), the dexel stock in the part frame cut by the posed tool and only ever under-removed (THE RULE in the header), eroded tool against the stock mesh, own-cut re-check, vertical separation for unknown starts. | `machine_rotary_replay_test.cc` |
| 8b | `engine/sim/machine/rotary_motion.{h,cc}` (`planJointPaths`), the rotary parts of `machine_sim.cc` (`prepareRotary`, `resolveRotary`, `rotaryMotion`, `rotaryLimits`, `rotaryToolChangeLeg`) and `line_words.cc` (rotary addresses) | ~700 | The rotary options must equal the interpreter's; a rotary start that is not known, or an interpreter value that disagrees with the followed joints, is "cannot verify"; joint paths from the control options only. | `machine_rotary_replay_test.cc`, `machine_rotary_test.cc` |
| 9 | `engine/sim/interp/gcode_interpreter.cc` + `.h` | 2,120 | The Haas dialect: what path the control actually runs (modes, offsets, G28/G53/G43, arcs, canned cycles, G12/G13, subprograms, block delete). Anything unsupported or set "unset" in the machine file must refuse ("cannot verify"), never guess. | `gcode_interpreter_test.cc`, `haas_dialect_test.cc`, `tests/hsim/fusion_post_test.cc` |
| 9a | `controllers/haas_classic.controller.json`, `engine/sim/controller/dialect.cc` (`compile`), `engine/sim/interp/haas_profile.{h,cc}`, `engine/sim/setup/v3_dialect.{h,cc}` | ~600 | RFC 0011: the Haas codes, behaviours and settings as data; each machine file's setting values compiled into the dialect the interpreter runs (no defaults: a missing or "unset" setting refuses what needs it). A /3 file's `controller_profile` must map one for one onto the profile's settings. | `dialect_dispatch_test.cc`, `haas_profile_coverage_test.cc`, `prerun_check_test.cc` (V3Dialect), `tests/hsim/parity` |
| 10 | `engine/sim/interp/cutter_comp.cc` | 348 | G41/G42 offset path and interference. | `haas_dialect_test.cc` (comp cases), fault F11 |
| 11 | `engine/sim/setup/hsim_setup.cc` + `.h` | 1,420 | Machine and job file readers: every length scaled once for inch files, unknown keys refused, placeholders recorded and matched by path. | `hsim_setup_test.cc` |
| 12 | `engine/sim/setup/prerun_check.cc` | 566 | Pre-run checks: H against gauge length (Haimer reference scheme), D, spindle speed, reference tool in the spindle, which block-delete runs to make. | `prerun_check_test.cc` |
| 13 | `app/core_api/web/hsim_api.cc` (status parts) | ~400 of 1,155 | The pipeline the browser calls: stage order, worst-of status over stages and both block-delete runs, "Cancelled: not verified". | `hsim_api_test.cc`, `tools/wasm/hsim_wasm_test.js` |

## Tier 2: read the tests, skim the code

The code here does not decide "verified"; check that the tests say what the docs say.

- `engine/sim/setup/hsim_setup_writer.cc`, `json_text.cc`: writer and round trip.
- `engine/sim/cycle_time/*`: cycle-time estimate (no safety role; `docs/hsim/cycle-time.md`).
- `app/core_api/web/hsim_scene.cc`, `hsim_cycle_time.cc`, rest of `hsim_api.cc`: display data and JSON. `hsim_scene.h` states it is display only.
- `engine/stock/heightmap/heightmap_stock.cc` (small change: release and snapshot).
- `engine/types/machine.{h,cc}`, `engine/ports/collision_world.h`: interface additions under RFCs 0007 and 0008 (accepted).
- `engine/ops/common/heights/*`: ported FreeCAD height rules (LGPL-2.1-or-later notice kept).
- `tests/hsim/fault_set.cc` and `manifest.json`: the V9 runner. 37 faults must all be found and 16 clean programs must all verify; check the runner cannot pass by skipping a case.

## Parity gate for the controller-profile migration (RFC 0011)

`tests/hsim/parity` holds golden files of what hsim says today (every hsim case through the whole
pipeline, the generated large program, hsim_run JSON for the fixtures, the interpreter alone; what
each file holds is in `tests/hsim/parity/parity_dump.h`). Every migration step (cards C3-C7) must
keep `//tests/hsim/parity:parity_test` passing byte for byte. Card C8 (message wording) may change
message text only: `//tests/hsim/parity:parity_ignore_messages_test` masks the `msg"..."` tokens and
must still pass; then `bazel run //tests/hsim/parity:parity_update` rewrites the golden files and
the diff (messages only) goes to founder review. A golden change in any other step is a regression
unless the founder accepts it. The golden files are a record of current behaviour, not proof that
any program is safe.

## Tier 3: skim

- `app/web/*.js`, `index.html`, `style.css`: the browser app. Verdict text comes from the API.
- `fixtures/**`, `tests/hsim/faults`, `tests/hsim/clean`: hand-written programs and setups. **Not proof that any program is safe on the machine.**
- `docs/**`, `tasks/**`.
- `third_party/**`, `app/web/licenses/*`, `NOTICE`: build files and licence texts (registry in `tools/deps_registry/registry.yaml`).

## How to run it

```
T=$(for d in app benchmarks engine fixtures post tests third_party tools controllers; do [ -d $d ] && echo "//$d/..."; done); bazel test $T
bazel test --config=wasm //engine/adapters/fcl:fcl_collision_world_wasm_test //engine/sim/machine:machine_wasm_test //tools/wasm:hsim_wasm_test
python3 tools/checks/check_boundaries.py && python3 tools/checks/check_registry.py && python3 tools/checks/check_license_headers.py
```

What the stock model can and cannot see between its sample points (thin walls, contacts shallower
than a cell diagonal, the arc-chord fix), with numbers and the known-limit tests:
[stock-resolution.md](stock-resolution.md).

How hsim does on real-size programs (10k-300k lines: times, memory, known limits) and the size
regression `//tests/hsim:large_program_test`: [performance.md](performance.md).

Bugs found in review: open them against the file and line, or note them in the PR. Fixes to tier 1
code should each come with a test that fails before the fix.
