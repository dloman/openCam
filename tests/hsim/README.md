# hsim fault-injection and clean sets (task V9)

Test assets for **hsim**, the browser simulator for the shop's Haas mill (decision 0009), and the
runner that checks them. Every hsim card (V4, V6, V7, V8, A4) tests against these files. The
release-gate procedure that uses them is `docs/hsim/qualification.md`.

> **All G-code here is hand-written and has never been run on a machine.** The fault programs
> crash on purpose. None of these files is evidence that a program is safe to run. The cases run
> on the synthetic test machine `fixtures/hsim/machines/test_vmc.machine.json` (or one of its
> variants in `tests/hsim/machines/`) with the job files in `fixtures/hsim/jobs/` and
> `tests/hsim/jobs/` (V7 formats, `docs/formats/hsim-setup.md`); none of their numbers is a
> measurement of the shop's Haas. Expected kinds and lines are what the programs were written to
> trigger; they are test data, not verified behaviour of the real control.

## Layout

```text
tests/hsim/
  manifest.json      every fault case and clean case (format below)
  faults/f*.nc       one program per fault; comments say what is wrong and which line
  clean/c*.nc        programs that must report no issues (or, pending, must still fail closed)
  machines/*.json    variants of the synthetic test machine (same id): inch control
                     (Setting 9), Setting 52 = 0.12954 mm
  jobs/*.json        extra hsim.job/4 files: table tool setter, setter height forgotten, inch
                     job, inch job typed in mm, boring bar (three insert directions)
  fault_set.*        loader and the pipeline (V7 pre-run checks, V1/V6 interpreter with the
                     V7 simulation inputs, V4 machine simulation with the FCL CollisionWorld),
                     composed as the web app composes it (app/core_api/web/hsim_api.cc)
  hsim_json.*        small JSON reader for manifest.json only (test-only; see "Needs from other
                     packages"). Machine and job files go through the V7 readers.
  fault_set_test.cc  the runner: bazel test //tests/hsim/...
  large_program.*    generator of 1k-300k-line programs in the Fusion post's style, the size
                     regression large_program_test.cc and the manual large_program_bench.cc
                     (docs/hsim/performance.md); jobs/vise_fusion_large.job.json is their job

fixtures/hsim/       (V7, not owned here) the machine file and job files the cases name
```

## What the runner does

The pipeline is the product's: V7 pre-run check (`prerunCheck` over `scanProgramUsage`), then
`buildSimulationInputs` and the V1/V6 interpreter, then V4 `simulateOnMachine` with the FCL
CollisionWorld and default `SimOptions`, in the order and with the options the web app uses.
(`runProgramOnMachine` composes the same steps but folds pre-run and interpreter issues into
`cannot_verify`; the runner keeps their kinds so cases can pin them.
`tests/fault_injection/machine` runs `runProgramOnMachine` on every case and checks that its
verdict and the lines of its blocking issues agree with the runner's.) V3 (`checkPostedProgram`)
is no longer used: V4 runs V2's height-map check itself as a second check (`heightmap_*` kinds).

- A fault case is **available** when every entry in its `needs` is linked into the runner
  (`kAvailableCards` in `fault_set.h`, today `V1`, `V4`, `V7`, and the card parts
  `V6.subprograms`, `V6.plane_words`, `V6.units`, `V6.length_comp`, `V6.comp_interference`,
  `V6.machine_home`, `V7.boring_shift`, `V7.circular_pocket_path`, `V7.offset_changes`,
  `V7.tool_change_xy`, `V4.boring_insert`, `V4.positioning_feed`, `V4.tool_changer`). An available case **must** report `expect.kind` (or its alias, below) on
  `expect.line`, with the expectation's `bodies` and `axis`, and no blocking finding on an
  earlier program line (setup issues on line 0 may precede it), or the test fails.
- Every other case is **pending** and is printed as `PENDING ... needs ...`, with what the
  pipeline reports for it. A pending case never counts as a pass; the V9 gate needs zero pending
  cases.
- A pending fault case **must** have a `today` block (the loader refuses one without), and the
  pipeline must report that issue on that line and at least one blocking finding: no fault may
  pass silently (decision 0009 rule 1).
- Every available clean program must report no blocking finding; warnings (V4 `near_miss`,
  `feed_over_limit`) are allowed and printed. A clean case with `needs` not yet linked is
  **pending**: it must report a blocking finding (fail closed) and its `today` issue. It never
  counts as a pass.
- Every case runs twice and must give identical findings (results are cached per case, so each
  case runs through V4 exactly twice).
- Loading is strict: unknown keys, unknown issue kinds or card names, a missing program, or a
  `lineText` that is not on the stated line fail the test. Removing a fault class that
  tasks/V9.md lists also fails.

When a card lands: add it to `kAvailableCards`, link its detector into `runToday()`, and the
pending cases that need it become available and must pass (pending clean cases must then report
no issues). A part of a card that lands early
(`V6.subprograms`) is listed in `kKnownCardParts` and named in `needs` instead of the card; a case
moves to the part only when the part alone detects it on the expected line.

## Fusion 360 post programs (`fusion_post_test.cc`)

Not part of the V9 manifest (except F36, a Fusion-style program in `faults/` on the Fusion test
machine and job). Hand-written
programs in the style of the shop's Fusion 360 post (`fixtures/hsim/fusion/`,
`docs/hsim/fusion-sbhx-post.md`) run through `runToday` on
`fixtures/hsim/fusion/test_vmc_inch_g53.machine.json` with `vise_fusion.job.json`: three clean
programs verify with block delete on and off (twice, identical findings) and with block delete
`"either"` (both positions in one `runToday`, every finding tagged with its position: a `/` plunge
into the stock is found with the switch off only, a needed retract behind `/` with it on only, a
program without `/` lines runs once as "both"), the tool check at the
start runs only with block delete off, a fault program is found on its line, six programs with
codes hsim does not model are refused on their line, and on `machines/test_vmc_inch.machine.json`
(no `g53_ignores_length_offset`) the first G53 retract with G43 active is `cannot_verify`.

## Manifest format (`hsim.faults/1`)

```jsonc
{
  "schema": "hsim.faults/1",
  "machine": "fixtures/hsim/machines/test_vmc.machine.json",   // workspace path, every case
  "faults": [{
    "id": "F07",                         // unique
    "fault": "z_overtravel_wrong_h",     // fault class (V9 list)
    "title": "Z over-travel from a wrong H",
    "program": "faults/f07_z_overtravel_wrong_h.nc",   // relative to tests/hsim
    "job": "fixtures/hsim/jobs/vise_basic.job.json",   // workspace path, hsim.job/2
    "machine": "tests/hsim/machines/...",              // optional, replaces the manifest's machine
    "overrides": {"lengthOffsets": {"1": 950.0}},      // optional, edits the parsed job: may only
                                                        // change values the job already defines
    "expect": {"kind": "axis_overtravel", "line": 12, "lineText": "G43 H01 Z25.",
               "axis": "Z"},             // must match the finding's axis; "bodies": [...] for
                                         // contacts must all be among the finding's bodies
                                         // ("tool" = any tool part); "messageContains" pins
                                         // a message
    "detectedBy": "V4",                  // card whose detector reports `expect`
    "needs": ["V4", "V7"],               // all cards (or card parts) required, including
                                         // detectedBy or a part of it
    "today": {"kind": "...", "line": 0}, // required for pending faults (see above); line 0
                                         // means a setup issue (no lineText then)
    "notes": "..."
  }],
  "clean": [{"id": "C01", "title": "...", "program": "clean/c01_outside_contour.nc",
             "job": "fixtures/hsim/jobs/vise_basic.job.json",
             "machine": "...",              // optional, as for faults
             "needs": ["V4"],               // optional: pending until these are available
             "today": {"kind": "cannot_verify", "line": 16},  // optional, pending only
             "notes": "..."}]               // required when pending: why it cannot verify today
}
```

`line` is the 1-based line of the program file, counting the `%` line and comment lines.

The loader splits the clean array: `Manifest::clean` holds the cases verifiable today on the
manifest's machine (what `tests/fault_injection/machine` runs with `loadSetup(m.machine, ...)`),
`Manifest::cleanOther` those with their own `machine` or pending `needs` (C07, C09, C11);
`allClean()` gives both in manifest order. Both tests here iterate `allClean()` with
`loadSetupForCase` and honour `available()`.

Overrides: `workOffsets` (`{"G54": [x, y, z]}`) replaces a work offset of the job;
`lengthOffsets` / `diameterOffsets` (`{"1": 950.0}`) replace the geometry value of an H / D
register (wear is kept).

### Issue kinds

The pipeline reports:

| kind | meaning |
|---|---|
| `comp_interference` | the interpreter stopped at the control's cutter comp interference alarm (V6, `kCutterCompInterference`: inside arc not larger than the comp radius, offset path reversing, no inside corner) |
| `program_error` | the interpreter stopped at the line: a control alarm, a syntax error, an unsupported code or word, an unused word, arc geometry, cutter comp, subprogram flow, runaway (RefusalKind, see below) |
| `subprogram_not_found` | the interpreter stopped at an M98 whose program the job does not supply (V6, `kSubprogramNotFound`) |
| `arc_plane_words` | the interpreter stopped at an arc with a centre word along the plane normal (V6, `kArcPlaneWords`) |
| `units_mismatch` | the interpreter stopped at G20 on an mm control or G21 on an inch control (V6, `kUnitsMismatch`) |
| `missing_length_offset` | G43 without an H word, refused by the interpreter (F09), or an H register not set (V7 pre-run) |
| `cannot_verify` | the interpreter refused a block it cannot check with these inputs (`kNeedsMachineSetting`, `kNotEnabled`, `kCannotVerify`, `kUnknownPosition`: G12/G13 with `circular_pocket_path` unset, a Z move after G28 with `g28_cancels_length_offset` unset, ...); V4 could not model a motion (unknown position, ...); the simulation inputs could not be built; the simulation failed or did not simulate every motion |
| `rapid_into_stock`, `shank_contact`, `holder_contact`, `spindle_contact`, `fixture_contact`, `machine_contact` | V4 contacts (`sim::machine::IssueKind`); V4 names a contact by what was hit, so the spindle nose against a vise jaw is `fixture_contact` with a `spindle_body` role |
| `tool_changer_contact` | V4: at M06 a fixture, the stock or a table body inside the umbrella tool changer's envelope (carousel, its slide, the tools hanging in it; machine-file `tool_changer`) |
| `axis_overtravel` | V4: an axis past its travel (the finding carries the axis) |
| `spindle_off_feed` | V4: a feed move with the spindle stopped |
| `tool_length_mismatch` | V7 pre-run (first line of each (H, tool) pair) and V4 (when the motion first places Z): H minus the tool length reference S (`setter_top_z` for a table tool setter) differs from the spindle tool's gauge length by more than `length_check_tolerance` |
| `heightmap_rapid_into_stock`, `heightmap_holder_contact`, `heightmap_shank_contact` | V4's second check with V2's height map (holder as V2's conservative cylinder) |
| `near_miss`, `feed_over_limit` | V4 **warnings**: not blocking; a clean case may report them |
| `unknown_tool` | a T number has no tool in the job (V7 pre-run) |
| other V7 pre-run kinds | `machine_invalid`, `machine_mismatch`, `placeholder_data`, `unsupported_profile`, `unsupported_controller`, `controller_profile`, `format_version`, `cycle_not_in_dialect`, `register_not_in_profile`, `tool_number_out_of_range`, `flute_length_missing`, `tool_geometry_missing`, `missing_diameter_offset`, `length_offset_not_tool`, `diameter_offset_not_tool`, `missing_work_offset`, `work_offset_outside_travel`, `program_scan`, `g52_at_start_unset`, `reference_tool_in_spindle` (`docs/formats/hsim-setup.md`); line 0 for setup issues |

Interpreter refusals are mapped by `RefusalKind` (`interpret(program, options, &failure)`,
`interpRefusalKind()` in `fault_set.h`), never by message text: `kToolLengthNoH` (G43 without an
H word) is `missing_length_offset` and `kCutterCompInterference` is `comp_interference`.

Kinds the finished hsim adds (provisional, for the cards that will report them):
`wrong_diameter_offset` (V7 alias today, see below).

Matching rules (`matches()` in `fault_set.cc`, each listed for review):
- Aliases (`kKindAliases`): `wrong_diameter_offset` is satisfied by V7's
  `diameter_offset_not_tool` (shop rule: D must equal the tool in the spindle).
- `spindle_contact` is satisfied by any non-warning contact finding with a `spindle_body` role
  (V4 names the contact by what was hit).
- `bodies`: each named body must be among the finding's bodies (spaces and underscores are the
  same; `tool` means any of flutes, shank, holder). `axis`: must equal the finding's axis.

Card parts (named in `needs`, listed in `fault_set.h`), all available: `V7.boring_shift`
(machine-file `g76_g77_shift`, Setting 27), `V7.offset_changes` (`coordinate_system`, Setting 33;
G10/G52/G92 applied by V4), `V7.circular_pocket_path` (machine-file `circular_pocket_path`, the
G12/G13 lead-in), `V7.tool_change_xy` (machine-file `tool_change_xy`, the M06 X/Y move),
`V6.comp_interference` (the comp gouge alarm has its own RefusalKind), `V6.machine_home` (machine
home after G28 placed in program coordinates; machine-file `g28_cancels_length_offset`),
`V4.boring_insert` (V4 models a boring bar's one-sided insert from the job's `boring_bars`,
oriented by M19 and the G76/G77 stop).

## Setups

Machine and job files are V7's (`docs/formats/hsim-setup.md`, readers in `engine/sim/setup`):
`fixtures/hsim/machines/test_vmc.machine.json` (synthetic machine, no placeholders, shop rules
H = T and D = T on; `g28_cancels_length_offset` true, `tool_change_xy` stay,
`circular_pocket_path` semicircle_lead_in, an umbrella `tool_changer`: chosen values for the test machine, not the shop's) and the jobs `vise_basic` (100 x 60 x 20 part in a vise on parallels),
`vise_tall` (100 x 60 x 50 block), `clamps_plate` (plate under two strap clamps on the table).

Owned here (`tests/hsim/`), all synthetic:

- `machines/test_vmc_inch.machine.json`: the test machine with `power_up_units: inch`, as the
  shop's control is set (Setting 9).
- `machines/test_vmc_tc_xy.machine.json`: the test machine with `tool_change_xy`
  `tool_change_position` (X/Y to machine zero at M06), so the tool changer check knows X/Y at the
  first M06. F37.
- `jobs/vise_post.job.json`: `vise_basic` with a tall post (up to Z300) beside the vise, under the
  carousel's slide path at machine X0 Y0. F37.
- `machines/test_vmc_setting52.machine.json`: the test machine with `g83_retract_above_r`
  0.12954 mm (the shop's Setting 52).
- `jobs/vise_setter.job.json`: `vise_basic` measured the shop's way, with a table tool setter
  (`setter_top_z` -300, H1 -205, H2 -210, G54 Z -100 referred to the setter top).
- `jobs/vise_setter_s_forgotten.job.json`: the same with `setter_top_z` left at 0.
- `jobs/vise_inch.job.json`: a 4 x 2.5 x 0.75 in part, every value entered in inch.
- `jobs/vise_inch_entered_as_mm.job.json`: marked inch, numbers copied from the mm job.
- `jobs/vise_boring.job.json`: `vise_basic` with T1 a boring bar (`boring_bars`: 6 mm bar,
  insert reaching 5 mm, 3 x 3 mm), the oriented insert pointing +X (0 deg), opposite the test
  machine's Setting 27 shift (`x_minus`). C10, F28.
- `jobs/vise_boring_reversed.job.json`: the same bar pointing -X (180 deg), the way Setting 27
  shifts (a bar clamped half a turn off). F35.
- `jobs/vise_boring_unset.job.json`: the same bar with `insert_direction_deg` `"unset"` (the
  shop's state until the machinist reads the direction off the machine); not in the manifest,
  for trying C10 by hand: it reports `cannot_verify` on line 12.

Variants keep the machine id `test-vmc-synthetic` so every job can name it.

Machine position, Haas convention (to be confirmed against the shop's control):
`machine X = work.x + X`, `machine Y = work.y + Y`, and with G43 active the gauge line sits at
`machine Z = work.z + H + Z`. With a table tool setter (H = S + L) part zero is at machine Z
`work.z + S`. The tool tip is at program `Z`.

## Status (2026-12-22: runner on the V4 pipeline since 2026-12-21; boring bar insert; pending cases closed)

| id | fault | needs | result |
|---|---|---|---|
| F01 | rapid into stock | V4 + V7 | detected, line 15 (was V3) |
| F02 | rapid through a vise jaw | V4 + V7 | **detected**, line 15 (`fixture_contact` flutes / fixed jaw) |
| F03 | rapid through a clamp | V4 + V7 | **detected**, line 14 (flutes / left clamp) |
| F04 | holder into a deep pocket wall | V4 + V7 | detected, line 31 (holder profile; was V3) |
| F05 | shank rubbing above the flutes | V4 + V7 | **detected**, line 16 (`shank_contact`) |
| F06 | spindle nose into the vise | V4 + V7 | **detected**, line 15 (spindle_nose / fixed jaw) |
| F07 | Z over-travel from a wrong H | V4 + V7 | **detected**, line 12 (`axis_overtravel` Z; V7 pre-run on the same line) |
| F08 | X over-travel from a wrong G54 | V4 + V7 | **detected**, line 11 (`axis_overtravel` X) |
| F09 | G43 without H | V6.length_comp | detected, line 13 (`missing_length_offset`) |
| F10 | wrong D on cutter comp | V7 | detected, line 16 (`diameter_offset_not_tool`, shop rule D = T) |
| F11 | comp gouge on a small inside corner | V6.comp_interference + V7 | **detected**, line 18 (`comp_interference`: the R3 inside arc is not larger than the 5 mm comp radius) |
| F12 | spindle off while feeding | V4 | **detected**, line 15 (`spindle_off_feed`) |
| F13 | feed missing | V1 | detected, line 14 |
| F14 | G91 left on | V4 + V6.machine_home + V7 + V7.tool_change_xy | **detected**, line 23 (`axis_overtravel` Z: from machine home, G91 Z5. plus H02 = +95); with the keys unset (shop file) `cannot_verify` on line 21 |
| F15 | arc in the wrong plane (end point alarm) | V6.plane_words | detected, line 17 |
| F16 | arc in the wrong plane (valid in G18) | V6.plane_words | detected, line 18 |
| F17 | inch program on a metric setup | V6.units + V7 | detected, line 9 |
| F18 | peck depth past the hole bottom | V4 + V7 | **detected**, line 14 (flutes / vise base) |
| F19 | subprogram not found | V6.subprograms | detected, line 14 |
| F20 | unknown code | V1 | detected, line 11 |
| F21 | wrong H with a table tool setter | V7 | detected, line 13 (`tool_length_mismatch`) |
| F22 | H register mistyped (table tool setter) | V7 | detected, line 13 (`tool_length_mismatch`; V4 also shows the rapid into stock on line 14) |
| F23 | tool setter height forgotten | V7 | detected, line 13 (`tool_length_mismatch`, and V4 contacts) |
| F24 | G21 on an inch control | V6.units + V7 | detected, line 9 (`units_mismatch`) |
| F25 | inch job file with mm numbers | V7 | detected, line 12 (`work_offset_outside_travel`; V4 over-travel too) |
| F26 | G70 bolt-hole circle into a clamp | V4 + V7 | **detected**, line 15 (flutes / left clamp) |
| F27 | G13 circular pocket into a vise jaw | V4 + V7.circular_pocket_path | **detected**, line 14 (`fixture_contact` flutes / fixed jaw); `circular_pocket_path` unset (shop file): `cannot_verify` on line 14 |
| F28 | G76 shift into the bore wall | V4 + V7.boring_shift + V4.boring_insert | **detected**, line 14 (`rapid_into_stock`, boring bar / stock): the 5 mm shift puts the bar into the wall, while C10's 0.5 mm shift with the same bar verifies |
| F29 | G83 R below the top (Setting 52) | V4 + V7 | detected, line 15 (was V3) |
| F30 | feed after M06 without M03 | V4 | **detected**, line 25 (`spindle_off_feed`) |
| F31 | G53 Z retract typed too low | V4 | **detected**, line 19 (`rapid_into_stock`) |
| F32 | G10 writes a wrong G54 Z | V4 + V7.offset_changes | **detected**, line 15 |
| F33 | G52 local shift left in Z | V4 + V7.offset_changes | **detected**, line 15 |
| F34 | G92 shifts Z | V4 + V7.offset_changes | **detected**, line 15 |
| F35 | G76 with the insert pointing the way it shifts | V4 + V7.boring_shift + V4.boring_insert | **detected**, line 14 (`rapid_into_stock`, insert / stock) |
| F36 | Fusion `G1 F300.` positioning link through the stock | V4 + V7 + V4.positioning_feed | **detected**, line 32 (`rapid_into_stock`, flutes / stock, "positioning feed"; V2 `heightmap_rapid_into_stock` on the same line). Inch Fusion test machine (`fixtures/hsim/fusion`, `positioning_feed` 7620 mm/min); with the key unset the link is a cut and the program verifies |

| F37 | tool changer carousel into a tall post | V4 + V7 + V4.tool_changer | **detected**, line 12 (`tool_changer_contact`, tool changer / post) on `machines/test_vmc_tc_xy.machine.json` with `jobs/vise_post.job.json` |

37 of 37 detected on their line; none pending. No fault passes silently. With the three new
machine-file keys "unset", as in the shop's machine file, F14, F27 and C09 stay `cannot_verify`
on their lines (`HsimFaultSet.UnsetMachineKeysFailClosed`).

Clean set: C01-C16 (16 programs) verify with no issue (no warnings either); none pending. C09
(G13) verifies since 2026-12-22 with the test machine's `circular_pocket_path`. C10 (G76 fine bore) verifies
since V4 models the boring bar's one-sided insert (2026-12-22); it was a false
`rapid_into_stock` on line 12 while V4 modelled the bar as a full round cutter.

## Needs from other packages

- `engine/tools:json_doc` is visible only to `engine/tools`, `app/cad_import` and
  `engine/sim/setup`; `hsim_json.*` is a small duplicate kept only for `manifest.json`. Adding
  `//tests/hsim:__pkg__` to its visibility (engine/tools owner) would remove it.
- V4 (`engine/sim/machine`): done 2026-12-22, a boring bar's one-sided insert (C10, F28, F35),
  and the machine file's `shop_rules.positioning_feed` (F36). A
  way to keep the pre-run and interpreter kinds in `runProgramOnMachine` (e.g. a stage/kind field
  on `Issue`, or the RefusalKind) would let the runner call it directly instead of composing the
  same steps.
- Machinist: which way the insert of each boring bar points when the spindle is oriented (M19,
  G76/G77), as `insert_direction_deg`; until then the shop's jobs say `"unset"` and every G76/G77
  shift is `cannot_verify`.
- V6 (`engine/sim/interp`): done 3cbfdc1: `kToolLengthNoH` (F09) and `kCutterCompInterference`;
  done 2026-12-22: the inside arc smaller than the comp radius is `kCutterCompInterference` (F11),
  and machine home after G28 is placed in program coordinates (F14).
- Machinist: `g28_cancels_length_offset`, `tool_change_xy`, `circular_pocket_path` for the shop's
  control (questions 4-6 in `docs/hsim/shop-haas-settings.md`).
- V7 (`engine/sim/setup`): done 2026-12-22: machine-file keys `circular_pocket_path` (F27, C09),
  `tool_change_xy` (F14) and `g28_cancels_length_offset` (F14); `dwell_p_without_decimal` is
  passed to the Haas profile setting `dwell_p_without_decimal`. A `table_setter` reference with `setter_top_z`
  exactly 0 is almost surely forgotten (F23): a dedicated message would help the operator.
- `tools/dev/smoke_build.sh` does not build this test yet (not owned here). It needs
  `tests/hsim/{fault_set,hsim_json,fault_set_test}.cc` with the interp, setup, machine, FCL
  adapter and heightmap sources, run from the workspace root so `readDataFile` finds the files.
- `fixtures/hsim/jobs/*.job.json` descriptions still name the retired `tests/hsim/setups/*.json`
  files.
