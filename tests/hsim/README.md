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
  jobs/*.json        extra hsim.job/2 files: table tool setter, setter height forgotten, inch
                     job, inch job typed in mm
  fault_set.*        loader and today's pipeline (V7 pre-run checks, V1/V6 interpreter with the
                     V7 simulation inputs, V3 check over the V2 height map)
  hsim_json.*        small JSON reader for manifest.json only (test-only; see "Needs from other
                     packages"). Machine and job files go through the V7 readers.
  fault_set_test.cc  the runner: bazel test //tests/hsim/...

fixtures/hsim/       (V7, not owned here) the machine file and job files the cases name
```

## What the runner does

- A fault case is **available** when every entry in its `needs` is linked into the runner
  (`kAvailableCards` in `fault_set.h`, today `V1`, `V3`, `V7`, and the card parts
  `V6.subprograms`, `V6.plane_words`, `V6.units`, `V6.length_comp`). An available case **must** report `expect.kind` (or its alias, below) on
  `expect.line`, or the test fails.
- Every case runs the V7 pre-run check (`prerunCheck` over `scanProgramUsage`) before the
  interpreter, as the web app does; its issues are findings like any other.
- Every other case is **pending** and is printed as `PENDING ... needs V4, V7`, with what today's
  pipeline reports for it. A pending case never counts as a pass; the V9 gate needs zero pending
  cases.
- If a pending case has a `today` block, today's pipeline must still report that issue on that
  line. This keeps a case that currently fails closed (stops with "cannot verify" or an error)
  from turning into a silent pass when some other package changes.
- Every available clean program must report no issues at all. A clean case with `needs` not yet
  linked is **pending**: it cannot be verified today, must report some issue (fail closed), and
  must still report its `today` issue where one is given. It never counts as a pass.
- Every case runs twice and must give identical findings.
- Loading is strict: unknown keys, unknown issue kinds or card names, a missing program, or a
  `lineText` that is not on the stated line fail the test. Removing a fault class that
  tasks/V9.md lists also fails.

When a card lands: add it to `kAvailableCards`, link its detector into `runToday()`, and the
pending cases that need it become available and must pass (pending clean cases must then report
no issues). A part of a card that lands early
(`V6.subprograms`) is listed in `kKnownCardParts` and named in `needs` instead of the card; a case
moves to the part only when the part alone detects it on the expected line.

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
               "axis": "Z"},             // also "bodies": [...] for contacts,
                                         // "messageContains" to pin a message
    "detectedBy": "V4",                  // card whose detector reports `expect`
    "needs": ["V4", "V7"],               // all cards (or card parts) required, including
                                         // detectedBy or a part of it
    "today": {"kind": "...", "line": 0}, // optional, pending cases only (see above); line 0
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
`Manifest::cleanOther` those with their own `machine` or pending `needs` (C07, C09, C10, C11,
C13-C16); `allClean()` gives both in manifest order. A consumer that honours `machine` and
`needs` should iterate `allClean()` with `loadSetupForCase`.

Overrides: `workOffsets` (`{"G54": [x, y, z]}`) replaces a work offset of the job;
`lengthOffsets` / `diameterOffsets` (`{"1": 950.0}`) replace the geometry value of an H / D
register (wear is kept).

### Issue kinds

Today's pipeline reports:

| kind | meaning |
|---|---|
| `program_error` | the interpreter stopped at the line: a control alarm, a syntax error, an unsupported code or word, an unused word, arc geometry, cutter comp, subprogram flow, runaway (RefusalKind, see below) |
| `subprogram_not_found` | the interpreter stopped at an M98 whose program the job does not supply (V6, `kSubprogramNotFound`) |
| `arc_plane_words` | the interpreter stopped at an arc with a centre word along the plane normal (V6, `kArcPlaneWords`) |
| `units_mismatch` | the interpreter stopped at G20 on an mm control or G21 on an inch control (V6, `kUnitsMismatch`) |
| `missing_length_offset` | G43 without an H word, refused by the interpreter (F09), or an H register not set (V7 pre-run) |
| `cannot_verify` | the interpreter refused a block it models but cannot check with today's inputs (`kNeedsMachineSetting`, `kNotEnabled`, `kCannotVerify`, `kUnknownPosition`: G12/G13, G76/G77, G10/G52/G92, G53, ...), the check could not model a motion (height map limits, unknown position), or the V7 simulation inputs could not be built |
| `rapid_into_stock` | a rapid removes material |
| `holder_contact` | holder touches stock (V2's conservative cylinder; V4 will use the profile) |
| `unknown_tool` | a T number has no tool in the job (V7 pre-run, and V3 per motion) |
| `tool_length_mismatch` | V7 pre-run: H minus the tool length reference S (`setter_top_z` for a table tool setter) differs from the spindle tool's gauge length by more than `length_check_tolerance`, on the first line of each (H, tool) pair |
| other V7 pre-run kinds | `machine_invalid`, `machine_mismatch`, `placeholder_data`, `unsupported_profile`, `tool_number_out_of_range`, `flute_length_missing`, `tool_geometry_missing`, `missing_diameter_offset`, `length_offset_not_tool`, `diameter_offset_not_tool`, `missing_work_offset`, `work_offset_outside_travel`, `program_scan` (`docs/formats/hsim-setup.md`); line 0 for setup issues |

Interpreter refusals are mapped by `RefusalKind` (`interpret(program, options, &failure)`,
`interpRefusalKind()` in `fault_set.h`), never by message text, with one exception until V6 adds a
kind for it: `kCannotVerify` for "G43 without an H word" is reported as `missing_length_offset`.

Kinds the finished hsim adds (provisional, for the cards that will report them):
`fixture_contact`, `shank_contact`, `spindle_contact` (V4); `axis_overtravel` (V4 with V7);
`spindle_off_feed` (V4); `wrong_diameter_offset`, `comp_interference` (V6, with V7 where offsets
are involved).

Aliases (`kKindAliases` in `fault_set.h`): a manifest kind that today's pipeline reports under
another name. Each one is listed there for review. Today: `wrong_diameter_offset` is satisfied by
V7's `diameter_offset_not_tool` (shop rule: D must equal the tool in the spindle).

Card parts not yet available (named in `needs`, listed in `fault_set.h`):
`V7.boring_shift` (a machine-file key for Setting 27, passed to `InterpOptions::boringShift`),
`V7.circular_pocket_path` (a key for the confirmed G12/G13 lead-in), `V7.offset_changes`
(Setting 33 key, G10 read by the pre-run scan, `allowOffsetChanges` once V4 applies the changes).

## Setups

Machine and job files are V7's (`docs/formats/hsim-setup.md`, readers in `engine/sim/setup`):
`fixtures/hsim/machines/test_vmc.machine.json` (synthetic machine, no placeholders, shop rules
H = T and D = T on) and the jobs `vise_basic` (100 x 60 x 20 part in a vise on parallels),
`vise_tall` (100 x 60 x 50 block), `clamps_plate` (plate under two strap clamps on the table).

Owned here (`tests/hsim/`), all synthetic:

- `machines/test_vmc_inch.machine.json`: the test machine with `power_up_units: inch`, as the
  shop's control is set (Setting 9).
- `machines/test_vmc_setting52.machine.json`: the test machine with `g83_retract_above_r`
  0.12954 mm (the shop's Setting 52).
- `jobs/vise_setter.job.json`: `vise_basic` measured the shop's way, with a table tool setter
  (`setter_top_z` -300, H1 -205, H2 -210, G54 Z -100 referred to the setter top).
- `jobs/vise_setter_s_forgotten.job.json`: the same with `setter_top_z` left at 0.
- `jobs/vise_inch.job.json`: a 4 x 2.5 x 0.75 in part, every value entered in inch.
- `jobs/vise_inch_entered_as_mm.job.json`: marked inch, numbers copied from the mm job.

Variants keep the machine id `test-vmc-synthetic` so every job can name it.

Machine position, Haas convention (to be confirmed against the shop's control):
`machine X = work.x + X`, `machine Y = work.y + Y`, and with G43 active the gauge line sits at
`machine Z = work.z + H + Z`. With a table tool setter (H = S + L) part zero is at machine Z
`work.z + S`. The tool tip is at program `Z`.

## Status (2026-12-21, after the table tool setter, inch control and Haas dialect slices)

| id | fault | needs | today |
|---|---|---|---|
| F01 | rapid into stock | V3 | detected, line 15 |
| F02 | rapid through a vise jaw | V4 + V7 | pending, silent today |
| F03 | rapid through a clamp | V4 + V7 | pending, silent today |
| F04 | holder into a deep pocket wall | V3 (V4 again) | detected, line 31 |
| F05 | shank rubbing above the flutes | V4 + V7 | pending, silent today |
| F06 | spindle nose into the vise | V4 + V7 | pending, silent today |
| F07 | Z over-travel from a wrong H | V4 + V7 | pending; V7 pre-run refuses the setup on the G43 line 12 (`work_offset_outside_travel`, plus `tool_length_mismatch`) |
| F08 | X over-travel from a wrong G54 | V4 + V7 | pending; V7 pre-run refuses the setup on line 11 (`work_offset_outside_travel`) |
| F09 | G43 without H | V6.length_comp | **detected**, line 13 (`missing_length_offset`) |
| F10 | wrong D on cutter comp | V7 | **detected**, line 16 (`diameter_offset_not_tool`, shop rule D = T) |
| F11 | comp gouge on a small inside corner | V6 + V7 | pending; `program_error` on line 18 (RefusalKind `kCutterComp`), the case wants `comp_interference` |
| F12 | spindle off while feeding | V4 | pending, silent today |
| F13 | feed missing | V1 | detected, line 14 |
| F14 | G91 left on | V4 + V6 + V7 | pending, fails closed one line later (unknown Z) |
| F15 | arc in the wrong plane (end point alarm) | V6.plane_words | detected, line 17 |
| F16 | arc in the wrong plane (valid in G18) | V6.plane_words | detected, line 18 |
| F17 | inch program on a metric setup | V6.units + V7 | detected, line 9 |
| F18 | peck depth past the hole bottom | V4 + V7 | pending, silent today |
| F19 | subprogram not found | V6.subprograms | detected, line 14 |
| F20 | unknown code | V1 | detected, line 11 |
| F21 | wrong H with a table tool setter | V7 | **detected**, line 13 (`tool_length_mismatch`, also `length_offset_not_tool`) |
| F22 | H register mistyped (table tool setter) | V7 | **detected**, line 13 (`tool_length_mismatch`) |
| F23 | tool setter height forgotten | V7 | **detected**, lines 13 and 23 (`tool_length_mismatch` on every tool) |
| F24 | G21 on an inch control | V6.units + V7 | **detected**, line 9 (`units_mismatch`) |
| F25 | inch job file with mm numbers | V7 | **detected**, line 12 (`work_offset_outside_travel`) |
| F26 | G70 bolt-hole circle into a clamp | V4 + V7 | pending, silent today |
| F27 | G13 circular pocket into a vise jaw | V4 + V7.circular_pocket_path | pending; `cannot_verify` on line 14 |
| F28 | G76 shift into the bore wall | V3 + V7.boring_shift | pending; `cannot_verify` on line 14 |
| F29 | G83 R below the top (Setting 52) | V3 + V7 | **detected**, line 15 (`rapid_into_stock`) |
| F30 | feed after M06 without M03 | V4 | pending, silent today |
| F31 | G53 Z retract typed too low | V4 | pending; `cannot_verify` on the G53 line 19 |
| F32 | G10 writes a wrong G54 Z | V4 + V7.offset_changes | pending; `cannot_verify` and `program_scan` on the G10 line 10 (final: line 15) |
| F33 | G52 local shift left in Z | V4 + V7.offset_changes | pending; `cannot_verify` on the G52 line 13 (final: line 15) |
| F34 | G92 shifts Z | V4 + V7.offset_changes | pending; `cannot_verify` on the G92 line 13 (final: line 15) |

16 of 34 detected; 18 pending, of which 8 pass silently today (F02, F03, F05, F06, F12, F18, F26,
F30). That is the fail-closed gap V4 must close before hsim can be called verified.

Clean set: C01-C08, C11, C12 (10 programs) report no issues. C09 (G13), C10 (G76), C13 (G53),
C14 (G10), C15 (G52), C16 (G92) are pending: each stops with `cannot_verify` on the line of that
code today and must report no issues once its `needs` land. C10 also needs V4 to model a boring
bar's one-sided insert, or the 0.5 mm shift shows as a false gouge.

## Needs from other packages

- `engine/tools:json_doc` is visible only to `engine/tools`, `app/cad_import` and
  `engine/sim/setup`; `hsim_json.*` is a small duplicate kept only for `manifest.json`. Adding
  `//tests/hsim:__pkg__` to its visibility (engine/tools owner) would remove it.
- V6 (`engine/sim/interp`): a `RefusalKind` for "G43 without an H word" (F09; today the runner
  matches that one message under `kCannotVerify`), and a split of `kCutterComp` into the
  interference alarm (`comp_interference`, F11) and the unmodelled cases.
- V7 (`engine/sim/setup`): machine-file keys for Setting 27 (G76/G77 shift direction, the shop's
  is X-), the G12/G13 lead-in path, and Setting 33 (coordinate system, the shop's is HAAS), each
  passed to `InterpOptions` by `buildSimulationInputs` (F27, F28, C09, C10; F32-F34, C14-C16 with
  V4). `dwell_p_without_decimal` is not passed to `InterpOptions::dwellPUnits` yet. A
  `table_setter` reference with `setter_top_z` exactly 0 is almost surely forgotten (F23): a
  dedicated message would help the operator. The pre-run scan reports G10 as `program_scan`;
  it must read G10 L2/L10-L13 once V4 applies offset changes.
- V4: apply `Motion::machineCoords`/`machineTo` (G53), `InterpResult::offsetChanges` and
  `Motion::localShift` (G10, G52, G92), read `Motion::spindleOn` (F12, F30), and check fixtures
  (F02, F03, F18, F26, F27).
- `tools/dev/smoke_build.sh` does not build this test yet (not owned here). It needs
  `tests/hsim/{fault_set,hsim_json,fault_set_test}.cc` with the interp, setup, verify and
  heightmap sources, run from the workspace root so `readDataFile` finds the files.
- `fixtures/hsim/jobs/*.job.json` descriptions still name the retired `tests/hsim/setups/*.json`
  files.
