# hsim fault-injection and clean sets (task V9)

Test assets for **hsim**, the browser simulator for the shop's Haas mill (decision 0009), and the
runner that checks them. Every hsim card (V4, V6, V7, V8, A4) tests against these files. The
release-gate procedure that uses them is `docs/hsim/qualification.md`.

> **All G-code here is hand-written and has never been run on a machine.** The fault programs
> crash on purpose. None of these files is evidence that a program is safe to run. The cases run
> on the synthetic test machine `fixtures/hsim/machines/test_vmc.machine.json` with the job files
> in `fixtures/hsim/jobs/` (V7 formats, `docs/formats/hsim-setup.md`); none of their numbers is a
> measurement of the shop's Haas.

## Layout

```text
tests/hsim/
  manifest.json      every fault case and clean case (format below)
  faults/f*.nc       one program per fault; comments say what is wrong and which line
  clean/c*.nc        programs that must report no issues
  fault_set.*        loader and today's pipeline (V7 pre-run checks, V1/V6 interpreter with the
                     V7 simulation inputs, V3 check over the V2 height map)
  hsim_json.*        small JSON reader for manifest.json only (test-only; see "Needs from other
                     packages"). Machine and job files go through the V7 readers.
  fault_set_test.cc  the runner: bazel test //tests/hsim/...

fixtures/hsim/       (V7, not owned here) the machine file and job files the cases name
```

## What the runner does

- A fault case is **available** when every entry in its `needs` is linked into the runner
  (`kAvailableCards` in `fault_set.h`, today `V1`, `V3`, `V7`, and the card part
  `V6.subprograms`). An available case **must** report `expect.kind` (or its alias, below) on
  `expect.line`, or the test fails.
- Every case runs the V7 pre-run check (`prerunCheck` over `scanProgramUsage`) before the
  interpreter, as the web app does; its issues are findings like any other.
- Every other case is **pending** and is printed as `PENDING ... needs V4, V7`, with what today's
  pipeline reports for it. A pending case never counts as a pass; the V9 gate needs zero pending
  cases.
- If a pending case has a `today` block, today's pipeline must still report that issue on that
  line. This keeps a case that currently fails closed (stops with "cannot verify" or an error)
  from turning into a silent pass when some other package changes.
- Every clean program must report no issues at all.
- Every case runs twice and must give identical findings.
- Loading is strict: unknown keys, unknown issue kinds or card names, a missing program, or a
  `lineText` that is not on the stated line fail the test. Removing a fault class that
  tasks/V9.md lists also fails.

When a card lands: add it to `kAvailableCards`, link its detector into `runToday()`, and the
pending cases that need it become available and must pass. A part of a card that lands early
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
    "job": "fixtures/hsim/jobs/vise_basic.job.json",   // workspace path, hsim.job/1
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
             "job": "fixtures/hsim/jobs/vise_basic.job.json"}]
}
```

`line` is the 1-based line of the program file, counting the `%` line and comment lines.

Overrides: `workOffsets` (`{"G54": [x, y, z]}`) replaces a work offset of the job;
`lengthOffsets` / `diameterOffsets` (`{"1": 950.0}`) replace the geometry value of an H / D
register (wear is kept).

### Issue kinds

Today's pipeline reports:

| kind | meaning |
|---|---|
| `program_error` | the interpreter stopped at the line (an alarm the control would raise, or a code hsim does not model) |
| `subprogram_not_found` | the interpreter stopped at an M98 whose program the job does not supply (V6) |
| `cannot_verify` | the check could not model a motion (height map limits, unknown position), or the V7 simulation inputs could not be built |
| `rapid_into_stock` | a rapid removes material |
| `holder_contact` | holder touches stock (V2's conservative cylinder; V4 will use the profile) |
| `unknown_tool` | a T number has no tool in the job (V7 pre-run, and V3 per motion) |
| V7 pre-run kinds | `machine_invalid`, `machine_mismatch`, `placeholder_data`, `unsupported_profile`, `tool_number_out_of_range`, `flute_length_missing`, `tool_geometry_missing`, `missing_length_offset`, `missing_diameter_offset`, `length_offset_not_tool`, `diameter_offset_not_tool`, `missing_work_offset`, `work_offset_outside_travel`, `program_scan` (`docs/formats/hsim-setup.md`); line 0 for setup issues |

Kinds the finished hsim adds (provisional, for the cards that will report them):
`fixture_contact`, `shank_contact`, `spindle_contact` (V4); `axis_overtravel` (V4 with V7);
`spindle_off_feed` (V4); `wrong_diameter_offset`, `comp_interference`, `units_mismatch`,
`arc_plane_words` (V6, with V7 where offsets or units are involved).

Aliases (`kKindAliases` in `fault_set.h`): a manifest kind that today's pipeline reports under
another name. Each one is listed there for review. Today: `wrong_diameter_offset` is satisfied by
V7's `diameter_offset_not_tool` (shop rule: D must equal the tool in the spindle).

## Setups

Machine and job files are V7's (`docs/formats/hsim-setup.md`, readers in `engine/sim/setup`):
`fixtures/hsim/machines/test_vmc.machine.json` (synthetic machine, no placeholders, shop rules
H = T and D = T on) and the jobs `vise_basic` (100 x 60 x 20 part in a vise on parallels),
`vise_tall` (100 x 60 x 50 block), `clamps_plate` (plate under two strap clamps on the table). The
provisional `hsim.setup/0-provisional` files these were converted from are retired.

Machine position, Haas convention (to be confirmed against the shop's control):
`machine X = work.x + X`, `machine Y = work.y + Y`, and with G43 active the gauge line sits at
`machine Z = work.z + H + Z`. The tool tip is at program `Z`.

## Status (after the switch to V7 setups, 2026-12-21)

| id | fault | card | today |
|---|---|---|---|
| F01 | rapid into stock | V3 | detected, line 15 |
| F02 | rapid through a vise jaw | V4 + V7 | pending, silent today |
| F03 | rapid through a clamp | V4 + V7 | pending, silent today |
| F04 | holder into a deep pocket wall | V3 (V4 again) | detected, line 31 |
| F05 | shank rubbing above the flutes | V4 + V7 | pending, silent today |
| F06 | spindle nose into the vise | V4 + V7 | pending, silent today |
| F07 | Z over-travel from a wrong H | V4 + V7 | pending; V7 pre-run refuses the setup (`work_offset_outside_travel`, line 0, not the G43 line 12) |
| F08 | X over-travel from a wrong G54 | V4 + V7 | pending; V7 pre-run refuses the setup (`work_offset_outside_travel`, line 0, not line 11) |
| F09 | G43 without H | V6 + V7 | pending, silent today |
| F10 | wrong D on cutter comp | V7 | **detected**, line 16 (`diameter_offset_not_tool`, shop rule D = T) |
| F11 | comp gouge on a small inside corner | V6 + V7 | pending; the interpreter alarms on line 18 as `program_error` ("arc radius 3 is not larger than the cutter compensation radius 5"), the case wants `comp_interference` |
| F12 | spindle off while feeding | V4 | pending, silent today |
| F13 | feed missing | V1 | detected, line 14 |
| F14 | G91 left on | V4 + V6 + V7 | pending, fails closed one line later (unknown Z) |
| F15 | arc in the wrong plane (end point alarm) | V1 | detected, line 17 |
| F16 | arc in the wrong plane (valid in G18) | V6 | pending, fails closed (height map has no XZ arcs) |
| F17 | inch program on a metric setup | V6 + V7 | pending, silent today |
| F18 | peck depth past the hole bottom | V4 + V7 | pending, silent today |
| F19 | subprogram not found | V6.subprograms | **detected**, line 14 |
| F20 | unknown code | V1 | detected, line 11 |

7 of 20 detected; 13 pending, of which 8 pass silently today (F02, F03, F05, F06, F09, F12, F17,
F18). That is the fail-closed gap V4 and V6 must close before hsim can be called verified. The
clean set reports no issues with the V7 pre-run check added.

## Needs from other packages

- `engine/tools:json_doc` is visible only to `engine/tools`, `app/cad_import` and
  `engine/sim/setup`; `hsim_json.*` is a small duplicate kept only for `manifest.json`. Adding
  `//tests/hsim:__pkg__` to its visibility (engine/tools owner) would remove it.
- `tools/dev/smoke_build.sh` does not build this test yet (not owned here); the line to add is in
  the V9 summary.
- V2 (`engine/stock/heightmap`): the stock-bottom artifact that flagged F18 by accident is fixed
  (regression test in engine/stock/heightmap); F18 is now honestly silent until V4.
- V6 (`engine/sim/interp`): a `Motion` field for G43 state and the H register in effect would
  let the runner and the web app check tool length compensation through M97/M98 calls; a stable
  error code (not message text) for "M98 program not supplied" and for cutter comp interference
  would replace the message matching in `runToday()` (F19) and let F11 flip.
- V7 (`engine/sim/setup`): `work_offset_outside_travel` for Z is a setup issue without a line;
  reporting it on the first block that uses the offset with that H (an `Issue` with program and
  line) would tie it to the G43 line (F07 itself still wants V4's `axis_overtravel`). `fixtures/hsim/jobs/*.job.json`
  descriptions still name the retired `tests/hsim/setups/*.json` files.
