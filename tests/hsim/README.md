# hsim fault-injection and clean sets (task V9)

Test assets for **hsim**, the browser simulator for the shop's Haas mill (decision 0009), and the
runner that checks them. Every hsim card (V4, V6, V7, V8, A4) tests against these files. The
release-gate procedure that uses them is `docs/hsim/qualification.md`.

> **All G-code here is hand-written and has never been run on a machine.** The fault programs
> crash on purpose. None of these files is evidence that a program is safe to run. The machine
> numbers in the setups (travels, spindle nose, offsets) are placeholders, not measurements of
> the shop's Haas; V7 replaces them.

## Layout

```text
tests/hsim/
  manifest.json      every fault case and clean case (format below)
  faults/f*.nc       one program per fault; comments say what is wrong and which line
  clean/c*.nc        programs that must report no issues
  setups/*.json      provisional setup files (format below)
  fault_set.*        loader and today's pipeline (V1 interpreter + V3 check over the V2 height map)
  hsim_json.*        small JSON reader (test-only; see "Needs from other packages")
  fault_set_test.cc  the runner: bazel test //tests/hsim/...
```

## What the runner does

- A fault case is **available** when every card in its `needs` is linked into the runner
  (`kAvailableCards` in `fault_set.h`, today `V1` and `V3`). An available case **must** report
  `expect.kind` on `expect.line`, or the test fails.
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
pending cases that need it become available and must pass.

## Manifest format (`hsim.faults/0-provisional`)

```jsonc
{
  "schema": "hsim.faults/0-provisional",
  "faults": [{
    "id": "F07",                         // unique
    "fault": "z_overtravel_wrong_h",     // fault class (V9 list)
    "title": "Z over-travel from a wrong H",
    "program": "faults/f07_z_overtravel_wrong_h.nc",   // relative to tests/hsim
    "setup": "setups/vise_basic.json",
    "overrides": {"lengthOffsets": {"1": 950.0}},      // optional; may only change values
                                                        // the setup already defines
    "expect": {"kind": "axis_overtravel", "line": 12, "lineText": "G43 H01 Z25.",
               "axis": "Z"},             // also "bodies": [...] for contacts,
                                         // "messageContains" to pin a message
    "detectedBy": "V4",                  // card whose detector reports `expect`
    "needs": ["V4", "V7"],               // all cards required (includes detectedBy)
    "today": {"kind": "...", "line": 0}, // optional, pending cases only (see above)
    "notes": "..."
  }],
  "clean": [{"id": "C01", "title": "...", "program": "clean/c01_outside_contour.nc",
             "setup": "setups/vise_basic.json"}]
}
```

`line` is the 1-based line of the program file, counting the `%` line and comment lines.

### Issue kinds

Today's pipeline reports:

| kind | meaning |
|---|---|
| `program_error` | the interpreter stopped at the line (an alarm the control would raise, or a code hsim does not model) |
| `cannot_verify` | the check could not model a motion (height map limits, unknown position) |
| `rapid_into_stock` | a rapid removes material |
| `holder_contact` | holder touches stock (V2's conservative cylinder; V4 will use the profile) |
| `unknown_tool` | a T number has no tool in the setup |

Kinds the finished hsim adds (provisional, for the cards that will report them):
`fixture_contact`, `shank_contact`, `spindle_contact` (V4); `axis_overtravel` (V4 with V7);
`spindle_off_feed` (V4); `missing_length_offset`, `wrong_diameter_offset`,
`comp_interference`, `units_mismatch`, `subprogram_not_found`, `arc_plane_words` (V6, with
V7 where offsets or units are involved).

## Provisional setup format (`hsim.setup/0-provisional`)

The V7 setup format (`docs/formats/hsim-setup.md`) does not exist yet. These files carry what V4,
V6 and V7 will need so the cases are complete now; V7 converts them when its format lands.
All lengths in mm, angles in degrees only where the key says `Deg`.

| key | content |
|---|---|
| `schema`, `description`, `units` | `"hsim.setup/0-provisional"`, free text, `"mm"` |
| `machine.name` | text |
| `machine.travel` | `{"min": [x, y, z], "max": [x, y, z]}` in machine coordinates |
| `machine.spindleNose` | `{"diameter", "length"}`: a cylinder whose bottom face is at the gauge line |
| `machine.control` | `units` (`"mm"`/`"inch"`, Setting 9), `diameterOffsets` (`"diameter"`/`"radius"`, Setting 40), `peckClearance` (G83), `chipBreakRetract` (G73) |
| `workOffsets` | `{"G54": [x, y, z], ...}` as typed on the control |
| `lengthOffsets` | H register number (string) to tool length, gauge line to tip |
| `diameterOffsets` | D register number (string) to value, per `machine.control.diameterOffsets` |
| `stock` | box `{"min", "max"}` in work coordinates (G54) |
| `fixtures[]` | `{"name", "kind", "min", "max"}` boxes in work coordinates; `kind` is `vise_jaw`, `vise_body`, `parallel`, `clamp`, `plate` or `table`. All are do-not-touch bodies |
| `tools[]` | `t`, `h`, `d`, `description`, `cutter` (`shape`: flat, ball, bull, chamfer, spot_drill, drill, tap, thread_mill, face_mill; `diameter`, `fluteLength` (required), `shankDiameter`, `overallLength`, optional `cornerRadius`, `tipDiameter`, `tipAngleDeg`), `stickOut` (tip below holder nose), `gaugeLength` (tip below gauge line), `holder` (`name`, `profile`: `[radius, distance below gauge line]` points) |

Machine position, Haas convention (to be confirmed against the shop's control in V7):
`machine X = G54.x + X`, `machine Y = G54.y + Y`, and with G43 active the gauge line sits at
`machine Z = G54.z + H + Z`. The tool tip is at program `Z`.

Setups here: `vise_basic` (100 x 60 x 20 part in a vise on parallels), `vise_tall`
(100 x 60 x 50 block), `clamps_plate` (plate under two strap clamps on the table).

## Status (first slice of V9)

| id | fault | card | today |
|---|---|---|---|
| F01 | rapid into stock | V3 | detected, line 15 |
| F02 | rapid through a vise jaw | V4 + V7 | pending, silent today |
| F03 | rapid through a clamp | V4 + V7 | pending, silent today |
| F04 | holder into a deep pocket wall | V3 (V4 again) | detected, line 31 |
| F05 | shank rubbing above the flutes | V4 + V7 | pending, silent today |
| F06 | spindle nose into the vise | V4 + V7 | pending, silent today |
| F07 | Z over-travel from a wrong H | V4 + V7 | pending, silent today |
| F08 | X over-travel from a wrong G54 | V4 + V7 | pending, silent today |
| F09 | G43 without H | V6 + V7 | pending, silent today |
| F10 | wrong D on cutter comp | V6 + V7 | pending, fails closed on the right line (G41 rejected) |
| F11 | comp gouge on a small inside corner | V6 + V7 | pending, fails closed at the G41 line |
| F12 | spindle off while feeding | V4 | pending, silent today |
| F13 | feed missing | V1 | detected, line 14 |
| F14 | G91 left on | V4 + V6 + V7 | pending, fails closed one line later (unknown Z) |
| F15 | arc in the wrong plane (end point alarm) | V1 | detected, line 17 |
| F16 | arc in the wrong plane (valid in G18) | V6 | pending, fails closed (height map has no XZ arcs) |
| F17 | inch program on a metric setup | V6 + V7 | pending, silent today |
| F18 | peck depth past the hole bottom | V4 + V7 | pending, flagged on the right line by a V2 artifact |
| F19 | subprogram not found | V6 | pending, fails closed (M98 unsupported) |
| F20 | unknown code | V1 | detected, line 11 |

Nine cases pass silently today. That is the fail-closed gap V4, V6 and V7 must close before hsim
can be called verified.

## Needs from other packages

- `engine/tools:json_doc` is visible only to `engine/tools` and `app/cad_import`; `hsim_json.*`
  is a small duplicate for tests. Widening its visibility (engine/tools owner) would remove it.
- `tools/dev/smoke_build.sh` does not build this test yet (not owned here); the line to add is in
  the V9 summary.
- V2 (`engine/stock/heightmap`): a cell lowered to the stock bottom still counts as material, so a
  rapid below the bottom of a through hole reads as rapid-into-stock (see F18).
