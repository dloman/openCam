# hsim setup files: `hsim.machine/4` and `hsim.job/4` (and version 3)

Status: version 4 (2026-12-30, RFC 0011 card C5 together with RFC 0010 section 4) is written;
versions 3 and 4 are read. What version 4 changes is in "Version 4" below; the rest of this
document describes version 3, which version 4 keeps except where that section says otherwise.
The fixtures are version 4 (card C5a, 2026-12-31); their version 3 originals are kept in
`fixtures/hsim/v3/` ("Converting version 3 files" below).

Version 3, written for tasks V7 and V4 (decisions 0007 and 0009). Version 2 (2026-12-21)
added the job's `tool_length_reference`, `length_check_tolerance`, `placeholders`, and inch job
files, and the machine profile's `skip_same_tool_change` (Setting 49). Version 3 (2026-12-21)
added the machine profile's `g76_g77_shift` (Setting 27), `coordinate_system` (Setting 33),
`g154_selects_work_offset` and `optional_stop`, the machine file's `timing` (cycle time), and
the job's `g52_at_start`. Version 1 and 2 files are refused: add those keys and change the
schema. The optional job key `boring_bars` (2026-12-22) was added to version 3 without a new
version number, by decision for task V4: every version 3 file without it reads and writes
exactly as before, and a reader that predates the key refuses a file that uses it (unknown
key), so no file is ever read "mostly". The optional machine keys `shop_rules.positioning_feed`
and `tool_changer` (2026-12-22), and the controller profile's optional `g53_ignores_length_offset`
and `g72_first_hole` (2026-12-23), were added the same way. Reader and writer:
`engine/sim/setup/hsim_setup.h`; pre-run checks and simulation inputs:
`engine/sim/setup/prerun_check.h`. Examples: `fixtures/hsim/`.

hsim needs everything the control knows that the program does not say. It comes in two files:

| File | One per | Holds |
| --- | --- | --- |
| machine file, `hsim.machine/4` | machine | kinematics and travel (RFC 0007 `MachineDefinition`), machine bodies, the controller profile it runs and that profile's setting values, rotary axis behaviour, timing (cycle time), shop rules, placeholder markers |
| job file, `hsim.job/4` | job | work offsets, H and D tables, how H was measured, the G52 shift left on the control, the tools in the machine, stock, workholding, subprogram files, the rotary pose the work offsets were measured at, placeholder markers |

## Common rules

- JSON, UTF-8, RFC 8259. Duplicate keys are an error.
- **Strict.** Unknown keys, missing required keys, wrong types, non-finite numbers, and values
  out of range are errors that name the field (`job: tool_library.tools[0].cutter.flute_length:
  missing (required: non-flute contact depends on it)`). There are no silent defaults for
  anything that decides where the tool or the machine goes. This is decision 0009 rule 1 (fail
  closed) applied to input.
- `"units"` must be `"mm"` in a machine file. A job file may also say `"inch"` (see "Inch job
  files" below). Lengths are mm, feeds mm/min. Angles are degrees, only in keys that end in
  `_deg` (or `_deg_per_min` for rates); the reader converts them to radians.
- Every coordinate and length is bounded by 100 000 mm in magnitude; other bounds are given
  below.
- The readers do no file I/O. Files the setup refers to (STL meshes, subprograms) are read by the
  caller (browser or native shell) and handed over; paths are relative to the file that names
  them.
- The writers are deterministic (fixed key order, shortest round-trip numbers), so a file written
  by openCam can be diffed. Reading what was written gives the same setup back, except angles,
  which pass through degrees and come back within 1e-12.

### Version rules

- `schema` names the format and its version: `hsim.machine/4`, `hsim.job/4` (written), or
  `hsim.machine/3`, `hsim.job/3` (still read).
- Readers accept only the versions they know and refuse every other one (`kUnsupported`). A file
  is never read "mostly".
- Because readers reject unknown keys, **any** change to a format (new key, new allowed value,
  changed meaning or unit) is a new version number. A reader may accept several versions; a
  writer writes the newest.
- Changing the meaning of a key without a new version is never allowed.

## Version 4

Version 4 holds the changes of RFC 0011 (controller profiles) and RFC 0010 section 4 (rotary
machines) in one new version. Readers accept 3 and 4; `writeMachineFile` and `writeJobFile` write 4.

**Machine file (`hsim.machine/4`).** As version 3, except:

| Key | Content |
| --- | --- |
| `controller` | removed (an unknown key in /4). The profile says what the control is |
| `controller_profile` | `{"path": "...", "id": "..."}`: the controller profile file the machine runs (`docs/formats/hsim-controller.md`), `path` relative to the machine file, both non-empty. The reader does no I/O: the caller loads the file and calls `attachControllerProfile()`, which reads it and checks that its `id` is this `id`. The browser (`app/core_api/web`) cannot read files next to the machine file: it uses the profile shipped with hsim (`controllers/`) whose file name is the path's last component |
| `controller_settings` | replaces version 3's `controller_profile` object: the values of the settings the profile declares, as `true` / `false`, a number, a string, or `"unset"`. The reader checks only that form; the keys must be exactly the ones the profile declares and each value must fit its declaration, which is checked when the dialect is compiled (pre-run check `controller_profile`, below) |
| `shop_rules` | `h_must_match_t` is gone: H = T is the control's setting (Haas Setting 15), `controller_settings.h_must_match_t`. `d_must_match_t` and `positioning_feed` stay |
| `rotary` | required when a link has a rotary joint, forbidden otherwise: one entry per rotary joint address, `{"interpolation": "unset" \| "joint_linear", "wrap": "unset" \| "not_continuous" \| "unwound" \| "shortest_path" \| "signed_direction"}`. `not_continuous` (or `unset`) for a limited joint; anything but `not_continuous` for a continuous one. `unset`: a move that needs it is "cannot verify" (RFC 0010 section 4) |
| `rapid_path` | required with `rotary`, forbidden without: `unset`, `synchronized`, `independent_axes` (RFC 0010 2.3) |

The interpreter, the machine model, the pre-run scanner and the cycle-time model read what a code
means, and the setting values a code acts on (M06's skip same tool and X/Y move, G28's length
cancel, G04's P without decimal, M01's switch), through the dialect (RFC 0011 card C6): a code the
profile does not list, or lists as unset, means nothing to them. The reader still derives version
3's `controller_profile` fields from `controller_settings` keys of the same name
(`applyClassicSettingsView()`) for the block delete switch (the "either" runs), the browser's setup
panel and the writer. A setting the profile does not declare leaves its field unset (fail closed);
without `block_delete` the pre-run scan reads `/` lines as if they run (the interpreter refuses
them, the switch position being unknown).

**What a version 3 machine file means.** A version 3 file names no profile: it means the Haas
classic profile (`controllers/haas_classic.controller.json`, id `haas-classic-mill-9x`), and its
`controller_profile` values are that profile's settings, key for key, except
`coordinate_system: "haas"`, which becomes `"persistent_through_reset"` (the behaviour it stands
for), and `shop_rules.h_must_match_t`, which becomes the setting `h_must_match_t`
(`engine/sim/setup/v3_dialect.h`). Written, a version 3 file becomes its version 4 form
(`toVersion4()`; placeholder fields are renamed to match). A version 3 file whose `controller` is
not `haas` means no profile hsim has: `toVersion4()` refuses it ("hsim.machine/3 means the Haas
classic dialect; this file says '<family>'; convert it to /4 with a controller profile"), the writer
names the profile `unconverted-<family>` (which no profile is, so the file stays "cannot verify"),
and the pre-run check refuses its runs (`unsupported_controller`). A version 3 Haas file with
rotary joints reads, but its runs are "cannot verify" (`format_version`: version 3 cannot say how
the rotary axes move).

**Converting version 3 files** (card C5a). Only an explicit request converts; every reader takes
a version 3 file as it is.

- Command line: `bazel run //tools/hsim:convert_v3_to_v4 -- [--profile PATH] [--check] FILE...`
  rewrites each file in place (kind from its `schema`). A machine file names the profile at `PATH`
  (default `controllers/haas_classic.controller.json`), written relative to the machine file. A
  version 4 file is left alone; `--check` writes nothing and exits 3 when a file would change.
- Browser: the setup editor shows a version 3 file as it is and downloads it as version 4,
  saying so (`hsim_convert_setup`, `app/core_api/web/hsim_api.h`); the machine file then names
  `haas_classic.controller.json` next to it.

Both use `engine/sim/setup/convert_v3.h`, which proves each conversion before it returns it: a
machine file is converted with `toVersion4()` and written by the writer; the result is read back,
the profile attached, and its dialect must equal the version 3 file's, and it must write back to
the same text. A job file changes only its `schema` line (version 4 job files only allow more),
keeping its layout and units, and must read to the same job. Angles are written as the shortest
decimal degrees that read back to the same radians (`-30`, not `-29.999999999999996`).
`tests/hsim/parity:parity_v4_test` checks that every converted fixture is the converter's output
of its original in `fixtures/hsim/v3/`, and that the parity goldens come out the same from the
originals (placeholder fields renamed `controller_profile.<key>` -> `controller_settings.<key>`).

**Job file (`hsim.job/4`).** As version 3, except:

| Key | Content |
| --- | --- |
| `work_offsets` | any register name (non-empty, no leading or trailing space), not only G54..G59 and G154 P1..P99; the pre-run check holds each against the profile's `registers.work_offsets` (`register_not_in_profile`). Order: G54..G59, G154 P1..P99, then other names sorted |
| `length_offsets`, `diameter_offsets` | registers 1..9999; the pre-run check holds them against the profile's `registers.h` / `registers.d` |
| `work_offset_pose_deg` | optional: `{"B": 0, "C": 0}` (degrees, addresses A, B, C, each -36000..36000) or `"unset"` (= absent): the rotary positions at which the work offsets were measured. A rotary machine without it is "cannot verify" (the machine model, `work_offset_pose unset`). The writer leaves the key out when it is not given |

Not in version 4 yet (RFC 0010 section 4): `stock.shape` cylinder (the stock stays a box), and
the profile settings `tool_length_at_m6`, `dynamic_work_offset`, `rotary_feed_g94`,
`inverse_time` and `tcpc` (they belong in controller profiles, RFC 0011 section 6; no shipped
profile declares them yet, so `rotary_feed_g94` stays unset and a G1 that turns a rotary axis is
"cannot verify").

## Machine file (`hsim.machine/3`)

```json
{
  "schema": "hsim.machine/3",
  "units": "mm",
  "id": "shop-haas-vmc",
  "name": "Shop Haas VMC",
  "description": "free text (optional)",
  "controller": "haas",
  "max_spindle_rpm": 8100,
  "tool_capacity": 20,
  "capabilities": {"cycles": ["G73", "G81", "G82", "G83", "G84", "G85"],
                   "cutter_compensation": true, "arcs_ijk_incremental": true,
                   "max_arc_sweep_deg": 0, "tilted_plane": false,
                   "tool_center_point": false, "inverse_time_feed": false},
  "links": [
    {"name": "base", "parent": "", "address": "", "joint": {"type": "fixed"}},
    {"name": "saddle", "parent": "base", "address": "Y",
     "joint": {"type": "linear", "axis": [0, -1, 0], "min": -406, "max": 0,
               "max_feed": 12700, "rapid_rate": 25400}},
    {"name": "table", "parent": "saddle", "address": "X",
     "joint": {"type": "linear", "axis": [-1, 0, 0], "min": -762, "max": 0,
               "max_feed": 12700, "rapid_rate": 25400}},
    {"name": "head", "parent": "base", "address": "Z",
     "joint": {"type": "linear", "axis": [0, 0, 1], "min": -508, "max": 0,
               "max_feed": 12700, "rapid_rate": 25400}}
  ],
  "spindle": {"link": "head", "gauge_point": [0, 0, 0], "tool_direction": [0, 0, -1]},
  "workpiece_link": "table",
  "kinematic_type": "three_axis",
  "tool_change_position": [0, 0, 0],
  "tool_changer": {"type": "umbrella", "pockets": 20, "center_in": [-279, 0], "center_parked": [-533, 0],
                   "diameter": 683, "underside_z": -22.2},
  "bodies": [
    {"name": "table", "link": "table", "shape": "box", "min": [-838, -381, -710], "max": [76, -25, -610]},
    {"name": "spindle_nose", "link": "head", "shape": "cylinder",
     "base_center": [0, 0, 0], "axis": [0, 0, 1], "radius": 70, "length": 120}
  ],
  "controller_profile": {
    "control": "Haas classic control, software M15.xx",
    "power_up_units": "mm",
    "d_offset_measure": "diameter",
    "comp_startup": "type_a",
    "comp_style": "fanuc",
    "g73_retract": 0.5,
    "g83_clearance": 1.0,
    "g83_retract_above_r": 0,
    "arc_radius_tolerance": 0.002,
    "block_delete": true,
    "max_subprogram_nesting": 4,
    "comp_max_non_plane_blocks": 1,
    "dwell_p_without_decimal": "milliseconds",
    "skip_same_tool_change": "on",
    "g76_g77_shift": "x_minus",
    "coordinate_system": "haas",
    "g154_selects_work_offset": "unset",
    "optional_stop": "unset",
    "g28_cancels_length_offset": "unset",
    "tool_change_xy": "unset",
    "circular_pocket_path": "unset",
    "g53_ignores_length_offset": "unset",
    "g72_first_hole": "unset"
  },
  "timing": {"axis_acceleration": [2500, 2500, 2500], "tool_change_seconds": 4.2,
             "spindle_start_seconds": 2.0, "spindle_stop_seconds": 1.5},
  "shop_rules": {"h_must_match_t": true, "d_must_match_t": true, "positioning_feed": 7620},
  "placeholders": [{"field": "links[1].joint.min", "note": "Y travel not measured yet"}]
}
```

All keys are required except `description`, `tool_change_position` and `tool_changer`.

| Key | Content |
| --- | --- |
| `id` | non-empty; job files name it in `machine_id` |
| `name` | non-empty; `MachineDefinition::name` |
| `controller` | `fanuc`, `haas`, `linuxcnc`, `grbl`, `siemens`, `heidenhain`. Selects the G-code dialect hsim simulates. hsim implements only the dialects listed in `implementedDialects()` (`engine/sim/setup/prerun_check.h`, the one place that lists them): today `haas` (the Haas classic, Fanuc-style dialect). Any other value reads and writes, but the pre-run check refuses the run (`unsupported_controller`, cannot verify): a version 4 file names its controller profile instead (see "Version 4") |
| `max_spindle_rpm` | > 0, <= 100 000 |
| `tool_capacity` | integer 1..999; pockets in the tool changer |
| `capabilities` | as `MachineCapabilities`; `max_arc_sweep_deg` 0..360, 0 = no limit. `cycles` are G codes as strings (`"G81"`): a **post** setting (which canned cycles the post may write). It never changes what hsim simulates (hsim runs whatever cycle the control's dialect implements, RFC 0011 decision 3), but it must be a subset of the dialect's cycles: a name the dialect does not list, compared exactly, is refused before the run (`cycle_not_in_dialect`, cannot verify). The Haas classic dialect implements G73 G74 G76 G77 G81 G82 G83 G84 G85 G86 G89 |
| `links` | the RFC 0007 link tree, at least one link, definition order. See below |
| `spindle` | `link` (non-empty), `gauge_point` (machine frame at home), `tool_direction` (unit) |
| `workpiece_link` | link that carries fixtures, stock, and part |
| `kinematic_type` | `unspecified`, `three_axis`, `four_axis_table`, `table_table`, `head_head`, `head_table` |
| `tool_change_position` | optional machine X/Y/Z of a tool change |
| `tool_changer` | optional: the tool changer's envelope for the M06 check, see "Tool changer" below. Absent = the carousel is not checked (stated in the result's assumptions) |
| `bodies` | machine solids, definition order. See below |
| `controller_profile` | see below |
| `timing` | cycle-time values, see below |
| `shop_rules` | see below |
| `placeholders` | values that are not measurements yet; may be empty. See below |

**Links** follow RFC 0007 exactly (frames, home pose, joint direction convention: `axis` is the
direction the link moves when the program value of its address increases). `joint` keys depend
on `type`, and keys of another type are unknown keys:

| `type` | keys |
| --- | --- |
| `fixed` | none |
| `linear` | `axis` (unit), `min` <= `max` (mm, program values), `max_feed`, `rapid_rate` (mm/min, >= 0, 0 = not checked) |
| `rotary` | `axis` (unit), `origin` (a point on the axis), `continuous` (optional, default false), `min_deg` <= `max_deg` (required unless continuous, forbidden if continuous; -36000..36000), `max_feed_deg_per_min`, `rapid_rate_deg_per_min` (>= 0) |

hsim needs linear joints addressed X, Y and Z. `MachineDefinition::x`, `y`, `z` are taken from
them (one source, so they always agree), and the whole definition must pass
`cam::validate()` (RFC 0007).

**Bodies** are placed in the home machine frame and carried by `link`:

| `shape` | keys |
| --- | --- |
| `box` | `min`, `max`: axis-aligned, `min` < `max` on every axis |
| `cylinder` | `base_center`, `axis` (unit, from the base toward the other end), `radius` > 0, `length` > 0. Tessellated as a 32-sided prism circumscribed about the cylinder, so the mesh contains the true cylinder (conservative for contact) |
| `stl` | `path` (relative to the machine file), `placement` = `{"origin", "x", "y"}` mapping STL coordinates into the home machine frame (`x`, `y` orthonormal; `z = x × y`). The caller loads the STL and calls `attachBodyMesh()`; until then the pre-run check reports the body as not loaded |

**Tool changer.** Only the umbrella (carousel) type, as on the shop's VF-3: a disc of pockets
fixed to the column that slides in over the spindle at M06, exchanges the tool, turns to the
pocket and slides back; the tools in the other pockets hang down from it. Every key is required;
lengths are mm in the machine frame, **relative to the spindle at the tool-change position**
(X/Y from the spindle axis, Z from the spindle gauge line with Z at `tool_change_position`):

| Key | Content |
| --- | --- |
| `type` | `umbrella` |
| `pockets` | integer, must equal `tool_capacity` |
| `center_in` | `[x, y]`: carousel centre when slid in (a pocket under the spindle) |
| `center_parked` | `[x, y]`: carousel centre when parked. The slide between the two is taken as straight |
| `diameter` | > 0: outer diameter of the carousel with its pocket blocks (not the tools) |
| `underside_z` | lowest point of the carousel (disc, pocket blocks) relative to the gauge line; negative = below it |

`tool_change_position` must be given. The machine model (V4, `machine_sim.h` "Tool changer")
builds one envelope: the disc grown by the largest tool radius of the job, swept from parked to
in, from the lower of the underside and the tip of the job's longest tool (hanging from the gauge
line) up to 1000 mm above the gauge line; at every M06, with X/Y where they are, a fixture, the
stock as cut so far, or a table-side machine body within the near-miss clearance is
`tool_changer_contact` (or a `near_miss` warning) on the M06 line. **Placeholders:** a
`tool_changer` value listed in `placeholders` (the key itself, `tool_changer` as a whole, or a
component such as `tool_changer.center_in[0]`) is never used. Then, and when X/Y are unknown at
the M06, the changer may be anywhere in X/Y and the M06 is accepted only if every table-side body
stays more than the near-miss clearance below the lowest point it may reach: the lower of
gauge line + `underside_z` and gauge line - longest tool, or, with `underside_z` a placeholder,
gauge line - longest tool - 50 mm (an assumed margin for the pocket blocks). Otherwise the M06 is
"cannot verify" on its line. **Tools from other jobs:** copy the whole TOOL OFFSET page into
the job's `length_offsets`, not only the job's tools. An H register no job tool uses, with a
non-zero H (or the reference tool's register), is a tool hanging in the carousel: its length is
L = H - S (S from `tool_length_reference`; for the shop's Haimer scheme L = H + Haimer length)
and it counts toward the longest tool. Its radius is unknown, so with any such register every M06
uses the height bound above. A tool in the carousel whose H is not in the job file, or whose H is
stale or was never touched off, is not seen.

**Controller profile.** Settings from the control's settings pages that the program text does
not show. All keys required. Values the shop has not confirmed are `"unset"` where the key
allows it; the interpreter then refuses the codes that depend on them ("cannot verify").

| Key | Values | Meaning, interpreter option |
| --- | --- | --- |
| `control` | text | control generation and software version |
| `power_up_units` | `mm`, `inch` | Setting 9 (dimensioning). `inch`: the program starts in inch, G20 is accepted and G21 is "cannot verify"; `mm`: the reverse. the Haas profile setting `power_up_units`. Every number in the files stays in mm: convert values read off an inch control (x 25.4) |
| `d_offset_measure` | `unset`, `radius`, `diameter` | Setting 40; the Haas profile setting `d_offset_measure` |
| `comp_startup` | `unset`, `type_a`, `type_b` | Setting 43 (cutter comp type), the start-up types of `cutter_comp.h`; the Haas profile setting `comp_startup` |
| `comp_style` | `unset`, `fanuc`, `yasnac` | Setting 58. The comp geometry is Fanuc-style: any value but `fanuc` leaves G41/G42 refused |
| `g73_retract` | > 0, <= 50 | G73 retract after each peck (Setting 22); `chipBreakRetract` |
| `g83_clearance` | > 0, <= 50 | G83 rapid back down to this distance above the last depth; `peckClearance` |
| `g83_retract_above_r` | >= 0, <= 50 | Setting 52: each G83 chip-clearing retract goes this far above R; `peckRetractAboveR` |
| `arc_radius_tolerance` | > 0, <= 1 | arc end-point mismatch allowed before the alarm; `arcRadiusTolerance` |
| `block_delete` | `true`, `false`, or `"either"` | The block delete switch as the shop runs it. `true` / `false`: a fixed switch (ON: lines starting with `/` are skipped), `blockDelete`; the program is checked in that position only. `"either"`: the operator runs it on some jobs and off on others (the shop's answer, 2026-12-22), `blockDeleteEither`: the web app and the test runners check the program **twice**, with the switch ON and with it OFF, when any text that runs (main program or a listed subprogram) has a block-delete line, and once when none has (both positions then run the same blocks, said in the assumptions). "verified" needs both runs to verify; every issue says the position it occurs in (`blockDelete` in the result, docs below). `buildSimulationInputs` refuses an `"either"` profile (it is two runs, not one): the caller picks each position with `withBlockDelete` (`prerun_check.h`, `blockDeleteRuns`). A block-delete line is one whose first character after comments are removed is `/`; a `/` later in a line is refused by the interpreter. `"either"` was added within version 3 (as `g53_ignores_length_offset` and `positioning_feed` were): a reader from before refuses it (fail closed), and `true` / `false` keep their meaning |
| `max_subprogram_nesting` | integer 1..20 | M97/M98 nesting limit; `maxSubprogramNesting` |
| `comp_max_non_plane_blocks` | integer 0..10 | blocks without XY motion allowed in comp; `compMaxNonPlaneBlocks` |
| `dwell_p_without_decimal` | `unset`, `milliseconds`, `seconds` | how G04/G82 P without a decimal point is read (Setting 77 territory): the Haas profile setting `dwell_p_without_decimal` (`milliseconds`: P with a decimal point is seconds, without one milliseconds; `seconds`: always seconds). Recorded on the dwell events only; it never changes the path |
| `g76_g77_shift` | `unset`, `x_plus`, `x_minus`, `y_plus`, `y_minus` | Setting 27: the direction G76/G77 shift the boring bar off the wall; the Haas profile setting `g76_g77_shift`. `unset`: G76/G77 are "cannot verify" |
| `coordinate_system` | `unset`, `fanuc`, `haas`, `yasnac` | Setting 33: what G52 and G92 do; the Haas profile setting `coordinate_system`. Only `haas` is modelled: any other value leaves G52/G92 "cannot verify" |
| `g154_selects_work_offset` | `true`, `false`, `"unset"` (a JSON bool or the string) | G154 P1-P99 selects a work offset from Haas software 12.02; before that G154 is a five-axis tapping cycle. the Haas profile setting `g154_selects_work_offset`; G154 runs only for `true`. G110-G129 (= G154 P1-P20) are accepted either way |
| `optional_stop` | `unset`, `off`, `on` | the Optional Stop switch as the shop runs (M01); the Haas profile setting `optional_stop`. Recorded on the M01 event; the cycle-time estimate times M01 per the switch (`off`: no time; `on` or `unset`: as a stop, `unset` stated as an estimate assumption; with the web app's default stop handling every stop is still zero seconds) |
| `g28_cancels_length_offset` | `true`, `false`, `"unset"` (a JSON bool or the string) | Whether G28 cancels tool length compensation (G43). The 2005 Haas workbook says only that G28 ignores the offset; later Haas manuals list G28 among the codes that cancel it. the Haas profile setting `g28_cancels_length_offset` (`true` cancels, `false` keeps), and the machine model (V4) follows the same rule. `unset`: after a G28 made with G43 active, a block that moves Z (Z word, canned cycle, G12/G13, pattern) is "cannot verify" until a G43 H or G49 block, and the program Z of machine home after G28 Z is unknown. With a value, the interpreter places machine home in program coordinates after G28 (from the job's work offsets, `g52_at_start`, and H with `false`), so G91 words after G28 can be checked |
| `tool_change_xy` | `unset`, `stay`, `tool_change_position` | What X and Y do at M06 (Z always goes to `tool_change_position` Z). The machine model (V4) uses it for the tool-change move; `unset` falls back to `SimOptions::toolChangeXY` (default: X and Y unknown after M06, fail closed) |
| `circular_pocket_path` | `unset`, `semicircle_lead_in` | G12/G13 tool path; the Haas profile setting `circular_pocket_path`. The manual gives the words but not the lead-in. `semicircle_lead_in` (an assumption for the machinist to confirm against the control's graphics): from the centre, a half circle of diameter equal to the path radius to the +X side of the finish circle, the full circle, a half circle back to the centre, all at F, CW for G12 and CCW for G13. Only the I-only form is modelled (K/Q multi-pass refused). `unset`: G12/G13 are "cannot verify" |
| `g53_ignores_length_offset` | `true`, `false`, `"unset"` (a JSON bool or the string); **optional** when reading, absent = `"unset"` (the writer always writes it) | Whether a G53 Z move made with G43 still active ignores the tool length offset (the Fusion 360 Haas post retracts with `G53 G0 Z0.` and leaves G43 on; the 2005 workbook only says to program G49 with G53). the Haas profile setting `g53_ignores_length_offset`; only `true` is modelled: the G53 move goes to the commanded machine Z with no offset (as the machine model places every G53 move), G43 stays modal, and a block that moves Z in program coordinates (Z word, canned cycle, G12/G13, pattern, G28) is "cannot verify" until a G43 H or G49 block, because what H does after the G53 is not documented. `false` (the control applies H in G53) is not modelled. `unset` or `false`: G53 Z with G43 active is "cannot verify" at its line |
| `g72_first_hole` | `unset`, `at_start_point`, `one_spacing_from_start`; **optional** when reading, absent = `"unset"` (the writer always writes it) | G72 (bolt holes along a line, L holes I apart at J degrees): where the first hole is. `at_start_point`: the first hole is at the position before the G72 block; `one_spacing_from_start`: one spacing I along the line from it. the Haas profile setting `g72_first_hole`. `unset`: G72 is "cannot verify" (the manual does not say; the machinist confirms it in graphics mode) |
| `skip_same_tool_change` | `unset`, `off`, `on` | Setting 49. For an M06 that asks for the tool already in the spindle (spindle tool known), the machine model (V4) moves nothing when `on`, runs the full tool-change move when `off`, and when `unset` sweeps the move in case it happens and then treats Z as unknown (fail closed: the next motions cannot be verified until Z is known again). The cycle-time estimate follows the same setting: `on` no time, `off` a full tool change, `unset` a full tool change (the longer estimate, listed as a stub); a placeholder counts as `unset` there |

The setting numbers are the founder's to confirm against the shop's control generation.

**Timing.** Values for the cycle-time estimate (`engine/sim/cycle_time` `CycleTimeModel`), never
used by the safety checks. All keys required; `0` means "not given" (the cycle-time model then
uses its stub). Mark guesses as placeholders (a placeholder makes runs "cannot verify", like any
other).

| Key | Values | Meaning |
| --- | --- | --- |
| `axis_acceleration` | `[x, y, z]`, each 0..1 000 000 | mm/s² per axis (`AxisModel::accel`) |
| `tool_change_seconds` | 0..600 | M06 tool to tool (`toolChangeSeconds`) |
| `spindle_start_seconds` | 0..600 | M03/M04 from stop to speed (`spindleStartSeconds`) |
| `spindle_stop_seconds` | 0..600 | M05 to stop (`spindleStopSeconds`) |

**Shop rules.** `h_must_match_t` and `d_must_match_t` (bool): the shop always uses H (D) equal to
the tool number. When true, an H (D) that differs from the tool in the spindle is an error before
the run, and one used where the spindle tool is not known is "cannot verify".

`positioning_feed`: a feed in mm/min (> 0, like every machine-file feed; an inch control's
in/min times 25.4), or `"unset"`; **optional** when reading, absent = `"unset"` (the writer always
writes it). How the shop's CAM post writes rapids: the Fusion 360 Haas post writes rapids that
move more than one axis as `G1 ... F300.` (300 in/min = 7620 mm/min, its "high feed"). A G1, G2 or
G3 move that is not part of a canned cycle and whose feed is at or above this value is a
positioning move, not a cut: the machine model keeps its programmed path (a straight line or arc,
no dog-leg) but checks it like a rapid against the stock, so the cutter entering stock is
`rapid_into_stock` on its line (message "positioning feed"), the shank and holder are checked
against the stock as it was before the move, and V2's second check sees it as a rapid
(`heightmap_rapid_into_stock`). Canned-cycle feeds are always cuts (a rigid-tap feed, pitch x
rpm, can be as high). `"unset"`: every feed move is a cut and a positioning move through stock is
not reported (stated in the result's assumptions). It is a shop rule, not a controller setting:
the control does nothing different at that feed; the value comes from the post's settings in
Fusion. The shop file has 7620 as a placeholder until the post's high feed is confirmed.

**Placeholders.** `{"field", "note"}`. `field` is a path into this file (`"name"`,
`"links[2].joint.min"`, `"bodies[0].max"`, `"controller_profile.g83_clearance"`); it must name a
key that exists, and each field is listed once. Any placeholder makes every run "cannot verify":
a machine file is only for real use when its list is empty and the founder has reviewed it.

## Job file (`hsim.job/3`)

```json
{
  "schema": "hsim.job/3",
  "units": "mm",
  "description": "100 x 60 x 20 part in a 6 inch vise (optional)",
  "machine_id": "shop-haas-vmc",
  "work_offsets": {"G54": [-350.0, -200.0, -400.0], "G154 P1": [-120.5, -80.0, -410.0]},
  "length_offsets": {"1": {"geometry": 95.0, "wear": -0.02}},
  "diameter_offsets": {"1": {"geometry": 10.0, "wear": 0.0}},
  "tool_library": {
    "schema": "cam.tools/1",
    "units": "mm",
    "tools": [
      {"id": "t1", "number": 1, "description": "10 mm 3FL flat end mill",
       "cutter": {"shape": "flat", "diameter": 10.0, "flute_length": 22.0,
                  "shank_diameter": 10.0, "overall_length": 75.0},
       "holder": {"name": "CT40 ER32 collet chuck",
                  "profile": [[22.0, 0.0], [31.75, 15.0], [31.75, 35.0], [20.0, 60.0]]},
       "stick_out": 35.0, "gauge_length": 95.0}
    ]
  },
  "setup_wcs": "G54",
  "stock": {"min": [0.0, 0.0, -20.0], "max": [100.0, 60.0, 0.0]},
  "fixtures": [
    {"name": "fixed jaw", "kind": "vise_jaw", "do_not_cut": true,
     "shape": "box", "min": [-30.0, -20.0, -100.0], "max": [130.0, 0.0, -5.0]},
    {"name": "stop pin", "kind": "plate", "do_not_cut": true,
     "shape": "cylinder", "base_center": [-10, 30, -20], "axis": [0, 0, 1], "radius": 4, "length": 15}
  ],
  "subprograms": [{"number": 1000, "path": "O1000.nc"}],
  "tool_length_reference": {"kind": "table_setter", "setter_top_z": -305.0},
  "length_check_tolerance": 0.05,
  "g52_at_start": [0.0, 0.0, 0.0],
  "boring_bars": [],
  "placeholders": [{"field": "tool_length_reference.setter_top_z", "note": "not measured yet"}]
}
```

All keys are required except `description` and `boring_bars`. Arrays and objects may be empty where that makes
sense (`subprograms: []`), but the key must be there.

| Key | Content |
| --- | --- |
| `machine_id` | the `id` of the machine file this job is for; checked before the run |
| `work_offsets` | code to `[x, y, z]` in machine coordinates, as typed on the control. Codes: `G54`..`G59`, `"G154 P1"`..`"G154 P99"` (one space, no leading zeros). Kept in that canonical order |
| `length_offsets` | H register (`"1"`..`"200"`, no leading zeros) to `{"geometry", "wear"}`, each finite, abs <= 2000. The control adds them |
| `diameter_offsets` | D register to `{"geometry", "wear"}`, measured as the machine's `d_offset_measure` says |
| `tool_library` | a `cam.tools/1` document (`engine/tools/tool_library_file.h`), read by the A2 reader, with stricter hsim rules below |
| `setup_wcs` | the work offset the stock and fixtures are given in; must be in `work_offsets` |
| `stock` | box `min` < `max` in `setup_wcs` coordinates |
| `fixtures` | workholding, see below |
| `subprograms` | `{"number", "path"}`: O numbers the program calls with M98 (1..99999, unique) and the file the caller loads for each |
| `tool_length_reference` | how the H values were measured, see below. Required: hsim never assumes it |
| `length_check_tolerance` | > 0, <= 10 mm: how far H minus S (S from `tool_length_reference`) may differ from a tool's `gauge_length` (pre-run check `tool_length_mismatch`) |
| `g52_at_start` | `[x, y, z]` (mm, or inch in an inch job) or `"unset"`: the G52 shift in force on the control when the program starts. With Setting 33 HAAS a G52 shift survives power-up, RESET and M30, so a program inherits what the last one left; read it off the work offset page (usually `[0, 0, 0]`). `"unset"` makes every run "cannot verify" (`g52_at_start_unset`). A non-zero value is added to every work offset by the machine model; a program that then changes G52 or G92 is "cannot verify" at that block (the interpreter's G52/G92 arithmetic starts from zero). Stock and fixtures stay where `setup_wcs` alone puts them |
| `boring_bars` | optional: tools that are boring bars (one insert on one side), see below. Absent = none; the writer leaves the key out when there are none |
| `placeholders` | values that were not read off the control yet; may be empty. Same rules as the machine file's (`field` is a path into this file, listed once). Each is a `placeholder_data` "cannot verify" before the run. Paths into `tool_library.tools[i]` use the file's order; the writer writes tools sorted by `id`, so keep ids in T order when using indexed placeholders |

**Tool length reference.** H = S + L for every tool, where L is the tool's real gauge length
(gauge line to tip, `gauge_length`) and S depends on how the shop measures:

| `kind` | keys | S | Use when |
| --- | --- | --- | --- |
| `tool_length` | none | 0 | H is the gauge-line-to-tip length (a presetter, or lengths typed in). Work offset Z is the machine Z of part zero in gauge-point terms |
| `table_setter` | `setter_top_z` (mm, -100 000..100 000) | `setter_top_z` | Tool lengths are set by jogging each tool down to a tool setter mounted on the table and pressing TOOL OFFSET MESUR, so each H is a machine Z reading S + L; work offset Z is measured from the setter top (a Haimer 3D taster on the stock, then the difference to the setter). `setter_top_z` is the machine Z of the setter top in the spindle gauge-point frame: the machine Z a tool of zero length would read on it |

| `reference_tool` | `tool` (T number, 1..999), `gauge_length` (mm, > 0) | -`gauge_length` | The shop's scheme: a reference tool (a Haimer 3D taster, its dial at zero-zero) has H = 0, G54 Z is set with it resting on the part, and every other tool is touched off on a table setter relative to it (by macro), so H = L - `gauge_length`. `gauge_length` is the reference tool's gauge-line-to-tip length (Haimer compressed to zero-zero). The setter's height cancels out. The pre-run check also requires the reference tool's own H register (H = T) to read 0 within `length_check_tolerance`, and, if the job lists the reference tool as a tool, its `gauge_length` to match |

Keys of another kind are refused (unknown key). How Haas Setting 64 (T OFS MEAS USES WORK, ON on
the shop's control) changes what TOOL OFFSET MESUR stores is open for the `table_setter` kind
(docs/hsim/shop-haas-settings.md); the shop's H values are written by a macro under
`reference_tool`, so it does not apply there.

**Inch job files.** `"units": "inch"` lets every value be copied straight off an inch control's
screens. The reader multiplies every length in the file by exactly 25.4 once, at load: work
offsets, H and D registers, `setter_top_z`, the reference tool `gauge_length`, `length_check_tolerance`, stock, fixture shapes,
and every tool length (diameter, corner radius, tip diameter, flute, shoulder, shank, overall
length, pitch, holder profile, stick-out, gauge length). Angles (`_deg` keys) and unit vectors
(`axis`) are unchanged. Bounds (100 000 mm, 2000 mm for registers) apply after conversion. The
embedded `tool_library` must say `"units": "inch"` too (mixed units are refused), and may not
carry `cutting` data (its inch meaning is not defined). In memory everything is mm; the writer
always writes mm.

**Tools.** On top of the `cam.tools/1` rules, every tool must give, explicitly:
`number` (the T number, 1..999, unique in the job), `cutter.flute_length` (> 0; non-flute contact
depends on it), `cutter.shank_diameter` (> 0), `cutter.overall_length` (> 0, >= flute length),
`stick_out` (> 0, <= overall length), `gauge_length` (>= stick-out), and `holder` with a non-empty
profile. `cam.tools/1` would default these; hsim does not. `length_offset` and
`diameter_offset` in a tool entry are what the CAM expected; the registers the program actually
uses come from its H and D words and the tables above.

**Boring bars.** A boring bar cuts with one insert on one side of the bar. hsim models every
other tool as a solid of revolution; for a boring bar that is right only while the spindle
turns. Each entry of `boring_bars` names a tool of `tool_library` and describes its cutting end:

```json
"boring_bars": [
  {"tool": 1, "bar_diameter": 6.0, "insert_reach": 5.0, "insert_width": 3.0, "insert_height": 3.0,
   "insert_direction_deg": "unset"}
]
```

| Key | Content |
| --- | --- |
| `tool` | T number, in `tool_library`, listed once |
| `bar_diameter` | > 0, <= 2 x `insert_reach`: the round bar (concentric with the spindle) from the tip up to `cutter.flute_length` |
| `insert_reach` | > 0: from the spindle axis to the insert's cutting edge (half the bore it cuts). The tool's `cutter.diameter` must be exactly 2 x `insert_reach` (within 1e-6 mm): its revolved flutes are the circle the insert sweeps |
| `insert_width` | > 0, < 2 x `insert_reach`: insert size across the direction it points |
| `insert_height` | > 0, <= `cutter.flute_length`: insert size along the spindle axis, from the tip up |
| `insert_direction_deg` | -360..360 or `"unset"`: the direction from the spindle axis to the cutting edge when the spindle is oriented (M19, and the oriented stop of G76/G77), in the program XY plane, degrees from +X toward +Y (0 = +X, 90 = +Y). It depends on the control's spindle orient position and on how the bar is clamped in its holder; for G76/G77 it should point opposite the Setting 27 shift (`x_minus` -> 0) |

The four lengths are scaled in inch job files like every other length; the direction never is.
The machine model (V4, `engine/sim/machine/machine_sim.h`, "Boring bars") uses the revolved
flutes while the spindle turns, the bar plus the insert (a prism from the spindle axis out to the
`insert_reach` circle, `insert_width` across, `insert_height` high) while it is oriented, and
reports "cannot verify" where the spindle is stopped and the direction is not known
(`"unset"`, or stopped by M05 / G86 / M06 without M19) and the circle the insert can reach
touches something. `"unset"` therefore does not block a run; only the motions that need the
direction are "cannot verify". The shop's direction is not known yet: leave it `"unset"` until
the machinist has looked at an oriented bar on the machine. Listing the field in `placeholders`
instead makes every run "cannot verify".

**Fixtures.** Vise jaws, vise bodies, parallels, clamps, plates, and table areas, placed in
`setup_wcs` coordinates. `kind`: `vise_jaw`, `vise_body`, `parallel`, `clamp`, `plate`, `table`.
`do_not_cut` must be present and `true`: any contact with a fixture, flutes included, is a fixture
contact. (Cuttable fixtures such as soft jaws are not modelled; `false` is refused.) `shape` is
`box` or `cylinder` with the keys of machine bodies; STL is not accepted for fixtures in version 1.
`name` is unique.

## Coordinates (Haas convention, to be confirmed on the shop's control)

Work offset values are machine coordinates. With G43 H active the control puts the gauge line at
`machine Z = work.z + H + Z`; `machine X = work.x + X`, `machine Y = work.y + Y`. The real tool
hangs its real gauge length L below the gauge line. With H = S + L (see "Tool length
reference"), the real tip is at `work.z + S + Z` in gauge-point terms, so **part zero is at
machine (work.x, work.y, work.z + S)** for every work offset, and stock and fixtures are placed
there. For `tool_length` (S = 0) this is the familiar "tip at program Z". A wrong H moves the
real tip by H - S - L, which the tool length check reports and the machine model sweeps.

## Pre-run checks (`prerunCheck`)

Run before every simulation, over the setup and the T, H, D, and work offset words of the
program and its subprograms (`scanProgramUsage`), plus its M06 tool changes and spindle starts.
Each issue is an error, "cannot verify", or a warning; a run may be called verified only when
there are none (a warning blocks "verified" too).

| Kind | Severity | When |
| --- | --- | --- |
| `machine_invalid` | error | `validate()` fails, no kinematics, or a body has no mesh (STL not loaded) |
| `machine_mismatch` | error | `machine_id` is not the machine file's `id` |
| `placeholder_data` | cannot verify | one per placeholder in the machine file and in the job file |
| `unsupported_profile` | cannot verify | reserved: no profile value is refused before the run today (an inch control is modelled; a comp style the interpreter does not model is refused at the G41/G42 line) |
| `unsupported_controller` | cannot verify | version 3: the machine file's `controller` has no dialect hsim implements (`implementedDialects()`; only `haas`, which means the Haas classic profile). The message names the controller and the implemented dialects (setup issue, line 0) |
| `controller_profile` | cannot verify | version 4: the named controller profile did not load or compile with the file's `controller_settings`: "controller profile '<path>' did not load: <reason>", the reason being that the caller did not attach it, its text does not read, its `id` is another, or a setting is missing, extra, of the wrong type or out of range (named `controller_settings.<name>`). Replaces RFC 0010 card V19's "refuse every controller but haas" (setup issue, line 0) |
| `format_version` | cannot verify | a version 3 Haas machine file with rotary joints: "rotary machine needs hsim.machine/4" (setup issue, line 0) |
| `cycle_not_in_dialect` | cannot verify | version 3: one per `capabilities.cycles` entry the Haas classic dialect does not implement (exact name). Version 4: the first entry that is not a canned cycle of the profile (`controller::checkPostCycles`). Setup issue, line 0. Not checked when the controller is `unsupported_controller` or the profile did not load |
| `register_not_in_profile` | error / cannot verify | a job `work_offsets` name that is not in the profile's `registers.work_offsets`, or a `length_offsets` / `diameter_offsets` register outside its `registers.h` / `registers.d` range (error); the profile leaves that register list unset, so the job's entries cannot be checked (cannot verify, once per list). Checked against the dialect the machine file means (a version 3 job on a Haas profile always passes). Setup issue, line 0 |
| `tool_number_out_of_range` | error | a job tool number above the machine's `tool_capacity` |
| `flute_length_missing` | error | a tool with no flute length (setups built in code) |
| `tool_geometry_missing` | error | a tool without shank, overall length, stick-out, gauge length, or holder profile |
| `work_offset_outside_travel` | error | a work offset's X or Y outside travel; or, for every work offset the program uses (the profile's power-up work offset if it names none: G54 on the Haas classic control; every work offset of the job when the profile leaves it unset) and every H it uses, the gauge line at program Z0 outside Z travel. Reported on the line where the program first selects that work offset (X/Y), or where the offset and the H are first both in effect (Z: the later of the two lines in one program, else the H line); line 0 when the program never names the offset |
| `tool_length_mismatch` | error / cannot verify | for each H used with spindle tool T (once per pair, on its first line): H geometry + wear - S differs from T's `gauge_length` by more than `length_check_tolerance`; the message gives both numbers and which way the tip is off / the spindle tool is not known at that line |
| `unknown_tool` | error | a T word with no tool in the job |
| `missing_length_offset` | error | an H word whose register is not set or is zero (geometry + wear) |
| `missing_diameter_offset` | error | a D word whose register is not set or is zero |
| `length_offset_not_tool` | error / cannot verify | shop rule on: H differs from the tool in the spindle / spindle tool not known at that line |
| `diameter_offset_not_tool` | error / cannot verify | the same for D |
| `missing_work_offset` | error | a work offset the program uses is not in the job |
| `program_scan` | cannot verify | a line the scan cannot read: macro syntax, G154 without P, a non-integer work offset code (G54.1), broken comments. G10 is modelled (the machine model applies offset changes) and G110-G129 count as G154 P1-P20 |
| `g52_at_start_unset` | cannot verify | the job's `g52_at_start` is `"unset"` (setup issue, line 0) |
| `reference_tool_in_spindle` | error / cannot verify / warning | `tool_length_reference` kind `reference_tool` only. Error: a block starts the spindle (M03, M04, or a cycle that turns it: G74, G84, G76, G77) while the reference tool (a probe or indicator such as a Haimer) is in the spindle, on that block. Cannot verify: a block starts the spindle where the scan does not know the spindle tool (no M06 before it in its text, after an M97/M98 call, or in a subprogram): it may be the reference tool, left in by the last program or loaded in a call. Warning: an M06 loads the reference tool and the spindle is not started before the next tool change, on the M06 block (probing and indicating are legitimate, but hsim does not model them). The machine model (V4) also reports `reference_tool_in_spindle` (error) on the first motion with the spindle on, or the M03/M04 block between motions in plain file order, while the tool it follows (through subprogram calls) is the reference tool |
| `spindle_speed_above_max` | error | an S word above the machine file's `max_spindle_rpm`, on that block (founder decision: an error, not a warning; the control would not run the speed the program asks for). Every S word of the main program and its subprograms is checked, whether or not it runs |

The scan tracks the spindle tool by file order (T ... M6; an M06 acts before an M03 / M04 or a
cycle in the same block). It is unknown at the start of each text, after M30, M2, or M99
(later blocks run only from calls), and after every M97 / M98 block (the call may change the
tool).

## Simulation inputs (`buildSimulationInputs`)

Builds `InterpOptions`: its dialect is, for a version 3 machine file, the Haas classic controller
profile (`controllers/haas_classic.controller.json`) compiled with the file's `controller_profile`
values (`engine/sim/setup/v3_dialect.h`; RFC 0011 card C4), and for a version 4 file the profile it
names (attached by the caller) compiled with its `controller_settings` (`machineDialect()`; an
error there is returned as "controller profile '<path>' did not load: ..."), so every setting the interpreter reads (units,
peck clearances, arc tolerance, block delete position (`"either"` is refused, see `block_delete`),
nesting limit, comp, dwell P units, Setting 27, Setting 33, G154, M01, G28, G53, G12/G13, G72) comes
from the profile; a value the profile does not accept is an error naming the key. Values stay in
mm. Also the D table (geometry + wear per register), the subprogram texts the caller loaded
(exactly those listed in the job), and the tool assembly for every T number. `allowMachineCoordinateMoves` (G53) and
`allowOffsetChanges` (G10, G52, G92) are always true: the machine model (V4,
`engine/sim/machine/machine_sim.h`) places G53 moves and applies every offset change. A version 4
file's `rotary` and `rapid_path` become `InterpOptions::rotaryAxes` and `rapidPath`.

## Block delete `"either"`: two runs

With `block_delete: "either"` the product pipeline (`app/core_api/web/hsim_api.cc`, and
`runToday` in `tests/hsim`) first scans every text that will run for block-delete lines
(`ProgramUsage::blockDeleteLines`). `blockDeleteRuns` then gives the runs: `{on, off}` (always in
this order) when there is one, `{both}` when there is none. Each run is the whole pipeline (pre-run
checks, interpreter, cycle time, V4) on `withBlockDelete(setup, run)`. The result (C API revision
4, `hsim_api.h`):

- `status` is the worst of the runs: "verified" only when both runs verify;
- every issue has `blockDelete`: `"on"` or `"off"` when found in that run only, `"both"` when the
  same issue (stage, kind, severity, program, line, message) is found in both runs, or for the
  one run of a program without `/` lines; input issues are `"both"`;
- `blockDelete.runs` lists each run with its status, motion counts and cycle time;
- the playback, scene, stock, `cycleTime` and issue places are those of one run, the switch OFF
  run by default (every block of the file runs, so every line is in the playback); the app's
  "Block delete" control shows the ON run instead (`hsim_set_block_delete_shown`). An issue found
  only in the other run is listed without a place.

A fixed switch (`true` / `false`) is one run, as before, and its issues carry no `blockDelete`.
Checking twice doubles the time only for programs with `/` lines.

## Interpreter refusals that no machine-file key changes

Besides the keys above, the interpreter refuses ("cannot verify", at the line) program forms
whose reading on the classic Haas is not documented (`engine/sim/interp/gcode_interpreter.h`):

- A length word without a decimal point (`X1`, `I-1`, `R2`, `Q1`; X Y Z I J K R Q). The control
  reads it in the least increment (`X1` = 0.0001 in), not in whole units. `X0` is accepted.
  Fusion posts always write the decimal point. G M N O T S H D L P are unaffected; an integer F
  only warns (Setting 77).
- Two different codes of one modal group in one block (`G1 G0`, `G90 G91`, `G54 G55`,
  `G41 G42`, `G98 G99`, ...). `G80 G00` / `G80 G01` (cancel, then the new motion) is allowed.
- A canned cycle hole that starts with the tool below R (G77 excepted): whether the control
  moves XY first or rises to R first is not documented.
- In cutter compensation, more consecutive blocks without XY motion than
  `comp_max_non_plane_blocks`: Z-only moves and blocks that move nothing (M08, G04, S/F only)
  both count.

Fixed, not a key: Setting 28 ON (a canned-cycle block without X/Y drills at the current
position), the shop's value ([shop-haas-settings.md](../hsim/shop-haas-settings.md)). A control
with Setting 28 OFF needs a key before hsim can check its programs.

## Template for the shop

`fixtures/hsim/jobs/shop_template.job.json` is an inch job for `shop-haas-vmc` with the
Haimer as reference tool T1 (`reference_tool`), a vise, and two tools (T2, T3), every value marked in `placeholders` (`g52_at_start` is
`"unset"` until read off the control). Copy it per job, replace
each value with what the control shows, and delete its placeholder entry.

**Offset pages in the browser app.** The app's "Offset pages" dialog (`app/web/offset_page.js`,
`offset_page_view.js`) shows the job's `length_offsets`, `diameter_offsets`, `work_offsets` and
`g52_at_start` as the control's TOOL OFFSET page (rows 1..`tool_capacity` of the loaded machine:
H geometry, H wear, D geometry, D wear) and WORK ZERO OFFSET page (G52, G54..G59), for typing them
in from photos, in the job's units (inch: up to 4 decimals). A blank cell is not zero: a row is
written only when all its cells are filled (a partly filled row, or a cell that is not a number,
is an error and nothing is written); a blank row is left out of the file (G52 blank: `"unset"`).
A value listed in `placeholders` starts blank with the file's guess as a hint; typing its row
removes the placeholder entries for that row (`length_offsets.2`, `work_offsets.G54`, ... and
entries inside it), while a placeholder row left blank keeps its value and its entry. Copy the
whole TOOL OFFSET page, tools of other jobs included (see "Tools from other jobs" above). Rows
show L = H - S and, for job tools, the difference to `gauge_length` against
`length_check_tolerance`, a non-zero H on the reference tool, and a job tool whose H row is blank
(hints only; the pre-run checks decide). Rows can be pasted (`<tool> <Hgeo> <Hwear> <Dgeo> <Dwear>`
or `G54 <x> <y> <z>`). Registers are written in numeric order, work offsets G54..G59 first; a file
loaded and written unchanged is returned byte for byte. The edited job is read by the engine
(`hsim_validate_setup`) before it is downloaded or used.
