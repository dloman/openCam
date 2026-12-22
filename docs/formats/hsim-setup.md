# hsim setup files: `hsim.machine/1` and `hsim.job/1`

Status: version 1, written for task V7 (decisions 0007 and 0009). Reader and writer:
`engine/sim/setup/hsim_setup.h`; pre-run checks and simulation inputs:
`engine/sim/setup/prerun_check.h`. Examples: `fixtures/hsim/`.

hsim needs everything the control knows that the program does not say. It comes in two files:

| File | One per | Holds |
| --- | --- | --- |
| machine file, `hsim.machine/1` | machine | kinematics and travel (RFC 0007 `MachineDefinition`), machine bodies, controller profile, shop rules, placeholder markers |
| job file, `hsim.job/1` | job | work offsets, H and D tables, the tools in the machine, stock, workholding, subprogram files |

## Common rules

- JSON, UTF-8, RFC 8259. Duplicate keys are an error.
- **Strict.** Unknown keys, missing required keys, wrong types, non-finite numbers, and values
  out of range are errors that name the field (`job: tool_library.tools[0].cutter.flute_length:
  missing (required: non-flute contact depends on it)`). There are no silent defaults for
  anything that decides where the tool or the machine goes. This is decision 0009 rule 1 (fail
  closed) applied to input.
- `"units"` must be `"mm"`. Lengths are mm, feeds mm/min. Angles are degrees, only in keys that
  end in `_deg` (or `_deg_per_min` for rates); the reader converts them to radians.
- Every coordinate and length is bounded by 100 000 mm in magnitude; other bounds are given
  below.
- The readers do no file I/O. Files the setup refers to (STL meshes, subprograms) are read by the
  caller (browser or native shell) and handed over; paths are relative to the file that names
  them.
- The writers are deterministic (fixed key order, shortest round-trip numbers), so a file written
  by openCam can be diffed. Reading what was written gives the same setup back, except angles,
  which pass through degrees and come back within 1e-12.

### Version rules

- `schema` names the format and its version: `hsim.machine/1`, `hsim.job/1`.
- Readers accept only the versions they know and refuse every other one (`kUnsupported`). A file
  is never read "mostly".
- Because readers reject unknown keys, **any** change to a format (new key, new allowed value,
  changed meaning or unit) is a new version number. A reader may accept several versions; a
  writer writes the newest.
- Changing the meaning of a key without a new version is never allowed.

## Machine file (`hsim.machine/1`)

```json
{
  "schema": "hsim.machine/1",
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
    "g73_retract": 0.5,
    "g83_clearance": 1.0,
    "arc_radius_tolerance": 0.002,
    "block_delete": true,
    "max_subprogram_nesting": 4,
    "comp_max_non_plane_blocks": 1,
    "dwell_p_without_decimal": "milliseconds"
  },
  "shop_rules": {"h_must_match_t": true, "d_must_match_t": true},
  "placeholders": [{"field": "links[1].joint.min", "note": "Y travel not measured yet"}]
}
```

All keys are required except `description` and `tool_change_position`.

| Key | Content |
| --- | --- |
| `id` | non-empty; job files name it in `machine_id` |
| `name` | non-empty; `MachineDefinition::name` |
| `controller` | `fanuc`, `haas`, `linuxcnc`, `grbl`, `siemens`, `heidenhain` |
| `max_spindle_rpm` | > 0, <= 100 000 |
| `tool_capacity` | integer 1..999; pockets in the tool changer |
| `capabilities` | as `MachineCapabilities`; `cycles` are G codes as strings; `max_arc_sweep_deg` 0..360, 0 = no limit |
| `links` | the RFC 0007 link tree, at least one link, definition order. See below |
| `spindle` | `link` (non-empty), `gauge_point` (machine frame at home), `tool_direction` (unit) |
| `workpiece_link` | link that carries fixtures, stock, and part |
| `kinematic_type` | `unspecified`, `three_axis`, `four_axis_table`, `table_table`, `head_head`, `head_table` |
| `tool_change_position` | optional machine X/Y/Z of a tool change |
| `bodies` | machine solids, definition order. See below |
| `controller_profile` | see below |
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

**Controller profile.** Settings from the control's settings pages that the program text does
not show. All keys required. Values the shop has not confirmed are `"unset"` where the key
allows it; the interpreter then refuses the codes that depend on them ("cannot verify").

| Key | Values | Meaning, interpreter option |
| --- | --- | --- |
| `control` | text | control generation and software version |
| `power_up_units` | `mm`, `inch` | Setting 9 (dimensioning). `inch`: the program starts in inch, G20 is accepted and G21 is "cannot verify"; `mm`: the reverse. `InterpOptions::controlInInch`. Every number in the files stays in mm: convert values read off an inch control (x 25.4) |
| `d_offset_measure` | `unset`, `radius`, `diameter` | Setting 40; `InterpOptions::dOffsetMeasure` |
| `comp_startup` | `unset`, `type_a`, `type_b` | Setting 43 (cutter comp type), the start-up types of `cutter_comp.h`; `InterpOptions::compStartup` |
| `comp_style` | `unset`, `fanuc`, `yasnac` | Setting 58. The comp geometry is Fanuc-style: any value but `fanuc` leaves G41/G42 refused |
| `g73_retract` | > 0, <= 50 | G73 retract after each peck (Setting 22); `chipBreakRetract` |
| `g83_clearance` | > 0, <= 50 | G83 rapid back down to this distance above the last depth; `peckClearance` |
| `g83_retract_above_r` | >= 0, <= 50 | Setting 52: each G83 chip-clearing retract goes this far above R; `peckRetractAboveR` |
| `arc_radius_tolerance` | > 0, <= 1 | arc end-point mismatch allowed before the alarm; `arcRadiusTolerance` |
| `block_delete` | bool | block delete switch as the shop runs; `blockDelete` |
| `max_subprogram_nesting` | integer 1..20 | M97/M98 nesting limit; `maxSubprogramNesting` |
| `comp_max_non_plane_blocks` | integer 0..10 | blocks without XY motion allowed in comp; `compMaxNonPlaneBlocks` |
| `dwell_p_without_decimal` | `unset`, `milliseconds`, `seconds` | how G04/G82 P without a decimal point is read (for cycle time, V8; not used by the interpreter today) |

The setting numbers are the founder's to confirm against the shop's control generation.

**Shop rules.** `h_must_match_t` and `d_must_match_t` (bool): the shop always uses H (D) equal to
the tool number. When true, an H (D) that differs from the tool in the spindle is an error before
the run, and one used where the spindle tool is not known is "cannot verify".

**Placeholders.** `{"field", "note"}`. `field` is a path into this file (`"name"`,
`"links[2].joint.min"`, `"bodies[0].max"`, `"controller_profile.g83_clearance"`); it must name a
key that exists, and each field is listed once. Any placeholder makes every run "cannot verify":
a machine file is only for real use when its list is empty and the founder has reviewed it.

## Job file (`hsim.job/1`)

```json
{
  "schema": "hsim.job/1",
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
  "subprograms": [{"number": 1000, "path": "O1000.nc"}]
}
```

All keys are required except `description`. Arrays and objects may be empty where that makes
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

**Tools.** On top of the `cam.tools/1` rules, every tool must give, explicitly:
`number` (the T number, 1..999, unique in the job), `cutter.flute_length` (> 0; non-flute contact
depends on it), `cutter.shank_diameter` (> 0), `cutter.overall_length` (> 0, >= flute length),
`stick_out` (> 0, <= overall length), `gauge_length` (>= stick-out), and `holder` with a non-empty
profile. `cam.tools/1` would default these; hsim does not. `length_offset` and
`diameter_offset` in a tool entry are what the CAM expected; the registers the program actually
uses come from its H and D words and the tables above.

**Fixtures.** Vise jaws, vise bodies, parallels, clamps, plates, and table areas, placed in
`setup_wcs` coordinates. `kind`: `vise_jaw`, `vise_body`, `parallel`, `clamp`, `plate`, `table`.
`do_not_cut` must be present and `true`: any contact with a fixture, flutes included, is a fixture
contact. (Cuttable fixtures such as soft jaws are not modelled; `false` is refused.) `shape` is
`box` or `cylinder` with the keys of machine bodies; STL is not accepted for fixtures in version 1.
`name` is unique.

## Coordinates (Haas convention, to be confirmed on the shop's control)

Work offset values are machine coordinates. With G43 H active the gauge line sits at
`machine Z = work.z + H + Z` and the tool tip at program `Z`; `machine X = work.x + X`,
`machine Y = work.y + Y`. The formula holds whether the shop measures H as a positive gauge
length (with a negative work Z) or as the negative machine Z of the tool tip at a reference
surface (with a small work Z).

## Pre-run checks (`prerunCheck`)

Run before every simulation, over the setup and the T, H, D, and work offset words of the
program and its subprograms (`scanProgramUsage`). Each issue is an error or "cannot verify"; a run
may be called verified only when there are none.

| Kind | Severity | When |
| --- | --- | --- |
| `machine_invalid` | error | `validate()` fails, no kinematics, or a body has no mesh (STL not loaded) |
| `machine_mismatch` | error | `machine_id` is not the machine file's `id` |
| `placeholder_data` | cannot verify | one per placeholder in the machine file |
| `unsupported_profile` | cannot verify | reserved: no profile value is refused before the run today (an inch control is modelled; a comp style the interpreter does not model is refused at the G41/G42 line) |
| `tool_number_out_of_range` | error | a job tool number above the machine's `tool_capacity` |
| `flute_length_missing` | error | a tool with no flute length (setups built in code) |
| `tool_geometry_missing` | error | a tool without shank, overall length, stick-out, gauge length, or holder profile |
| `work_offset_outside_travel` | error | a work offset's X or Y outside travel; or, for every work offset the program uses (G54 if it names none) and every H it uses, the gauge line at program Z0 outside Z travel |
| `unknown_tool` | error | a T word with no tool in the job |
| `missing_length_offset` | error | an H word whose register is not set or is zero (geometry + wear) |
| `missing_diameter_offset` | error | a D word whose register is not set or is zero |
| `length_offset_not_tool` | error / cannot verify | shop rule on: H differs from the tool in the spindle / spindle tool not known at that line |
| `diameter_offset_not_tool` | error / cannot verify | the same for D |
| `missing_work_offset` | error | a work offset the program uses is not in the job |
| `program_scan` | cannot verify | a line the scan cannot read: macro syntax, G10, G154 without P, G110-G129, broken comments |

The scan tracks the spindle tool by file order (T ... M6). It is unknown at the start of each
text and after M30, M2, or M99 (later blocks run only from calls).

## Simulation inputs (`buildSimulationInputs`)

Builds `InterpOptions` from the controller profile (peck clearance, chip-break retract, arc
tolerance, block delete, nesting limit, D measure, comp start-up, non-plane block limit), the D
table (geometry + wear per register), and the subprogram texts the caller loaded (exactly those
listed in the job), plus the tool assembly for every T number. On an inch control it sets `controlInInch`; values stay in mm.
