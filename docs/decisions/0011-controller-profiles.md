# 0011 Controller profiles: the G-code dialect as data

Status: accepted (by the founder 2026-12-23; see Decision). Date: 2026-12-23. Author: Claude (for the founder).

Builds on 0009 (Haas web simulator), 0010 (five-axis hsim). The full list of what is hardcoded
today, with file and line numbers, is
[docs/hsim/haas-hardcoding-inventory.md](../hsim/haas-hardcoding-inventory.md). This RFC is the
plan to remove it.

Format rule (founder, 2026-12-23: stay formal). Every format change is a new version, as
`docs/formats/hsim-setup.md` "Version rules" already requires. Older versions keep loading
unchanged, existing files get a migration plan, and the Haas results stay byte-identical. Unknown
keys stay errors, and `"unset"` still means cannot verify.

## Problem

Founder rule (2026-12-23): all simulator work must be as generic as possible, with
machine-specific configuration. Nothing may be hardcoded for the Haas or for the InfiMaker K1.

Today the machine and job files are generic, but the interpreter is not. Which G and M codes
exist, what each one does, the modal groups, the letters a block may hold, the decimal-point
rule, the power-up modes and the work-offset names are all written into
`engine/sim/interp/gcode_interpreter.cc` as a "Haas dialect". Some of the same knowledge is copied
into the pre-run scanner, the machine model's line reader and the cycle-time event reader.
Setting numbers ("Setting 40") appear in code, enums and messages. The machine file's
`controller` key is read but never checked, so a K1 file would run through the Haas dialect
(RFC 0010, Problem 5).

The two machines are very different. One is a 1997 Haas classic control (software 9.24F, inch,
Fanuc-style codes, Haas extensions such as G12/G13, G150, G187, M97 and DPRNT). The other is a
desktop table-table 5-axis K1 whose controller and dialect are unknown ("standard G-code"). More
machines will follow. A K1 program must never be checked with Haas meanings just because the codes
look the same.

## Proposal

### 1. A controller profile is a data file

There is a new file, `hsim.controller/1` (JSON, the same strict reader rules as the machine file:
duplicate keys and unknown keys are refused). The machine file names its profile. The profile
maps every code the control accepts to a **behaviour** from a fixed catalogue implemented in the
engine (section 2). Any code that is not in the profile is refused with "not in controller profile
'<id>' (cannot verify)".

Two layers, because they change at different rates:

| Layer | Where | Holds | Shared by |
|---|---|---|---|
| dialect | `controllers/<id>.controller.json` | codes to behaviours, modal groups, letters, lexical rules, power-up modes, register names and ranges, the **declarations** of the settings | every machine with that control generation and software |
| settings | machine file, `controller_settings` (today's `controller_profile`, renamed) | the **values** of the declared settings, read off this machine's settings pages | one machine |

**Versions.**
- The profile format starts at `hsim.controller/1`, with the same version rules as the machine
  file: any change to it is a new version, and readers refuse versions they do not know.
- In `hsim.machine/4`, the machine file's `controller` key (a family enum) is replaced by
  `"controller_profile": {"path": "controllers/haas_classic_9x.controller.json", "id":
  "haas-classic-mill-9x"}`. The path is relative to the machine file, and the `id` must match the
  loaded file. The caller loads the file, as it loads STL bodies today.
- In `hsim.machine/4`, `controller_settings` replaces `controller_profile`. Its allowed keys are
  exactly the ones the profile declares. A missing key, an extra key, or a value of the wrong type
  is an error that names the field.
- `hsim.job/4`: `work_offsets` keys and the H/D register ranges are checked against the profile's
  `registers` (today G54..G59, "G154 P1".."P99" and 1..200 are fixed in the reader).

**One /4 with RFC 0010.** RFC 0010 already plans `hsim.machine/4` and `hsim.job/4` for rotary
keys. Both RFCs should land in that **one** /4: one new version, not two. If 0010's /4 ships
first, the controller-profile changes become /5, with the same rules.

**Version 3 keeps loading.** A version 3 file was always interpreted with the Haas dialect, and
its `controller_profile` keys are exactly the Haas settings. So the reader gives version 3 a
defined meaning:
- The file is read with today's v3 reader, unchanged.
- It is bound to the shipped Haas classic profile (`haas-classic-mill-9x`), and its
  `controller_profile` values become that profile's settings.
- That binding is part of the version 3 format definition, written in the format doc. It is not
  engine code: the engine sees only the profile.
- A version 3 file whose `controller` is not `"haas"` is cannot verify ("hsim.machine/3 means the
  Haas classic dialect; this file says '<family>'; convert it to /4 with a controller profile").
  That closes RFC 0010's Problem 5 for old files.
- Version 3 job files load as today, with the Haas register names.
- The v3 reader is kept, with its own tests, until the founder retires the version.

`engine/types/machine.h` keeps `ControllerFamily` (posts use it, RFC 0007). hsim stops reading it
(see section 6).

**Behaviour parameters** are either literals in the dialect (`"retract": "to_r"`) or references to
a setting (`{"setting": "g83_clearance"}`). If a referenced setting is `"unset"`, the code is
refused on its line ("needs machine setting"), as today. A code can also be listed as
`"behaviour": "unset"`: the control has the code, but its meaning is not confirmed yet. That code
is cannot verify, with a message that says so. That is the K1 skeleton's normal state.

**Known refusals** are listed as `{"behaviour": "refuse", "reason": "..."}` (G47, G65, G87, ...).
They keep today's specific messages. An unlisted code gets the generic message.

### 2. Behaviour catalogue (engine-implemented, fixed)

Every entry below exists in the code today unless it is marked *new* (RFC 0010 work) or
*refused*. Names are stable identifiers. Parameters are the values the profile supplies, and
**S** marks a parameter that is normally a setting reference.

**Lexical and block rules** (profile `lexical`, not per code)
- comments: `parentheses`, `semicolon_to_end`. Program delimiter line `%`.
- block delete: `leading_slash` (the only form modelled; a slash elsewhere is refused). Switch: **S** `block_delete` (`true`/`false`/`"either"`).
- letters the control reads (today `GMNOTSFHDLXYZIJKRQP` plus the machine's rotary addresses).
- length word without a decimal point: `refuse` (today's Haas rule), `whole_units` *new*, `least_increment` with an increment *new*. Rotary words follow their own rule.
- G codes with a fraction (G43.4): allowed only if the profile lists them.
- M codes per block (1 today), and when M codes act: `after_motion` (today, Haas [WB p.19]) or per code *new*.
- same-modal-group conflict: `refuse`, with listed exceptions (today `G80 G0`, `G80 G1`).
- integer F warning text (today "Haas Setting 77"): the setting label comes from the profile.
- serial output statement: keyword (`DPRNT`), form `plain_text_only`. Assumed: it does not wait (machinist question 8).

**Power-up modes** (profile `power_up`): motion (G0), plane (G17), distance (G90), feed mode (G94),
cycle return (G98), work offset (G54), units (**S** `power_up_units`). Today these are member
initialisers in the interpreter, plus "Haas power-up offset is G54" in the pre-run check.

**Motion**: `motion.rapid`, `motion.linear`, `motion.arc` (`direction`: cw/ccw; `centre`:
`ijk_incremental`; `r_word`: allowed, negative R above 180 degrees; `normal_word`: refuse; **S**
`arc_radius_tolerance`), `motion.cycle_cancel`, `dwell` (P word; **S** `dwell_p_units`).

**Plane, units, distance, feed mode**: `plane.xy|xz|yz`; `units.inch|mm` (mismatch with the
power-up units: cannot verify); `distance.absolute|incremental` (`modal`: true; Setting 29 OFF);
`feed.per_minute` (**S** `rotary_feed_g94`, RFC 0010), `feed.inverse_time` *new*, `feed.per_rev`
*refused*.

**Work offsets and coordinates**
- `wcs.select` (`register`: a fixed name, e.g. G54 to `"G54"`).
- `wcs.select_indexed` (`word`: P, range 1..99, register name pattern `"G154 P{n}"`; **S** `enabled`, today `g154_selects_work_offset`).
- `wcs.alias_range` (G110-G129 to `"G154 P1"`..`"P20"`).
- `machine_coords` (G53: non-modal; `rapid_only`; refused in G91; **S** `ignores_length_offset`).
- `home.reference_return` (G28: through the intermediate point, then to machine zero; **S** `length_offset_after`: cancels/keeps).
- `offset.program_set` (G10, with an L table: L2 to work offsets P1..P6, L20 to the indexed bank, L10/L11/L12/L13 to H/H wear/D/D wear).
- `offset.local_shift` (G52; `style` **S**: only `persistent_through_reset` is modelled, today `coordinate_system: haas`).
- `offset.coordinate_set` (G92; same style setting).
- `wcs.dynamic_on|off` *new* (RFC 0010 M2, G254/G255-like).
- `plane.tilted_on|off` *new*, only if a K1 post needs it.
- Register names and ranges (H/D 1..200, T 1..999, the work-offset list and its canonical order) come from the profile. The job reader validates `work_offsets` keys against them.

**Tool length**: `length.positive` (G43; H required, H only with G43), `length.cancel` (G49),
`length.negative` *refused*, `length.at_tool_change` *new* (**S**, RFC 0010 `tool_length_at_m6`),
`tcpc.on|off` *new* (RFC 0010 M3).

**Cutter radius compensation**: `comp.left|right|cancel` (G17 only; start-up and cancel on G0/G1
XY moves; **S** `d_offset_measure`, `comp_startup` A/B, `comp_style` (only Fanuc geometry is
modelled), `comp_max_non_plane_blocks`).

**Canned cycles** (all `cycle.*` share the cycle state, the R/Z words, L0/L1, G17 only, refused in
G91, and "block without X/Y drills here" with `block_without_xy`: `drills` (today fixed Setting 28
ON) or `refuse`):
- `cycle.drill` (G81), `cycle.drill_dwell` (G82), `cycle.ream` (G85: feed out), `cycle.bore_dwell` (G89).
- `cycle.bore_stop` (G86: spindle stop, rapid out; assumed: restart at the retract level).
- `cycle.peck_chip_break` (G73: Q or I/J/K; **S** `retract`).
- `cycle.peck_full_retract` (G83: Q or I/J/K; **S** `reapproach_clearance`, **S** `retract_above_r`).
- `cycle.tap_rigid` (`hand`: right G84 / left G74; reverses the spindle; assumed: forward again after).
- `cycle.fine_bore` (G76: oriented stop, shift by Q in **S** `shift_direction`, or by I/J).
- `cycle.back_bore` (G77: G98 only).
- `cycle.return_initial` (G98), `cycle.return_r` (G99).
- `cycle.bore_manual_retract` *refused* (G87, G88).

**Patterns and pockets**: `pattern.bolt_circle` (G70), `pattern.bolt_arc` (G71),
`pattern.bolt_line` (G72; **S** `first_hole`, not in today's settings, so G72 is always refused in
the pipeline), `pocket.circular` (`direction` cw G12 / ccw G13; I-only; **S** `path`, today
`circular_pocket_path`).

**Program flow and subprograms**: `program.stop` (M0), `program.optional_stop` (M1; **S**
`switch`), `program.end` (M2, M30), `call.local_label` (M97 P, L repeats), `call.program` (M98 P,
L repeats, O header must match), `call.return` (M99; M99 P and M99 in the main program refused),
and **S** `max_nesting` (one limit shared by both calls). Assumed: M0/M1/M6 stop the spindle and
all coolant (`stops_spindle_and_coolant` per code).

**Spindle, coolant, tool**: `spindle.cw|ccw|stop|orient` (M3/M4/M5/M19); `coolant.flood_on|off`,
`coolant.through_spindle_on|off` (M8/M9/M88/M89; `off_stops`: which coolants an off code stops,
today M9 does not stop through-spindle coolant); `tool.change` (M6: must be alone in its block;
**S** `skip_same_tool`; T preselect); `tool.select` (T word).

**Notes that do not change the path**: `lookahead.limit` (G103 P0..P15),
`smoothing.note` (G187 P1-P3; P required; corner rounding not modelled on any profile),
`serial.output` (DPRNT). Message stops such as `#3006`: *refused* (macro variable).

**Not in the catalogue (refused on every profile)**: scaling, 2D rotation, mirror, macros and
`#` variables, G65 calls, probing, polar coordinates, unidirectional positioning (G60),
engraving (G47), turning.

### 3. Worked example: the shop's Haas classic profile (sketch)

This is abbreviated. The real file lists every code the interpreter accepts today (see the
inventory, section A1).

```json
{
  "schema": "hsim.controller/1",
  "id": "haas-classic-mill-9x",
  "name": "Haas classic control, mill, software 9.xx (pre-12.02)",
  "sources": ["Haas Mill Programming Workbook, January 2005 [WB]"],
  "lexical": {"comments": ["parentheses", "semicolon_to_end"], "block_delete": "leading_slash",
              "letters": "GMNOTSFHDLXYZIJKRQP", "length_word_without_decimal": "refuse",
              "m_codes_per_block": 1, "m_code_timing": "after_motion",
              "group_conflict_exceptions": [["G80", "G0"], ["G80", "G1"]],
              "serial_output": {"keyword": "DPRNT", "form": "plain_text_only"}},
  "power_up": {"motion": "G0", "plane": "G17", "distance": "G90", "feed_mode": "G94",
               "cycle_return": "G98", "work_offset": "G54", "units": {"setting": "power_up_units"}},
  "registers": {"h": [1, 200], "d": [1, 200], "t": [1, 999],
                "work_offsets": ["G54", "G55", "G56", "G57", "G58", "G59", "G154 P1..P99"]},
  "settings": {
    "power_up_units":   {"type": "enum", "values": ["mm", "inch"], "label": "Setting 9"},
    "d_offset_measure": {"type": "enum", "values": ["radius", "diameter"], "unset": true, "label": "Setting 40"},
    "comp_startup":     {"type": "enum", "values": ["type_a", "type_b"], "unset": true, "label": "Setting 43"},
    "comp_style":       {"type": "enum", "values": ["fanuc", "yasnac"], "unset": true, "label": "Setting 58"},
    "g73_retract":      {"type": "length", "min_exclusive": 0, "max": 50, "label": "Setting 22"},
    "g83_clearance":    {"type": "length", "min_exclusive": 0, "max": 50, "label": "Setting 22"},
    "g83_retract_above_r": {"type": "length", "min": 0, "max": 50, "label": "Setting 52"},
    "g76_g77_shift":    {"type": "enum", "values": ["x_plus", "x_minus", "y_plus", "y_minus"], "unset": true, "label": "Setting 27"},
    "coordinate_system": {"type": "enum", "values": ["persistent_through_reset", "fanuc", "yasnac"], "unset": true, "label": "Setting 33"},
    "g154_selects_work_offset": {"type": "bool", "unset": true, "label": "software 12.02 or later"},
    "g28_cancels_length_offset": {"type": "bool", "unset": true},
    "g53_ignores_length_offset": {"type": "bool", "unset": true},
    "circular_pocket_path": {"type": "enum", "values": ["semicircle_lead_in"], "unset": true},
    "skip_same_tool_change": {"type": "enum", "values": ["off", "on"], "unset": true, "label": "Setting 49"},
    "...": "arc_radius_tolerance, block_delete, max_subprogram_nesting, comp_max_non_plane_blocks, dwell_p_without_decimal, optional_stop"
  },
  "codes": {
    "G0": {"behaviour": "motion.rapid"},        "G1": {"behaviour": "motion.linear"},
    "G2": {"behaviour": "motion.arc", "direction": "cw", "tolerance": {"setting": "arc_radius_tolerance"}},
    "G3": {"behaviour": "motion.arc", "direction": "ccw", "tolerance": {"setting": "arc_radius_tolerance"}},
    "G4": {"behaviour": "dwell", "p_units": {"setting": "dwell_p_without_decimal"}},
    "G12": {"behaviour": "pocket.circular", "direction": "cw", "path": {"setting": "circular_pocket_path"}},
    "G17": {"behaviour": "plane.xy"},  "G20": {"behaviour": "units.inch"},  "G21": {"behaviour": "units.mm"},
    "G28": {"behaviour": "home.reference_return", "length_offset_after": {"setting": "g28_cancels_length_offset"}},
    "G43": {"behaviour": "length.positive"},  "G49": {"behaviour": "length.cancel"},
    "G44": {"behaviour": "refuse", "reason": "negative tool length compensation"},
    "G52": {"behaviour": "offset.local_shift", "style": {"setting": "coordinate_system"}},
    "G53": {"behaviour": "machine_coords", "ignores_length_offset": {"setting": "g53_ignores_length_offset"}},
    "G54": {"behaviour": "wcs.select", "register": "G54"},
    "G73": {"behaviour": "cycle.peck_chip_break", "retract": {"setting": "g73_retract"}},
    "G76": {"behaviour": "cycle.fine_bore", "shift_direction": {"setting": "g76_g77_shift"}},
    "G83": {"behaviour": "cycle.peck_full_retract", "reapproach_clearance": {"setting": "g83_clearance"},
            "retract_above_r": {"setting": "g83_retract_above_r"}},
    "G84": {"behaviour": "cycle.tap_rigid", "hand": "right"},
    "G103": {"behaviour": "lookahead.limit", "p_range": [0, 15]},
    "G110-G129": {"behaviour": "wcs.alias_range", "register": "G154 P{n-109}"},
    "G154": {"behaviour": "wcs.select_indexed", "word": "P", "range": [1, 99], "register": "G154 P{n}",
             "enabled": {"setting": "g154_selects_work_offset"}},
    "G187": {"behaviour": "smoothing.note", "p_range": [1, 3]},
    "G47": {"behaviour": "refuse", "reason": "G47 engraving is not modelled"},
    "G65": {"behaviour": "refuse", "reason": "G65 macro call (probing, tool measuring or a shop macro) is not modelled"},
    "M0": {"behaviour": "program.stop", "stops_spindle_and_coolant": true},
    "M1": {"behaviour": "program.optional_stop", "switch": {"setting": "optional_stop"}, "stops_spindle_and_coolant": true},
    "M6": {"behaviour": "tool.change", "alone_in_block": true, "skip_same_tool": {"setting": "skip_same_tool_change"}},
    "M9": {"behaviour": "coolant.flood_off", "off_stops": ["flood"]},
    "M97": {"behaviour": "call.local_label"},  "M98": {"behaviour": "call.program"},  "M99": {"behaviour": "call.return"},
    "...": "every other code of inventory section A1"
  }
}
```

The shop machine file (`hsim.machine/4`) then has
`"controller_profile": {"path": "../controllers/haas_classic_9x.controller.json", "id": "haas-classic-mill-9x"}`
and `"controller_settings": {...}` with today's values. `coordinate_system: "haas"` becomes
`"persistent_through_reset"`, the behaviour it stands for.

**K1 skeleton.** `"id": "infimaker-k1-unknown"`, `lexical` and `power_up` values all `"unset"`,
every setting `"unset"`, and `codes` lists only what the published material claims, each as
`{"behaviour": "unset"}` (G0, G1, G2, G3, G17, G21, G43, G54, G80, G81, G83, M3, M5, M6, M30: a
guess at "standard G-code", **unverified**). Result: every K1 program is cannot verify at its
first block, with "power-up modes not set in controller profile 'infimaker-k1-unknown'". That is
correct until InfiMaker answers RFC 0010 section 6.

### 4. How the engine changes

- **New package** `engine/sim/controller/` (not frozen): profile types, reader, writer, and
  `Dialect compile(const ControllerProfile&, const SettingValues&)`. That builds a code-to-entry
  table (code x10 as the key), the modal group of each code (from its behaviour family), the
  letter set, the lexical rules and the power-up state, with each parameter resolved to a value
  or unset.
- **Interpreter.** `InterpOptions` gets one `std::shared_ptr<const Dialect> dialect` (or a value).
  The G and M `switch` statements in `executeBlock` and `applyM` switch on the behaviour, not on
  the number. Each case body stays as it is: it is the behaviour's implementation. `isCycle`,
  `modalGroup`, `cycleUsesQ/P` and `fiveAxisCodeRefusal` become table lookups. Power-up member
  initialisers come from `dialect.powerUp`. The Haas-named enums become behaviour names
  (`CoordinateSystemStyle::kHaas` becomes `LocalShiftStyle::kPersistentThroughReset`, and so on).
  Every per-setting `InterpOptions` field that defaults to a Haas value today (peckClearance 1.0,
  chipBreakRetract 0.5, arcRadiusTolerance 0.002, blockDelete true, maxSubprogramNesting 4,
  compMaxNonPlaneBlocks 1) moves into the dialect and defaults to unset.
- **Stays generic code** (inventory class b): parsing numbers, arc geometry, comp geometry, cycle
  and pattern expansion geometry, the modal state machine, NaN-unknown tracking, subprogram stack
  mechanics, rotary wrap maths. Also the hsim policy rules (class c): unused-word refusal, the
  tool-below-R refusal, M06 alone, runaway limits.
- **Other readers of program text** (pre-run scanner, machine-model line words, cycle-time
  events) use the compiled dialect, or better, the interpreter's `Motion` and `InterpEvent` fields,
  instead of matching `M6`, `M3`, `G84` or `G154` themselves. The machine model's own rules
  become behaviour parameters:
  - the order of G43, M06 and M03 within one block (`block_order`);
  - G28 without axis words homes every axis (`home.reference_return.all_axes_without_words`);
  - the M06 sequence: Z first with the old tool, then X/Y (`tool.change.sequence`).

  Cycle time and the web API read the control's timing settings from the profile: Settings 10,
  44, 57 and 85 (today stubs in `cycle_time.h`) and the override ranges (today hardcoded in
  `hsim_api.cc`). Cycle time must also honour `skip_same_tool` the way V4 does (today it always
  skips a same-tool M06; inventory B3).

  The tool changer type (umbrella) and its geometry belong to the machine file, not the profile.
  The machine file gains changer types as RFC 0010 needs them.
- **Messages.** Codes are printed as written in the program. Settings are named by the profile's
  `label` (`"Setting 40"` for the Haas, nothing for a profile without labels). A refusal for an
  absent code names the profile: `line 12: G187 is not in controller profile 'infimaker-k1-unknown'
  (cannot verify)`. With labels, the Haas profile reproduces today's message text exactly, which
  the gate below needs.
- **Pre-run.** If the profile named by the machine file does not load or compile, the run is
  cannot verify ("controller profile '<path>' did not load: <reason>"). This replaces RFC 0010's
  V19.

### 5. Migration (hard gate: the Haas results stay byte-identical)

The gate applies after every step. With the Haas profile, these must not change by one byte:
`machine_result_dump` (fast and reference), the V9 fault set (37/37 detected, 16/16 clean
verify, same lines, kinds and messages), `tests/hsim/fusion_post_test`,
`tests/hsim/large_program_test`, `app/core_api/web/hsim_api_test` outputs, and every
interpreter and pre-run test. This is a correctness gate, not a compatibility gate.

1. **Parity dump.** A test-only binary writes a canonical dump of InterpResult, pre-run issues,
   machine results and hsim_api JSON for every corpus program (tests/hsim, fixtures/hsim, and the
   inline programs of the interpreter tests where that is practical). The dump at the base commit
   is checked in once as the parity baseline (founder reviews), and a test compares against it.
   It is deleted after step 7.
2. **Profile format.** Reader, writer, `docs/formats/hsim-controller.md`, the Haas profile, the K1
   skeleton and the profile reader fuzz target. Nothing is wired in yet. (~800 lines)
3. **Interpreter dispatch.** `Dialect` in `InterpOptions`, the switches on behaviour, power-up,
   letters, decimal rule and modal groups from the dialect. Tests get the Haas dialect from the
   fixture file. Parity must hold. (~600 changed lines, mostly mechanical)
4. **Settings into the dialect.** `InterpOptions` setting fields go away, there are no Haas
   defaults, and messages use the labels. Parity must hold.
5. **Wiring and /4.** `hsim.machine/4` and `hsim.job/4` readers (together with RFC 0010's keys
   if they are ready). The writer writes /4. The v3 reader stays and binds to the Haas profile
   (section 1). `buildSimulationInputs` compiles the dialect, and the profile-must-load pre-run
   check is added. Parity must hold for the v3 fixtures and for their /4 conversions.
5a. **Existing files.** A converter (`tools/hsim/convert_v3_to_v4`, a thin wrapper over
   read v3 then write v4) produces the /4 file and the profile reference. Steps:
   - Run it on every fixture under `fixtures/hsim/` and `tests/hsim/`.
   - Check the converted fixtures in.
   - Keep a few v3 originals as reader tests.
   - Prove that each v3 fixture and its /4 conversion give identical parity dumps.
   - Update the docs (`hsim-setup.md`, `shop-haas-settings.md`, `machine-day-checklist.md`) and
     the web setup editor (which writes /4 and still opens v3) in the same change.

   For the shop's own files on its PC: the web app opens v3 as before and offers "save as
   version 4". Nothing is converted silently, and both versions give the same verdict.
6. **Duplicated readers.** The pre-run scanner, machine line words and cycle-time events go through
   the dialect or the interpreter's events. Parity must hold.
7. **Generic proof.** The second synthetic profile and the behaviour conformance suite (section 7).
   `haas_dialect_test.cc` is split into per-behaviour conformance cases plus Haas-profile cases.
8. **Message wording** (optional, last). The only step allowed to change the baseline, and only in
   message strings, with the diff listed in the commit message for founder review.

### 6. Interaction with RFC 0010 and frozen interfaces

Edits to 0010 (to be made by whoever edits 0010, not in this change):
- Problem 5 and card V19: replace "refuse non-haas controller" with "the machine's named
  controller profile must load and compile". Decision item 5 goes away.
- Section 4 table: `dynamic_work_offset {"on": "G254", "off": "G255"}`, `tcpc {"on": "G43.4",
  "off": "G49"}` and `inverse_time "G93"` stop naming codes in the machine file. The codes go into
  the profile as `wcs.dynamic_on|off`, `tcpc.on|off` and `feed.inverse_time`.
  `tool_length_at_m6` and `rotary_feed_g94` become settings declared by the profile (parameters of
  `tool.change` and `feed.per_minute`). `rotary.<addr>.*` and `rapid_path` stay in the machine
  file (kinematics, not dialect).
- Section 5: "G254/G255-like", "G93/G94", "G68.2/G53.1", "explicit G43 H" and the "stays refused"
  list (G68, G51, G65, G31/G38.x) become behaviour names (section 2 here).
  `fiveAxisCodeRefusal` becomes `refuse` entries in profiles.
- Section 2.3 "as on the Haas (Setting 85 territory)" becomes "corner rounding is not modelled on
  any profile".
- "The K1 placeholder fixture" section: "controller family `fanuc` is a guess, not checked"
  becomes "K1 controller profile skeleton, every code unset" (section 3 here).
- Section 4 and Decision item 4: the `hsim.machine/4` and `hsim.job/4` versions 0010 recommends
  are shared with this RFC (one /4 holding both sets of changes, section 1). The note "readers
  accept 3 and 4" stays. Version 3 is defined as the Haas classic profile.

**Frozen interfaces:** no change. `engine/types/machine.h` keeps `ControllerFamily` and its default
`kHaas` (used by posts and `WasmtimePostRuntime`). hsim no longer reads it. Removing the Haas
default there would need its own RFC and is not proposed. `gcode_interpreter.h` and the setup
headers are package headers, not ports. No fake or conformance suite under `engine/conformance/`
changes.

### 7. Testing

- **Behaviour conformance**, `engine/sim/interp/conformance/`. At least one exact analytic case
  per catalogue behaviour and per parameter value, and one refusal case per unset parameter. Each
  case is written against behaviour names, and it runs once per registered profile with that
  profile's code for the behaviour.
- **Relabelled profile.** A synthetic profile that maps the same behaviours to different numbers
  (for example peck to G183, tool change to M106, work offsets named `W1..W6`). The corpus
  programs, rewritten through the same code map, must give identical motions and events. That
  proves no code number is left in the engine.
- **A second realistic profile**, LinuxCNC-like (**unverified** details, for testing only):
  lengths without a decimal point are whole units, G59.1-G59.3 work offsets, no M97, and no G12,
  G150 or G187. Its programs verify where the catalogue covers them and refuse elsewhere.
- **Fuzzing** the profile reader and `compile()` (random JSON, mutated Haas profile). Expected
  results: no crash, a stable error naming the field, and a deterministic compile.
- **Determinism:** compiled tables use ordered maps. The gate in section 5 covers the rest.

## Affected fakes and conformance suites

None under `engine/conformance/` or `engine/fakes/`. New: the interpreter behaviour conformance
suite (section 7), local to `engine/sim/interp`.

## Alternatives considered

- **C++ dialect subclasses** (`HaasDialect : Dialect`). Type-safe, but every new machine is engine
  code and a code review, and the K1 "everything unset" state needs a class too. It also invites
  per-machine special cases in code, which the founder's rule forbids.
- **Scripting** (Lua or wasm per control). Very flexible, but behaviour becomes user code that
  hsim cannot reason about, so fail-closed and determinism are no longer guaranteed by the engine.
  Rejected for safety-critical meaning.
- **Keep Haas in code and add a K1 dialect later.** Least work now, but it doubles the hardcoding.
  It also contradicts the founder's rule.
- **One file per machine** (dialect and settings together). Simpler loading, but a second Haas of
  the same generation duplicates the code table. Offered as an option (open question 1).

## Decision

Decided by the founder (2026-12-23):
1. Two layers: the shared dialect file and the per-machine `controller_settings` in the machine
   file ("they are different things").
2. Control alarms that hsim modelled as shop rules move to where they belong: the behaviour (for
   example Setting 15, H must agree with T, else alarm) is declared in the dialect profile, and its
   on/off value for a given machine sits in that machine's `controller_settings`.
4. Profiles live in a top-level `controllers/` directory.

3. Following the founder's rule "mimic the real machine": the control runs any cycle its software
   knows, so hsim simulates only what the dialect profile declares. `capabilities.cycles` is a post
   setting (which cycles the post writes), never changes what hsim simulates, and must be a subset
   of the profile's cycles, checked when the files load.
5. Message rewording is wanted: message text is not behaviour, so step 8 may reword freely as long
   as verdicts, issue kinds, lines and positions stay identical. Where a profile knows the control's
   own alarm number and text, messages show it alongside hsim's explanation.

## Proposed task cards (scopes only)

| Card | Scope | Owns |
|---|---|---|
| C1 | parity dump and baseline test | `tests/hsim/parity` |
| C2 | `hsim.controller/1` reader, writer, compile, fuzz, format doc, Haas profile, K1 skeleton | `engine/sim/controller`, `controllers`, `docs/formats` |
| C3 | interpreter dispatch on behaviours, power-up and lexical rules from the dialect | `engine/sim/interp` |
| C4 | settings into the dialect, label-based messages, no Haas defaults | `engine/sim/interp`, `engine/sim/setup` |
| C5 | `hsim.machine/4` / `hsim.job/4` readers and writer (shared with V14), v3 bound to the Haas profile, profile-must-load check (replaces V19) | `engine/sim/setup`, `docs/formats` |
| C5a | v3 to v4 converter, fixture conversion with parity proof, docs, web editor opens v3 and saves v4 | `tools/hsim`, `fixtures/hsim`, `tests/hsim`, `app/web`, `docs/hsim` |
| C6 | pre-run scanner, machine line words, cycle-time events off raw codes | `engine/sim/setup`, `engine/sim/machine`, `engine/sim/cycle_time` |
| C7 | behaviour conformance suite, relabelled and LinuxCNC-like profiles | `engine/sim/interp/conformance`, `controllers` |
| C8 | optional message wording | `engine/sim/*` |
