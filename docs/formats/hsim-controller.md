<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# hsim controller profiles: `hsim.controller/1`

Status: version 1, card C2 of [RFC 0011](../decisions/0011-controller-profiles.md) (accepted
2026-12-23). Reader, writer and compile step: `engine/sim/controller/` (`controller_profile.h`,
`dialect.h`, the catalogue in `behaviour_catalogue.h`). Profiles: `controllers/`. The interpreter
dispatches on the compiled dialect and reads every setting value from it (cards C3-C4); an
`hsim.machine/3` file means the Haas classic profile, compiled with the file's
`controller_profile` values (`engine/sim/setup/v3_dialect.h`). The Haas profile below describes
exactly the dialect the interpreter accepted before RFC 0011, and a test keeps the two equal.

A controller profile is the G-code dialect of one control generation and software, as data. It
maps every code the control accepts to a **behaviour** from a fixed catalogue that the engine
implements, and holds the lexical rules, the power-up modes, the register names and ranges, and the
**declarations** of the control's settings. Two layers (RFC 0011 decision 1):

| Layer | Where | Holds | Shared by |
| --- | --- | --- | --- |
| dialect | `controllers/<name>.controller.json` (this format) | codes, behaviours, groups, letters, lexical rules, power-up modes, registers, setting declarations (with labels and alarm rules) | every machine with that control generation |
| settings | the machine file's controller settings (`controller_profile` in `hsim.machine/3`; `controller_settings` from `/4`) | the **values** of the declared settings, read off one machine's settings pages | one machine |

`compile(profile, settings)` joins the two into the engine-side `Dialect`. A code that the profile
does not list is refused ("cannot verify"). Simulation follows only the profile (decision 3): the
machine file's `capabilities.cycles` lists what the post writes and must be a subset of the
profile's cycles (`checkPostCycles`).

## Common rules

The same strict rules as the machine and job files ([hsim-setup.md](hsim-setup.md)):

- JSON, UTF-8, RFC 8259. Duplicate keys are an error. **Unknown keys are an error at every level.**
  Every key is required unless marked optional. `null` is never a value.
- The string `"unset"` means "not known: cannot verify" wherever this document allows it. hsim
  refuses whatever depends on an unset value; it never guesses.
- Errors name the field: `controller: codes.G2.tolerance: setting 'tolerance' is not declared in
  settings`.
- Lengths are mm. The reader does no file I/O.
- The writer is deterministic (canonical layout below). A file in the canonical layout reads and
  writes back byte-identical; the shipped profiles are kept in it (tested).

### Version rules

- `schema` is `"hsim.controller/1"`. Readers accept only the versions they know and refuse every
  other one (`kUnsupported`). A file is never read "mostly".
- Because unknown keys are refused, **any** change (a new key, a new behaviour, a new parameter, a
  new allowed value, a changed meaning) is a new version number. The catalogue is part of the
  format: adding a behaviour to `behaviour_catalogue.cc` is a format change.
- Older versions keep loading unchanged when a new one is added (RFC 0011 format rule).

## Top level

```json
{
  "schema": "hsim.controller/1",
  "id": "haas-classic-mill-9x",
  "name": "Haas classic control, mill, software 9.xx (before 12.02)",
  "placeholder": false,
  "sources": ["Haas Mill Programming Workbook, January 2005 [WB]"],
  "notes": ["optional free text"],
  "lexical": {...},
  "power_up": {...},
  "registers": {...},
  "settings": {...},
  "codes": {...}
}
```

| Key | Value |
| --- | --- |
| `id` | lower-case letters, digits and `-`. A version 4 machine file names its profile by path and `id` (`docs/formats/hsim-setup.md`, "Version 4"). |
| `name` | text for people |
| `placeholder` | `true` for a skeleton whose contents are not confirmed (the K1) |
| `sources` | array of text: where the dialect facts come from (may be empty) |
| `notes` | optional array of text |

## `lexical`

All keys required; each may be `"unset"`.

| Key | Values | Haas classic |
| --- | --- | --- |
| `comments` | array of `"parentheses"`, `"semicolon_to_end"` | both |
| `program_delimiter` | `"percent_line"` (a `%` line is skipped) | `percent_line` |
| `block_delete` | `"leading_slash"` (only a single leading `/`) | `leading_slash` |
| `block_delete_switch` | `true`, `false`, `"either"`, or a `switch` setting | setting `block_delete` |
| `letters` | the word letters the control reads, upper case, each once | `GMNOTSFHDLXYZIJKRQP` |
| `rotary_letters` | `"machine_rotary_axes"` (A/B/C read only for the machine's rotary axes), `"none"` | `machine_rotary_axes` |
| `length_letters` | letters whose values are lengths | `XYZIJKRQ` |
| `length_word_without_decimal` | `"refuse"` (a non-zero length word without a decimal point) | `refuse` |
| `rotary_word_without_decimal` | `"refuse"` | `refuse` |
| `m_codes_per_block` | integer 1..10 | 1 |
| `m_code_timing` | `"after_motion"` (M codes act after the block's motion) | `after_motion` |
| `group_conflict` | `"refuse"` (two codes of one modal group in a block) | `refuse` |
| `group_conflict_exceptions` | array of `"<first> <second>"`: listed codes of one group allowed together, in that order | `"G80 G0"`, `"G80 G1"` |
| `serial_output_keyword` | upper-case keyword of the serial output statement | `DPRNT` |
| `serial_output_form` | `"plain_text_only"` (literal text, alone in its block) | `plain_text_only` |
| `feed_word_without_decimal` | `"warn_once"` | `warn_once` |
| `feed_word_without_decimal_label` | text naming what decides it, used in the warning | `Haas Setting 77` |

## `power_up`

The modal state at power-up. All keys required; each may be `"unset"`.

| Key | Value |
| --- | --- |
| `motion` | a listed code with behaviour `motion.rapid` or `motion.linear` |
| `plane`, `distance`, `feed_mode`, `cycle_return`, `comp`, `length` | a listed code of the `plane.*`, `distance.*`, `feed.*`, `cycle.return_*`, `comp.cancel`, `length.cancel` behaviours |
| `work_offset` | a name from `registers.work_offsets` |
| `units` | `"mm"`, `"inch"`, or an enum setting with those values |

## `registers`

| Key | Value |
| --- | --- |
| `h`, `d`, `t` | `[low, high]` integers (0 <= low <= high <= 99999), or `"unset"` |
| `work_offsets` | array of names (`"G54"`) and patterns (`{"pattern": "G154 P{n}", "range": [1, 99]}`, `{n}` once) in canonical order, or `"unset"`. Names must be distinct after expansion. A job's `work_offsets` keys are checked against them before the run (pre-run check `register_not_in_profile`). |

## `settings`

Declarations only: the machine file gives the values. Object member name = setting name
(`lower_case_with_underscores`). Each declaration:

| Key | Value |
| --- | --- |
| `type` | `"enum"`, `"bool"`, `"switch"` (true, false or `"either"`: an operator switch; both positions are checked), `"length"` (mm), `"integer"`, `"text"` |
| `values` | enum only, required: distinct lower-case names, never `"unset"` |
| `unset` | optional, default false: the machine file may say `"unset"` |
| `min`, `max` | length (optional) and integer (required) bounds, inclusive |
| `min_exclusive` | optional, length with `min`: the value must be greater than `min` |
| `label` | optional: how the control names it (`"Setting 40"`); messages name the setting by it |
| `note` | optional text |
| `alarm` | optional, bool only: `{"rule": "<alarm rule>", "number": <int, optional>, "text": "<optional>"}`. The setting switches a control alarm that the engine implements (decision 2); `true` = on. `number` and `text` are the control's own alarm number and text when known; messages show them alongside hsim's explanation (decision 5). Rules: `h_must_match_t` (the H of G43 must equal the tool in the spindle). |

Every declared setting except `text` and `alarm` settings must be used by a code, a lexical rule
or a power-up mode (a typo in a reference cannot leave a setting silently unused).

`compile()` checks a machine's values: every declared setting present, no other key, the declared
type, inside the bounds, `"unset"` only where allowed. Errors name the field
(`controller_settings.comp_style: "haas" is not one of: fanuc, yasnac, unset`).

## `codes`

Object member name = the code, canonical: `G` or `M`, no leading zeros, at most one decimal digit
for G codes (`"G0"`, `"G43.4"`, `"M30"`; not `"G00"`, `"g1"`, `"M6.1"`), or a range of whole codes
`"G110-G129"`. A code may be listed once (also through a range). Each entry:

```json
"G83": {"behaviour": "cycle.peck_full_retract", "block_without_xy": "drills",
        "reapproach_clearance": {"setting": "g83_clearance"}, "retract_above_r": {"setting": "g83_retract_above_r"},
        "p_without_decimal": {"setting": "dwell_p_without_decimal"}, "note": "optional text"}
```

- `behaviour`: a name from the catalogue below, `"refuse"`, or `"unset"`.
- Every parameter of the behaviour is required, and no other key is allowed besides `note`.
- A parameter value is a literal, `"unset"` (where allowed; the code then refuses with "needs
  machine setting"), or `{"setting": "<name>"}` where the catalogue marks it **S**. The setting
  must be declared and its type must fit: an enum setting's values must all be values the
  parameter knows; bool, length, integer (bounds inside the parameter's) and switch settings must
  match the parameter's type.
- `"refuse"`: the control has the code, hsim does not model it. Parameters: `reason` (text: the
  refusal message), optional `applies` (`"all"` or `"rotary_machines"`: on a machine without rotary
  axes the code is treated as not listed), optional `group` (the modal group the code belongs to, so
  a same-group conflict in a block is found first, as on the control).
- `"unset"`: the control has the code, its meaning is not confirmed: cannot verify.

### Behaviour catalogue

Group: two codes of one modal group in a block conflict (`lexical.group_conflict`). Non-modal: at
most one per block. Words: block words the behaviour reads besides X, Y, Z and F. Parameters marked
**S** may be setting references; `(no unset)` parameters may not be `"unset"`.

| Behaviour | Group | Non-modal | Words | Parameters |
| --- | --- | --- | --- | --- |
| `motion.rapid`, `motion.linear`, `motion.cycle_cancel` | motion | | | |
| `motion.arc` | motion | | IJKR | `direction` cw/ccw (no unset), `tolerance` length **S** |
| `dwell` | | yes | P | `p_without_decimal` milliseconds/seconds **S** |
| `plane.xy`, `plane.xz`, `plane.yz` | plane | | | |
| `units.inch`, `units.mm` | units | | | |
| `distance.absolute`, `distance.incremental` | distance | | | |
| `feed.per_minute` | feed_mode | | | |
| `wcs.select` | work_offset | | | `register` (a work offset name; no unset) |
| `wcs.select_indexed` | work_offset | | P | `word` P, `range` [lo, hi], `register` pattern, `enabled` bool **S** |
| `wcs.alias_range` | work_offset | | | `register` pattern, `n_from` integer: the first code of the range is n = `n_from` |
| `machine_coords` | | yes | | `ignores_length_offset` bool **S** |
| `home.reference_return` | | yes | | `cancels_length_offset` bool **S** |
| `offset.program_set` | | yes | LP | `l2_registers` (work offset names for L2 P1..Pn), `l20_register` pattern, `l20_range` |
| `offset.local_shift`, `offset.coordinate_set` | | yes | | `style` persistent_through_reset/fanuc/yasnac **S** (only persistent_through_reset is modelled) |
| `length.positive` | length | | H | |
| `length.cancel` | length | | | |
| `comp.cancel` | comp | | | |
| `comp.left`, `comp.right` | comp | | D | `d_measure` radius/diameter **S**, `startup` type_a/type_b **S**, `style` fanuc/yasnac **S**, `max_non_plane_blocks` integer 0..10 **S** |
| `cycle.drill`, `cycle.ream`, `cycle.bore_stop` | motion | | RL | `block_without_xy` drills |
| `cycle.drill_dwell`, `cycle.bore_dwell` | motion | | RLP | `block_without_xy`, `p_without_decimal` **S** |
| `cycle.peck_chip_break` | motion | | RLPQIJK | `block_without_xy`, `retract` length **S**, `p_without_decimal` **S** |
| `cycle.peck_full_retract` | motion | | RLPQIJK | `block_without_xy`, `reapproach_clearance` **S**, `retract_above_r` **S**, `p_without_decimal` **S** |
| `cycle.tap_rigid` | motion | | RL | `block_without_xy`, `hand` right/left (no unset) |
| `cycle.fine_bore` | motion | | RLPQIJ | `block_without_xy`, `shift_direction` x_plus/x_minus/y_plus/y_minus **S**, `p_without_decimal` **S** |
| `cycle.back_bore` | motion | | RLQIJ | `block_without_xy`, `shift_direction` **S** |
| `cycle.return_initial`, `cycle.return_r` | cycle_return | | | |
| `pattern.bolt_circle`, `pattern.bolt_arc` | | yes | IJKL | |
| `pattern.bolt_line` | | yes | IJKL | `first_hole` at_start_point/one_spacing_from_start **S** |
| `pocket.circular` | | yes | IKQDL | `direction` cw/ccw (no unset), `path` semicircle_lead_in **S**, `d_measure` radius/diameter **S** (optional; absent = unset, then D other than D0 is refused) |
| `program.stop` | | | | `stops_spindle_and_coolant` bool (no unset) |
| `program.optional_stop` | | | | `switch` off/on **S**, `stops_spindle_and_coolant` |
| `program.end` | | | | |
| `call.local_label`, `call.program` | | | PL | `label_word` P, `repeat_word` L, `max_nesting` integer 1..20 **S** (one limit: both must give the same value) |
| `call.return` | | | | |
| `spindle.cw`, `spindle.ccw`, `spindle.stop`, `spindle.orient` | | | | |
| `coolant.flood_on`, `coolant.through_spindle_on` | | | | `event_text` (the event's code text, e.g. "M08") |
| `coolant.flood_off`, `coolant.through_spindle_off` | | | | `event_text`, `off_stops` (array of flood / through_spindle) |
| `tool.change` | | | | `alone_in_block` bool, `skip_same_tool` off/on **S**, `xy_move` stay/tool_change_position **S**, `stops_spindle_and_coolant` |
| `lookahead.limit`, `smoothing.note` | | | P | `p_range` [lo, hi] |
| `refuse` | its `group` | | | `reason`, `applies` (optional), `group` (optional) |
| `unset` | | | | |

Exact meanings, assumptions and refusals of each behaviour are the interpreter's
(`engine/sim/interp/gcode_interpreter.h`, `haas_dialect_test.cc`); card C7 adds a conformance case
per behaviour.

### Checks across the file

- Work offset names used by `wcs.select`, `power_up.work_offset`, `l2_registers`, and every name a
  pattern produces over its range (`wcs.select_indexed`, `wcs.alias_range`, `l20_register`) must be
  in `registers.work_offsets`.
- `group_conflict_exceptions`: both codes listed and in one modal group.
- Power-up codes listed with a behaviour of the right family.

## Canonical layout (the writer)

Two-space indent. Fixed key order for the top level, `lexical` and `power_up` (the order of the
tables above), `registers` (`h`, `d`, `t`, `work_offsets`); `sources` and `notes` one string per
line; `settings` and `codes` in the profile's own order, **one entry per line** (declaration keys in
the order `type`, `values`, `unset`, `min`, `min_exclusive`, `max`, `label`, `note`, `alarm`; code
keys `behaviour`, the parameters, `note`). Shortest round-trip numbers.

## Shipped profiles

| File | id | |
| --- | --- | --- |
| `controllers/haas_classic.controller.json` | `haas-classic-mill-9x` | The shop's 1997 Haas classic control. Lists exactly the codes, letters, modal groups and power-up modes the interpreter accepts today, with today's refusal messages as `reason`. `engine/sim/controller/haas_profile_coverage_test.cc` probes the interpreter (every G0-G999.9, M0-M999 and letter alone in a block, 3-axis and with an A axis; every pair of listed G codes in one block; the power-up state) and fails on any difference. Its settings are exactly the `hsim.machine/3` `controller_profile` keys (with `coordinate_system` value `haas` written as `persistent_through_reset`) plus `h_must_match_t` (Setting 15, an alarm; `shop_rules.h_must_match_t` in `/3`). |
| `controllers/infimaker_k1.controller.json` | `infimaker-k1-unknown` | **PLACEHOLDER.** The K1 controller is unknown (RFC 0010 section 6). Lexical rules, power-up modes and registers are all `"unset"`, no settings are declared, and the codes a "standard G-code" guess lists (G0 G1 G2 G3 G17 G21 G43 G54 G80 G81 G83 M3 M5 M6 M30) are all `"behaviour": "unset"`. Every K1 program is cannot verify. |

Version 3 machine files are bound to the Haas classic profile by the `hsim.machine/3` format
definition (RFC 0011 section 1; `docs/formats/hsim-setup.md`, "Version 4").
