<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# Haas hardcoding inventory

Status: 2026-12-23, at `hsim-integration` 8e22901. Design input for
[RFC 0011](../decisions/0011-controller-profiles.md) (controller profiles).

Founder rule (2026-12-23): all simulator work must be as generic as possible, with
machine-specific configuration, and nothing hardcoded for the Haas or the InfiMaker K1. This file
lists every place where engine or app code assumes one control. For each place it gives what
would replace it.

Classes:
- **(a) control behaviour.** It belongs in a controller profile, as a code to behaviour mapping, a
  behaviour parameter, or a setting.
- **(b) generic G-code.** RS-274 / ISO 6983 baseline semantics that most Fanuc-style controls
  share. It stays in code as the implementation of a catalogue behaviour, but which **code**
  selects it comes from the profile.
- **(c) hsim policy.** Fail-closed rules that hold for every machine. They stay in code.
- **(d) naming or message only.** A comment, identifier or message text that names Haas or a
  Haas Setting number. It is renamed, or the label comes from the profile.

"Profile:" names the RFC 0011 catalogue behaviour or setting that replaces the hardcoded item.
"[WB p.N]" is the Haas Mill Programming Workbook (2005) cited in the code. Line numbers are at
the commit above. Not reviewed here: tests and fixtures (they are Haas by design and become
Haas-profile tests), and docs.

## A. Interpreter (`engine/sim/interp`)

### A1. Accepted vocabulary: the dispatch switch, `gcode_interpreter.cc:405-493` (G) and `:579-616` (M)

Every code below is accepted because a `case` names its number. Replacement for all of them: a
profile `codes` entry that maps the code to the behaviour shown. Absent codes are refused
("not in controller profile").

| Code(s) | Line(s) | Behaviour today | Class | Profile behaviour |
|---|---|---|---|---|
| G0 G1 G2 G3 | 423 | motion modes | b | `motion.rapid`, `motion.linear`, `motion.arc` cw/ccw |
| G73 G74 G76 G77 G81 G82 G83 G84 G85 G86 G89 | 424-427, `isCycle` 299-302 | canned cycles | b (G73/G76/G77 parameters a) | `cycle.*` (RFC 0011 section 2) |
| G80 | 436 | cycle cancel | b | `motion.cycle_cancel` |
| G4 | 437 | dwell | b | `dwell` |
| G10 | 438 | offset change, L2/L20/L10-13 (1215-1266) | b/a (L20 "G154 P" bank is Haas) | `offset.program_set` with an L table |
| G12 G13 | 439 | circular pocket (1701-1771) | a (Haas/Fanuc option, path assumed) | `pocket.circular` |
| G17 G18 G19 | 440-442 | planes | b | `plane.*` |
| G20 G21 | 443-454 | units, with a power-up mismatch rule | b + a (Setting 9) | `units.inch/mm` |
| G28 | 455, 1087-1129 | reference return | b (path), a (length offset after, home = machine 0) | `home.reference_return` |
| G40 G41 G42 | 456-458 | cutter comp | b | `comp.cancel/left/right` |
| G43 G49 | 459, 462, 535-552 | tool length | b | `length.positive`, `length.cancel` |
| G52 | 465, 1275-1295 | local shift, Haas style | a | `offset.local_shift` (style setting) |
| G53 | 466, 1160-1198 | machine coordinates, rapid only | b/a | `machine_coords` |
| G54-G59 | 467-469 | work offsets named "G54".."G59" | b | `wcs.select` |
| G70 G71 G72 | 475, 1644-1698 | bolt patterns | a (Haas/Fanuc option) | `pattern.bolt_circle/arc/line` |
| G90 G91 | 476-477 | distance mode, G91 modal (Setting 29 OFF) | b/a | `distance.*` (`modal`) |
| G92 | 478, 1297-1340 | coordinate set, Haas style | a | `offset.coordinate_set` |
| G94 | 479 | per-minute feed (no-op) | b | `feed.per_minute` |
| G98 G99 | 480-481 | cycle return level | b | `cycle.return_initial/r` |
| G103 | 482, 620-624 | look-ahead limit P0..P15, a note | a (Haas) | `lookahead.limit` |
| G154 | 483, 507-516 | indexed work offsets P1..P99, behind a setting | a (Haas >= 12.02) | `wcs.select_indexed` |
| G110-G129 | 486-488 | alias for "G154 P1".."P20" | a (Haas) | `wcs.alias_range` |
| G187 | 484, 625-632 | smoothing P1..P3, a note | a (Haas HSM option) | `smoothing.note` |
| M0 M1 | 586, 783-796 | stop and optional stop, both stop spindle and coolant | b + a (stop effects) | `program.stop`, `program.optional_stop` |
| M2 M30 | 587-589, 797 | program end | b | `program.end` |
| M3 M4 M5 | 586, 798-807 | spindle | b | `spindle.cw/ccw/stop` |
| M6 | 590-595, 808-814 | tool change, alone in its block | b + c | `tool.change` |
| M8 M9 | 586, 815-823 | flood coolant | b | `coolant.flood_on/off` |
| M19 | 586, 824-830 | spindle orient | b | `spindle.orient` |
| M88 M89 | 586, 815-823 | through-spindle coolant | a (Haas numbers) | `coolant.through_spindle_on/off` |
| M97 | 596-610, 1927-1935 | local subprogram by N label | a (Haas only) | `call.local_label` |
| M98 | 596-610, 1936-1957 | external program O<n> | b | `call.program` |
| M99 | 611-614, 1963-1979 | return (M99 P refused, M99 in main refused) | b + c | `call.return` |
| DPRNT[...] | 81-100, 184-192, 387-392 | plain-text serial output, a note; assumed not to wait | a (Haas/Fanuc macro B) | `serial.output` (lexical) |

Known refusals with specific messages. Each becomes a profile `refuse` entry, keeping the message:

| Code | Line | Class |
|---|---|---|
| G47 engraving | 428-429, 152 | a (Haas code) |
| G65 macro call | 430-432, 153-154 | a |
| G87 G88 manual retract | 433-435 | a |
| G44 | 460-461 | b |
| G50 G51 scaling | 463-464 | b |
| G60 (message names "Setting 35") | 470-472 | a/d |
| G68 G69 | 473-474 | b |
| G254 G255 G93 G234 G43.4 G43.5 G68.2 G53.1 (`fiveAxisCodeRefusal`, only on rotary machines) | 324-340, 490-491 | a (mixed Haas G234/G254 and Fanuc G43.4/G68.2 names) |

### A2. Lexical rules (`gcode_interpreter.cc`)

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| 169-174 | `( )` comments, and `;` to end of line is a comment (on ISO 6983 `;` is end of block) | a | `lexical.comments` |
| 178 | a `%` line is ignored | b | `lexical.program_delimiter` |
| 179-182 | block delete: a single leading `/` only (no `/1`..`/9`, no slash after N) | a | `lexical.block_delete` |
| 195-196 | letter set `GMNOTSFHDLXYZIJKRQP` plus rotary addresses | a | `lexical.letters` |
| 150-160 | messages for `#`, `[`, `]` naming "#3006 stop message, parametric feeds" | d | `refuse` reason text |
| 220-230 | a length word without a decimal point is refused; the message says "a Haas reads it in the least increment (0.0001 in / 0.001 mm)" | a + d | `lexical.length_word_without_decimal` |
| 231-238 | the same for rotary words (0.001 deg) | a | same, rotary |
| 248-251 | DPRNT must be alone in its block (N allowed) | c | stays |
| 406-407 | a G code with a fraction is refused unless listed | b | profile lists G43.4 and the like |
| 563-570 | warning for an integer F, "Haas Setting 77 decides" | a/d | setting label |
| 579 | one M code per block [WB p.19] | a | `lexical.m_codes_per_block` |
| 647-648, h:258 | M codes act after the block's motion | a | `lexical.m_code_timing` |

### A3. Modal groups and block-combination rules

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| 303-320 | modal group table by code number (groups 1, 2, 3, 6, 7, 8, 10, 12; G110-G129 and G154 in 12) | b (numbers a) | groups derived from behaviour families |
| 408-421 | two codes of one group in a block: refused, except `G80 G0` and `G80 G1` | c + a (exception list) | `lexical.group_conflict_exceptions` |
| 495-504 | G43 with G49; more than one non-modal code; motion with G04/G10/G12/G13/G52/G92; pattern with non-cycle motion; G53 under non-G0 | c | stays (messages name codes as written) |
| 284-286 | an unused I J K R Q P L H word is refused | c | stays |
| 348-349 | which cycles read Q and P (by number) | b | behaviour attributes |

### A4. Power-up state (member initialisers)

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| 1781 | plane G17 | a | `power_up.plane` |
| 1783 | G90 | a | `power_up.distance` |
| 1784 | motion G0 | a | `power_up.motion` |
| 1796 | G98 (return to the initial level) | a | `power_up.cycle_return` |
| 1797, h:261 | work offset "G54" | a | `power_up.work_offset` |
| 267 | inch scale from `controlInInch` (Setting 9) | a | `power_up.units` setting |

### A5. Settings and option defaults (`gcode_interpreter.h`)

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| 17-36 | header list of supported codes, and "Haas (Fanuc-style)" | d | generated from the profile |
| 53-57 | Setting 28 ON fixed: a cycle block without X/Y drills (also cc:1496-1499) | a | `cycle.*.block_without_xy` |
| 74-75 | `DOffsetMeasure`, "Haas Setting 40" | a/d | setting `d_offset_measure` |
| 77-81 | `CompStartup`, "Setting 43 / 58" | a/d | settings `comp_startup`, `comp_style` |
| 83-85 | `BoringShift`, "Haas Setting 27" | a/d | `cycle.fine_bore.shift_direction` |
| 87-89 | `CoordinateSystemStyle {kUnset, kHaas, kFanuc, kYasnac}`; only kHaas is modelled | a + d | `offset.local_shift.style`, value `persistent_through_reset` |
| 91-95 | `DwellPUnits` | a | `dwell.p_units` |
| 100-108 | `CircularPocketPath` (assumed lead-in) | a | `pocket.circular.path` |
| 110-118 | `G28LengthOffset`, citing the Haas workbook | a | `home.reference_return.length_offset_after` |
| 120-121 | `BoltLineFirstHole` (never set by setup, so G72 is always refused in the pipeline). **Fixed**: machine file key `controller_profile.g72_first_hole` (optional, absent = unset = refused as before) | a | `pattern.bolt_line.first_hole` |
| 165-169 | **non-unset defaults**: peckClearance 1.0, chipBreakRetract 0.5, arcRadiusTolerance 0.002, blockDelete true | a (Haas-like defaults) | dialect, default unset |
| 166, 170 | "Haas Setting 52", "Haas Setting 9" | d | labels |
| 183 | maxSubprogramNesting 4 (a default) | a | `max_nesting` setting |
| 191 | compMaxNonPlaneBlocks 1 (a default) | a | setting |
| 194-208 | "Haas settings", G154 "from Haas software 12.02" | a/d | `wcs.select_indexed.enabled` |
| 212-220 | G53 with G43, "as the Fusion 360 Haas posts retract" | a/d | `machine_coords.ignores_length_offset` |
| 405-417 | `findDprnt`, "Haas macro output statement" | a/d | `serial.output` |

### A6. Behaviour details in the implementation (`gcode_interpreter.cc`)

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| 4-36 | file header: "Haas dialect", workbook facts | d | becomes the behaviour notes plus the Haas profile's `sources` |
| 443-454 | G20/G21 messages name "Setting 9" | d | label |
| 509-511 | G154 message "before Haas software 12.02 G154 is a five-axis tapping cycle" | d | label or reason from the profile |
| 536-542 | H only with G43; G43 needs H | b + c | `length.positive` |
| 596-610 | M97/M98 take P and L; a P shared with a dwell or cycle is refused | a (word letters) + c | `call.*` parameters (`label_word`, `repeat_word`) |
| 699-711 | Z moves after G53 Z or G28 with G43 active are refused until G43/G49 | c | stays (keyed by behaviour) |
| 709-711 | message names `g28_cancels_length_offset` | d | setting name from the profile |
| 725-731 | a Z/R-only block in a cycle is refused | c | stays |
| 770-777 | M0/M1/M6 stop the spindle and all coolant; assumed TSC included | a | `stops_spindle_and_coolant` |
| 806-807 | M05 forgets the orientation (assumption) | c | stays |
| 817 | M09 does not stop through-spindle coolant (assumption) | a | `coolant.*.off_stops` |
| 845-851 | comp messages "Setting 40", "Setting 43", "Setting 58" | d | labels |
| 873 | D measure: diameter means half | b | stays |
| 1062-1072 | P units: integer means ms, decimal means s | a | `dwell.p_units` |
| 1087-1129 | G28: intermediate point in program coordinates, then machine 0; all axes without words; ignores the offset [WB p.47] | b + a | `home.reference_return` |
| 1134-1158 | program position of machine home: offset + G52 + G92 (+H) | b | stays |
| 1160-1198 | G53: rapid only, not in G91; G43 needs a setting; Haas workbook reasoning | b/a/c | `machine_coords` |
| 1226-1232 | G10 L2 P1..P6 maps to G54..G59; L20 P1..P99 to "G154 P" | a (register names) | `offset.program_set` L table plus register names |
| 1268-1273 | `coordinateStyleIsHaas`; message "only HAAS is modelled" | a + d | style setting, label |
| 1281-1287 | G52 not cumulative; a missing axis keeps its value (assumption) | a | `offset.local_shift` notes |
| 1303-1331 | G92 Haas semantics (cancels G52; shifts every WCS) | a | `offset.coordinate_set` |
| 1343-1399 | arcs: IJK incremental, R with negative R above 180 degrees, normal word refused, tolerance | b + c | `motion.arc` |
| 1416-1417 | cycles only in G17; refused in G91 | c | stays |
| 1420 | G98 level is the Z where the cycle was first defined [WB p.72] | b | stays |
| 1434-1453 | G73/G83 take Q or I/J/K (Haas/Fanuc first peck, reduction, minimum) | a | `cycle.peck_*.peck_words` |
| 1454-1473 | G76/G77 shift by Q in the Setting 27 direction, or by I/J; message names Setting 27 | a + d | `cycle.fine_bore` / `back_bore` |
| 1474-1481 | L0/L1 only in G90 | c | stays |
| 1484-1489 | G77: R is the bottom, Z above it; G99 refused | a + c | `cycle.back_bore` |
| 1527-1531 | the tool below R at a hole start is refused | c | stays |
| 1574-1592 | rigid tap reverses the spindle, then forward again (assumption) | b/a | `cycle.tap_rigid` |
| 1593-1597 | G86: spindle restarts at the retract (assumption) | a | `cycle.bore_stop` |
| 1598-1617 | G76/G77 move sequence [WB p.93-94], shifts at rapid (assumption) | a | `cycle.fine_bore` / `back_bore` |
| 1618-1636 | G83 re-approach `peckClearance` (Setting 22), retract to R + Setting 52; G73 retract | a | `cycle.peck_*` parameters |
| 1644-1698 | G70/G71/G72: angles from 3 o'clock CCW; X/Y in the block refused; straight hole to hole (assumption) | a + c | `pattern.*` |
| 1701-1771 | G12/G13: D0 means no comp, I only, K/Q refused, assumed lead-in path | a + c | `pocket.circular` |
| 1859-1990 | subprogram stack: nesting, "O<n>" header must match, M99 in main refused, no M99 at the end refused | b + c (M97 a) | `call.*` |

### A7. `cutter_comp.{h,cc}`

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| h:4-5 | "Fanuc-style control (Haas in FANUC mode)" | d | — |
| h:11-18 | Type A/B start-up, Fanuc compensation C corners | b | `comp.*` with `comp_startup`; `comp_style` must be `fanuc` |
| cc:215-218 | interference alarm; assumed alarm text of the classic control | b/d | stays |
| cc:278-280 | Type A branches | b | stays |

## B. Machine model (`engine/sim/machine`)

### B1. Re-parsing program text (duplicated interpreter knowledge)

V4 tokenizes every program a second time (`line_words.cc`, used by `machine_sim.cc:323-327`), so
it carries a copy of the dialect.

| Line | Hardcodes | Class | Replacement |
|---|---|---|---|
| line_words.h:4-19, cc:42 | "same rules as parseLine()": a second tokenizer | a | use interpreter `Motion` / `InterpEvent` fields, or the compiled dialect's lexer |
| line_words.cc:48-53 | `( )` and `;` comments | a | `lexical.comments` |
| line_words.cc:57 | `%` lines | b | lexical |
| line_words.cc:58-61 | single leading `/` | a | `lexical.block_delete` |
| line_words.cc:62-64 | DPRNT through `findDprnt` | a | `serial.output` |
| line_words.cc:67, h:16 | letter set `GMNOTSFHDLXYZIJKRQP`; any other letter fails the whole run | a | `lexical.letters` (a rotary machine would fail here first) |
| line_words.cc:99, 102 | `hasG` at 0.1 resolution, `hasM` rounded to an integer | b | — |
| line_words.cc:129 | subprograms named "O<n>" | b | `call.program` naming |
| machine_sim.cc:1038-1050 | `setLengthFromBlock`: `hasG(43)`, `hasG(49)`, raw H | a (code numbers) | `Motion.lengthComp` / `hRegister` and events |
| machine_sim.cc:1078-1094 | `lengthBlockWithoutZ`, `ownBlockPlacesZ` from the raw line | c (rule) + a (numbers) | Motion flags |
| machine_sim.cc:1096-1139 | `sequentialGap`: M97/M98/M99 are flow (1124), M30/M2 end the trailing range (1129) | a | behaviours `call.*`, `program.end` |
| machine_sim.cc:1173-1191 | order within a block: G43/G49 at 0, M06 at 1, M03/M04 at 2 ("T2 M06 G43 H2") | a | `lexical.block_order` |
| machine_sim.cc:1230-1256 | `own->hasG(43/49)` safety net | a (numbers) | Motion flags |
| machine_sim.cc:1999-2002 | S word and X/Y/Z commanded flags from the raw line | b | `Motion.xWord`, and an S field |
| machine_sim.cc:2005-2021 | `G91 G28 Z0.` (raw Z value == 0) or G53 Z at the top of travel accepted before the first M06 | c + a (numbers) | Motion flags |

### B2. Control behaviour in the machine model

| Line | Hardcodes | Class | Profile / machine file |
|---|---|---|---|
| machine_sim.h:4-7, BUILD.bazel:8 | "the shop's 3-axis Haas" | d | — |
| machine_sim.h:37, 43-44; cc:427 | G52/G92 "Setting 33 HAAS" survives RESET | a/d | `offset.local_shift.style` |
| machine_sim.h:48-53; cc:2042-2054 | G53 is a rapid in machine coordinates with no length offset; axes without a word stay | b/a | `machine_coords` |
| machine_sim.h:75-83; cc:1342-1350 | M06: Z to the tool-change position with the old tool, then X/Y | a | `tool.change.sequence` |
| machine_sim.h:84-86; cc:1312-1379 | Setting 49 (profile-driven); comments and messages name "Setting 49" (1318, 1320, 1353, 1368-1369) | a (driven) / d | `tool.change.skip_same_tool`, label |
| machine_sim.h:87-94; cc:2055-2089 | G28: home = joint 0; without axis words every axis, Z-first also swept [WB p.47]; G91 X0 through the current point | a + b | `home.reference_return` |
| machine_sim.cc:462 | assumption text "G28 returns the named axes to machine zero (joint value 0)" | a/d | profile note |
| machine_sim.h:113-126; cc:729, 2167-2172 | positioning feed described as "the shop's Fusion post ... F300." | d (value from `shop_rules`) | — |
| machine_sim.h:178-211; cc:501-725; tool_changer.{h,cc} | only the umbrella carousel on the root link, straight slide | a (machine, not control) | machine file `tool_changer.type` (RFC 0010) |
| machine_sim.cc:40-41 | changer margins 50 mm and 1000 mm | c | stays |
| machine_sim.cc:1395 | "M06 stops the spindle" (boring-bar mode) | a | `stops_spindle_and_coolant` |
| machine_sim.h:305-309 | `ToolChangeXY` comment: "many Haas mills move only Z"; the default is unknown | d / c | — |
| machine_sim.cc:302-310, 1148-1158, 2858-2860 | `toolChangeXY`, `g28CancelsLengthOffset` and `blockDelete` read from the profile | (driven) | keys move with the profile |
| machine_sim.cc:1985, 1198-1225, 2115, 2270, 2538 | messages name M97/M98/M99, G43/G49, G91, M06, M19 | d | code text from the profile or from the program |

### B3. Cycle time (`engine/sim/cycle_time`)

| Line | Hardcodes | Class | Profile / machine file |
|---|---|---|---|
| cycle_time.cc:286-288 | a tool change is counted only when the tool number changes (Setting 49 ON always), **ignoring `skip_same_tool_change`**, which V4 honours. **Fixed**: a same-tool M06 reaches V8 as `kSameToolChange` and is timed per `CycleTimeModel::skipSameToolChange` from the machine file (unset: full change, stated) | a (**inconsistency**) | `tool.change.skip_same_tool` |
| cycle_time.h:38-50 | stub defaults from the "Classic Haas VF-series catalogue": rapid 25400, feed 12700, tool change 4.2 s "umbrella" | a | machine file `timing` (already), stubs named as such |
| cycle_time.h:93-94 | "Haas rapid override 5/25/50/100 %", "feed override 10..200 %" | a | profile `overrides` |
| cycle_time.h:97-106; cc:243-244, 304, 326-328, 368-377, 422-431 | Settings 10, 44, 57, 85 as model fields with shop defaults (85 = 0.254 mm) | a | profile settings (timing) |
| cycle_time.h:154-162; cc:129-133, 251 | H = T (Setting 15) and G43 active whenever a tool is loaded | a | use the interpreter's `hRegister` |
| cycle_time.cc:139 | `kHome` goes to 0 ("G28: machine zero") | a | `home.reference_return` |
| cycle_time.cc:199-202 | messages "setting 85", "setting 44" | d | labels |
| cycle_time.cc:479-482 | an unset dwell P is read as ms (stub) | a | `dwell.p_units` |
| cycle_time.cc:488; 243 | M01 timed only with `optionalStopSwitch`; `profile.optionalStop` **not mapped**. **Fixed**: `CycleTimeModel::optionalStop` from the machine file (unset: timed as a stop, stated) | a (gap) | `program.optional_stop.switch` |
| program_events.cc:35 | only "M08" counts as coolant-on time | a | `coolant.*` behaviour |
| calibration.h:5; cycle_time.h:18-19, 96 | "the shop's Haas", "shop-haas-settings.md" | d | — |

## C. Setup (`engine/sim/setup`)

| Line | Hardcodes | Class | Profile / format |
|---|---|---|---|
| hsim_setup.h:53-54; cc:433, 459 | `kMaxOffsetRegister = 200` "classic Haas" | a | profile `registers.h/d` |
| hsim_setup.h:246, 321; cc:436-448, 908 | work-offset codes G54..G59 and "G154 P1".."P99", canonical order | a | profile `registers.work_offsets` (job /4) |
| hsim_setup.h:87-149 | `ControllerProfile`: comments "Haas settings pages", Settings 9/40/43/58/52/49/27/33; `powerUpUnits` default mm; `blockDelete` default true | a + d | dialect settings declarations (RFC 0011 section 1) |
| hsim_setup.h:133-135; cc:382-385 | `g154_selects_work_offset` "(Haas software 12.02)" | a | `wcs.select_indexed.enabled` |
| cc:304, 713 | `controller` enum read (fanuc, haas, linuxcnc, grbl, siemens, heidenhain) ~~but never checked~~ **fixed**: the pre-run check refuses a controller with no row in `implementedDialects()` (`prerun_check.h`, the one data table), `unsupported_controller` | a (**gap**, RFC 0010 P5) | `controller_profile` reference |
| cc:351, 377-379 | `comp_style` {fanuc, yasnac}; `coordinate_system` {fanuc, haas, yasnac} | a | profile-declared enums |
| cc:347-402 | the fixed key list of `controller_profile` | a | keys declared by the profile |
| cc:789; h:186-201 | only `"umbrella"` | a (machine) | machine file changer types |
| cc:717-725 | `capabilities.cycles` read but not used by hsim (the interpreter accepts cycles not listed). **Fixed** per RFC 0011 decision 3: a post setting that never changes the simulation, checked as a subset of the dialect's cycles (`implementedDialects()`), `cycle_not_in_dialect` | a (**inconsistency**) | RFC 0011 decision 3 |
| hsim_setup.h:267-274 | reference tool scheme: "H = T, Setting 15", Haimer | a/d | shop rule / profile alarm |
| hsim_setup.h:339 | G52 at start "Setting 33 HAAS" | d | — |
| prerun_check.cc:31-110 | a third tokenizer (comments, `/`, DPRNT, letters) | a | dialect lexer |
| prerun_check.cc:157-162 | M6 is the tool change | a (number) | `tool.change` |
| prerun_check.cc:163-171 | M3/M4 and G74/G76/G77/G84 start the spindle | a (numbers) | behaviours `spindle.*`, `cycle.tap_rigid`, `cycle.fine_bore`, `cycle.back_bore` |
| prerun_check.cc:180-193 | work offsets by code: G54-59, G154 P1..99, G110-G129 "(Haas)" | a | `wcs.*` |
| prerun_check.cc:194-199 | M30/M2/M99 and M97/M98 reset the known tool | a (numbers) | `program.end`, `call.*` |
| prerun_check.cc:302-306 | message "Setting 33 HAAS" | d | label |
| prerun_check.cc:395-396 | "Haas power-up offset is G54" | a | `power_up.work_offset` |
| prerun_check.cc:536-570 | `buildSimulationInputs` maps each profile key to an `InterpOptions` field by hand (Settings 27, 33 in comments); comp style must be fanuc; `boltLineFirstHole` ~~never set~~ set from `g72_first_hole` | a | `compile(profile, settings)` |
| prerun_check.h:46, 56-62, 87-93, 176-185 | header lists the same codes | d | — |
| hsim_setup_writer.cc:114-120 | writes `coordinate_system: "haas"` | a | profile value |
| hsim_setup_writer.cc:205 | ~~writes `"type": "umbrella"` as a literal, not from `tc->type`~~ **fixed**: written from `tc->type` through the reader's name table (`toolChangerTypeName`) | a (small bug) | from the type |
| hsim_setup_writer.cc:216-243 | the fixed key list, Haas-centric names (g154, g76_g77) | a | profile-declared |

## D. Verify (`engine/sim/verify`)

| Line | Hardcodes | Class |
|---|---|---|
| posted_program_check.cc:22 | `kHome` is skipped as "returns go to machine home" | b |

There is no G/M or Haas knowledge otherwise. Its tests use Haas fixtures.

## E. Web API (`app/core_api/web`)

| Line | Hardcodes | Class | Profile |
|---|---|---|---|
| hsim_api.cc:965-967; h:236-237 | overrides (0,100] and (0,200], "Haas: rapid 5..100 %, feed 10..200 %" | a | profile `overrides` |
| hsim_api.cc:285-293; h:147 | display units from `powerUpUnits` "(Setting 9)" | a/d | `power_up.units` |
| hsim_api.cc:697-731, 753-755; h:52-72, 122, 273-279 | block-delete runs from the profile; strings name "/" and "Block delete switch" | (driven) / d | `lexical.block_delete` |
| hsim_api.cc:17; h:24, 32-42, 188-202 | comments and kinds named G187, G53, G28, M06, G84/G74, Settings 10/44/85 | d | — |
| hsim_scene.h:41-42 | M06 gap "Setting 49" depends on V8's tool changes (inherited B3's inconsistency; **fixed** with B3: V8's tool-change events now follow the same setting as V4) | a | follows B3 |
| hsim_scene.h:103-106 | display pacing fallbacks; `kDefaultToolChangeSeconds` (Haas umbrella stub) | a | machine `timing` |
| hsim_scene.h:12-21, 114-117, 172-207, 238; cc:418-420, 813-814, 1048-1063 | G28/G53/M06 segment names | d | behaviour names |
| hsim_cycle_time.h:15-21; cc:44, 47-55 | "Settings 10, 44, 57, 85 ... shop values assumed"; `machineFrameFromJob` (H = T) | a/d | profile timing settings; interpreter H |

## F. Browser app (`app/web`, brief)

These are mostly class d. The class a items:
- `units.js:5-6, 11, 14, 61-64`: "Haas: 4 decimals in inch, 3 in mm"; inch if the job or the
  control is inch. Profile: `display.decimals`.
- `app.js:14, 102`: default display units inch. Profile: power-up units.
- `setup_editor.js:86-104`: enum lists, with controller and coordinate_system including
  "haas". Profile: these come from the profile's declared settings.
- `setup_editor.js:171-191`: `power_up_units` sets the entry units.

Class d: `index.html` 4, 10 ("hsim: Haas program check"), 42-45, 116, 124, 218; app.js 57-58,
240-252, 251, 550, 563, 618; setup_editor.js 16, 65, 70-73, 77; setup_editor_view.js 54,
141-142, 264; offset_page.js 5, 12, 89-90, 414; offset_page_view.js 4; machine_model.js 19,
25-26; renderer.js 22; app/adapters/three/three_renderer.js 60, 230; program_view.js 5, 86;
result_model.js 15.

## G. Types and fixtures

| Line | Hardcodes | Class | Note |
|---|---|---|---|
| engine/types/machine.h:98 | `ControllerFamily controller = kHaas` default | a | frozen type; RFC 0011 leaves it (hsim stops reading it) |
| engine/types/machine.h:84 | the family enum | b | used by posts |
| engine/fixtures/fixtures.cc:116-161 | `genericHaasVmc`, controller kHaas | d (fixture) | — |
| engine/adapters/wasmtime/wasmtime_post_runtime.cc:26-33 | family names | b | posts |
| engine/sim/machine/test_setup.cc:98 | `coordinateSystem = kHaas` | test | uses the Haas profile |

## Summary by class

Counted by table row; a row may cover several lines or codes.

| Class | Rows | Where most of them are |
|---|---|---|
| (a) control behaviour | 112 | interpreter vocabulary, power-up, settings defaults; V4 re-parsing and its G28/M06 rules; cycle-time settings; setup register names and the key list |
| (b) generic G-code | 50 | motion, arcs, planes, comp geometry, cycle geometry, G98 level, subprogram stack (most A1 rows: the code stays generic, only its number moves to the profile) |
| (c) hsim policy | 13 | unused words, block combinations, tool below R, M06 alone, Z unknown after G53/G28 with G43, margins |
| (d) naming / message only | 22 | Setting numbers and "Haas" in comments, enums and messages; G-code names in display kinds (section F counted as one row) |
| already profile-driven | 2 | V4 and the API read the profile; only the key names move |
| test | 1 | test setup |

Many rows are mixed (for example "b + a": generic geometry, but a control-specific code or
parameter). They are counted under their first class.

Inconsistencies and gaps found while making this list. None of them changes a verdict today:
1. ~~Cycle time always skips a same-tool M06; V4 follows `skip_same_tool_change` (B3).~~ Fixed:
   V8 times a same-tool M06 per the same setting (on: none; off: full change; unset: full change,
   listed as a stub); the scene's M06 gap inherits it.
2. ~~`controller` is read and never checked (C; RFC 0010 Problem 5).~~ Fixed: pre-run issue
   `unsupported_controller` for a controller without a row in `implementedDialects()`
   (`engine/sim/setup/prerun_check.h`, today only `haas`); the K1 placeholder is refused with it.
3. ~~`capabilities.cycles` is read and never used by hsim (C).~~ Fixed per RFC 0011 decision 3:
   still never used by the simulation, but refused (`cycle_not_in_dialect`) when it names a cycle
   the dialect's row in `implementedDialects()` does not list.
4. ~~`profile.optionalStop` is not passed to the cycle-time model (B3).~~ Fixed: `modelFromMachine`
   maps it to `CycleTimeModel::optionalStop` (unset: M01 timed as a stop, listed as a stub).
5. ~~`boltLineFirstHole` has no machine-file key, so G72 is always refused in the pipeline (A5).~~
   Fixed: optional `controller_profile.g72_first_hole` (`unset` / `at_start_point` /
   `one_spacing_from_start`; absent = `unset`, G72 still refused); reader, writer, docs, tests.
6. ~~The writer writes `"umbrella"` as a literal (C).~~ Fixed: the writer writes the type from
   `ToolChangerSpec::type` with the reader's own name table; round-trip test `HsimSetup.ToolChangerKey`.
7. Three tokenizers (interpreter, V4 line words, pre-run scan) each carry the lexical rules
   (A2, B1, C).
