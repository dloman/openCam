# hsim qualification and release gate

Status: proposed (task V9, first slice, 2026-12-21). Needs founder review before it is used.
Applies to: hsim, the browser simulator for the shop's 3-axis Haas (decision 0009).
Owner: V9. Assets: `tests/hsim/` (fault set, clean set, runner).

hsim may be used as **the first check before a program runs on the Haas** only after a release
passes every gate below and the founder and the machinist sign the release record. Until then
the shop keeps its current practice: air cut first, single block, feed and rapid override.
Even after release, first runs of new programs still use single block and overrides
(decision 0009, rule 6).

## 1. The gates

A release passes only when all of these hold for the exact build being released (same commit,
same WebAssembly bundle):

| # | gate | evidence |
|---|---|---|
| G1 | Every fault-injection case is detected on its line, and none is pending | CI log of `bazel test //tests/hsim/...` plus the same set run in the web build |
| G2 | The clean set reports no issues, or each issue is explained and fixed | CI log; list of explained issues |
| G3 | Air-cut correlation on the real Haas within 0.01 mm at every compared block, for at least ten programs | signed correlation sheets (section 4) |
| G4 | Fail-closed audit reviewed, every path closed or justified | completed checklist (section 5) |
| G5 | Identical results in Chrome, Firefox, Edge, and the native test build | hash table (section 6) |
| G6 | Fuzzing of the interpreter (V6) finds no crash, hang, or silent acceptance | CI fuzz job log |
| G7 | Founder and machinist sign the release record | section 7 |

Any failed gate blocks the release. There is no partial release and no waiver for G1, G3 or G4.

## 2. Fault-injection set (G1)

The set lives in `tests/hsim/manifest.json` with one program per fault in `tests/hsim/faults/`,
run on the V7 machine and job files in `fixtures/hsim/` (`docs/formats/hsim-setup.md`; manifest
format in `tests/hsim/README.md`). It covers every fault
class in tasks/V9.md: rapid into stock, rapid through a vise jaw and a clamp, holder into a deep
pocket wall, shank rubbing above the flutes, spindle nose into the vise, Z over-travel from a
wrong H, X over-travel from a wrong G54, G43 without H, wrong D on cutter comp, comp gouge on a
small inside corner, spindle off while feeding, feed missing, G91 left on, arc in the wrong plane
(two cases), inch program on a metric setup, peck depth past the hole bottom, subprogram not
found, unknown code. Added for the shop's setup (2026-12-21): wrong H and a mistyped H with a
table tool setter, the setter height forgotten, G21 on an inch control, an inch job file typed in
mm, a G70 bolt-hole circle into a clamp, a G13 pocket into a vise jaw, a G76 shift into the bore
wall, a G83 R plane below the top with Setting 52, a feed after M06 without M03, a G53 Z retract
typed too low, and wrong offsets from G10, G52 and G92. Each has a clean counterpart.

Rules:

1. Each case names the issue kind and the exact source line hsim must report. Detecting it on a
   different line is a miss.
2. The runner fails if any available case is missed, if a fault class is removed, or if a
   pending case that fails closed today stops doing so.
3. For release, the runner must report **zero pending cases**: every card the cases need (V4,
   V6, V7) is done and linked.
4. The same set must also pass in the web build (A4), loaded through the user interface's file
   path, not only in the native test.
5. When a crash or near miss happens in the shop that hsim should have caught, add it as a new
   case before the next release.
6. Case programs are hand-written and never run on a machine. They are test inputs only.

Status (2026-12-21, after the runner moved to the product pipeline: V7 pre-run, V1/V6
interpreter, V4 machine simulation with FCL, as the web app composes it): **31 of 34** cases
detected on their line. 3 pending, each failing closed on a stated line, none silent: F11
(`program_error` on line 18, wants `comp_interference`, V6), F14 (`cannot_verify` on line 21,
needs machine home after G28 in V6 and the tool-change X/Y move confirmed in V7), F27
(`cannot_verify` on line 14, needs the G12/G13 path key in V7). F10 is detected by the V7 pre-run
shop rule (D must equal the tool), not by a model of the gouge; F21-F23 by the tool length check
against the table setter. F28 is detected, but V4 models the boring bar as a round cutter, so it
would flag any G76 shift (see C10). See the status table in `tests/hsim/README.md`.

Status (2026-12-22, pending cases closed): **35 of 35** detected on their line, none pending.
F11 is the interpreter's comp interference alarm (`comp_interference`, the inside arc smaller
than the comp radius); F14 the Z over-travel on line 23 (machine home after G28 and
`g28_cancels_length_offset`, `tool_change_xy` in the test machine file); F27 the G13 pocket into
the fixed jaw (`circular_pocket_path`). The three keys are `"unset"` placeholders in the shop's
machine file until the machinist answers (`docs/hsim/shop-haas-settings.md`, questions 4-6);
with them unset the same programs stay "cannot verify" on their lines (runner test
`UnsetMachineKeysFailClosed`).

Status (2026-12-22, positioning feed): **36 of 36** detected on their line, none pending; 16 of 16
clean cases verified. New F36: a Fusion-style `G1 F300.` positioning link through the stock,
detected as `rapid_into_stock` since V4 checks moves at or above the machine file's
`shop_rules.positioning_feed` as rapids. The shop file has the post's default (300 in/min) as a
placeholder until the post setting is confirmed (`docs/hsim/shop-haas-settings.md`, question 14).

7. Interpreter refusals are classified by the interpreter's stable `RefusalKind`, not by its
   message text (one documented exception until V6 adds a kind: G43 without H).

## 3. Clean set (G2)

The clean set is programs that are known to be good, so any issue hsim reports on them is a false
alarm. It starts with the programs in `tests/hsim/clean/` (one clean counterpart per fault
class that has a fixable form) and grows to the V6 corpus: every
real shop program the founder supplies that has run on the Haas without trouble, with its real
setup (offsets, tools, workholding) entered through V7.

- Each clean program must report no issues and no "cannot verify" (V4 near-miss and feed
  warnings are shown but do not fail it). A clean program hsim cannot verify yet is listed as
  pending with the card it waits for; it must fail closed until then and blocks the release like
  a pending fault case. Today (2026-12-22): 16 of 16 verify, none pending (C09 with the test
  machine's assumed G12/G13 path; C10 since V4 models the boring bar's insert).
- A false issue is not waived. It is explained (hsim bug, wrong setup data, a control setting
  missing from the machine profile), fixed, and the program re-run. The explanation goes in the
  release record.
- A clean program that turns out to have a real problem moves to the fault set.

## 4. Air-cut correlation on the real Haas (G3)

Purpose: show that hsim puts the machine where the control puts it, block by block, with the
shop's real offsets, on the shop's real control. This tests the interpreter, the machine
profile (settings), the offsets path (G54 + H), canned-cycle expansion, and cutter
compensation against the control itself.

### 4.1 Choosing programs and blocks

Use at least ten programs. Together they must include:

- openCam output, hand-written programs, and other-CAM programs;
- at least two tool changes with G43 H, and at least two work offsets (G54 plus one of G55-G59 or
  G154 P);
- G81/G82/G83/G73 cycles with G98 and G99, and G84 if the shop taps;
- G02/G03 arcs in XY with I/J and with R, and a helix;
- cutter compensation G41/G42 with lead-in and lead-out;
- M98 subprograms and M97 local subroutines, if the shop uses them;
- G28 returns, and a G91 section.

In each program pick 10 to 20 compare blocks, chosen before the run and written on the
correlation sheet:

- the G43 block and the first feed block after every tool change;
- the R level and the final Z of the first and last hole of each canned cycle;
- the end of every arc and helix in the first contour of each tool;
- the comp start-up block, one block mid-contour, and the comp cancel block;
- the first block after every M98/M97 return and after every G28;
- the first block after any change of work offset, G91/G90, or G20/G21;
- the last cutting block of each tool.

### 4.2 Preparing the comparison sheet

1. Enter the job's real setup in hsim (machine profile, work offsets, H and D tables, tools,
   stock, fixtures) exactly as on the control. Print the offset pages hsim used.
2. Choose an **air gap** large enough that the deepest point of the program clears the stock and
   every fixture with margin: at least the program's deepest Z below the part top plus 25 mm.
   Record it.
3. In hsim, raise G54 Z (and every other work offset used) by the air gap, run the program, and
   confirm hsim reports **no contact of any kind** in the raised setup. If it reports any,
   increase the air gap.
4. Print the sheet: for each compare block, the source line, the block text, and hsim's position
   at the end of the block in work coordinates and in machine coordinates, to 0.001 mm.

### 4.3 Running on the machine

Safety steps, in this order, every time:

1. Two people: the machinist at the control, a second person reading and recording.
2. Load the program and verify it is the same file hsim ran (compare program number and line
   count; a checksum when the control can show one).
3. Raise the work offsets by the recorded air gap: write the original G54 Z (and the others
   used) on the sheet, add the air gap, and have the second person check the typed values.
4. Rapid override at its lowest step (5 % on the Haas, or 25 % if the control has no 5 %), feed
   override at 10 % to start; raise only when the first moves of each tool are confirmed.
5. Coolant off. Spindle on at the programmed speed or the lowest safe speed the machinist
   chooses, so the program runs as written (some controls alarm on feed moves with the spindle
   stopped).
6. **Single block on** for the whole first run. Hand on Feed Hold; E-stop in reach. Doors closed.
7. Before each tool's first move, the machinist watches the Distance To Go page and confirms the
   tool is heading where expected. If anything is unexpected: Feed Hold, then Reset, and stop the
   correlation.

### 4.4 Reading positions

- At each compare block, press Cycle Start once in single block, wait until all motion stops and
  Distance To Go reads zero on every axis, then read the position pages (POSIT on the Haas):
  the **Work** page (G54 coordinates, which include the air gap) and the **Machine** page.
- Read all three decimal places. Photograph the screen as well as writing the numbers.
- In a canned cycle, note how the control stops in single block (after each hole, or after
  each step of the cycle); record the control's behaviour on the sheet so V6's profile matches it.
- After the run, restore the original work offsets and have the second person check them against
  the values written on the sheet.

### 4.5 Comparing

- For each compare block and each axis, compute control minus hsim in work coordinates and in
  machine coordinates (hsim's numbers from the raised setup).
- **Pass:** every difference is within **0.01 mm**.
- **Fail:** any difference above 0.01 mm, or any block where the control alarmed and hsim did not
  (or the reverse). Stop correlating that program. Record the block, both positions, and the
  likely cause (hsim bug, setup entry error, control setting missing from the profile). Fix and
  repeat the whole program. A failure that is not explained and fixed blocks the release.
- The machine-coordinate comparison is not optional: it is what proves the offset path
  (G54 + H) that wrong-offset crashes depend on.

### 4.6 Correlation sheet (one per program)

```text
Program: ____________  file checksum: ________  hsim build: ________  date: ________
Setup file: __________  air gap: ______ mm
Original G54 Z: ________  raised to: ________  restored and checked by: ________

line | block text | hsim work X Y Z | control work X Y Z | hsim mach X Y Z | control mach X Y Z | max |diff| | ok
-----+------------+-----------------+--------------------+-----------------+--------------------+------------+---
     |            |                 |                    |                 |                    |            |

Control behaviour noted (single block in cycles, alarms): ____________________________
Result: PASS / FAIL        Machinist: __________________  Recorder: __________________
```

## 5. Fail-closed audit (G4)

Decision 0009, rule 1: hsim says "verified" only when it modelled every block. This audit lists
every path where hsim could say "verified" without having modelled something. Each item must be
**closed** (hsim stops with "cannot verify" and the line, or models it exactly and has a test) or
**justified** in review (why it cannot hide a crash), with the reviewer's initials.

Checklist (extend it whenever a card adds a feature):

| # | path | what to check | known state at this slice | closed / justified | reviewer |
|---|---|---|---|---|---|
| A1 | Unknown G or M code | stops with the line | interpreter rejects unsupported codes (F20) | | |
| A2 | Unknown address letter, malformed number, unbalanced comment | stops with the line | rejected by the parser | | |
| A3 | Words the active plane or code does not use (J in G18, P on G01) | stops, or the control's documented behaviour from the profile | ignored silently today (F16 fails closed only through V2) | | |
| A4 | Settings-dependent behaviour (G28, P units, peck clearances, arc tolerance, inch/metric default, Setting 40) | read from the machine profile, none hard-coded | V7 machine file `controller_profile` feeds block delete, G73/G83 clearances, arc tolerance, nesting limit, Setting 40, comp start-up (`buildSimulationInputs`; web app and runner); `unset` values make the codes that need them stop; power-up inch is "cannot verify". G28 behaviour and dwell P units are not from the profile yet | | |
| A5 | Macro variables `#`, G65 | "cannot verify" until a macro card exists | `#` rejected as an unknown letter | | |
| A6 | Subprograms M98/M97/M99 | modelled, or "cannot verify" when not loaded | V6 models M97/M98/M99; an M98 program the job does not supply stops on its line (F19 detected). Web app: a job subprogram whose file is not opened is "cannot verify"; any M97/M98 call makes the run "cannot verify" because G43/H is not tracked through calls yet | | |
| A7 | Block delete `/` | the switch state is part of the setup and shown in the result | read from the machine file (`block_delete`: `true`, `false`, or `"either"`, checked both ways); shown in the result (`blockDelete`: setting, runs, the position of each issue) | | |
| A8 | Optional stop M01, program stop M00 | no effect on motion; justified | ignored | | |
| A9 | Positions unknown after power-up or G28 | motions from an unknown position are modelled (machine home known, V7) or "cannot verify" | V4: every axis is unknown at program start and after M06 X/Y; a motion from an unknown position is simulated only when vertical separation proves it clear, otherwise "cannot verify" (F14: with the machine file's `tool_change_xy` and `g28_cancels_length_offset` set, machine home after G28 is placed and the over-travel on line 23 is detected; unset, it fails closed on line 21) | | |
| A10 | G28 / home motions | modelled through the intermediate point to machine home | V4 sweeps G28 through the intermediate point to machine zero (straight, dog-leg, and Z first for G28 without axis words) | | |
| A11 | Tool not in the setup | stops before the run (V7) | V7 pre-run `unknown_tool` error on the T line; the web app then says "cannot verify" | | |
| A12 | H or D register missing or not matching the tool | stops before the run (V7) | V7 pre-run: H/D register not set or zero, H and D not equal to the spindle tool (shop rules; F10 detected), work offset Z0 with each H outside Z travel (F07 refused on the G43 line), and H minus the table setter top compared with the tool's gauge length (`tool_length_mismatch`: F21 wrong H, F22 mistyped H, F23 setter height forgotten, all detected) | | |
| A13 | G43 without H; G49 / no length comp when moving | profile behaviour, flagged | interpreter refuses G43 without H on its line (F09 detected as `missing_length_offset`). Web app: a Z move without G43 or with H not equal to the tool is "cannot verify" (lexical check, main program without calls) | | |
| A14 | Cutter compensation | modelled as the control does it, alarms reproduced | V6 models G41/G42 with Setting 40 and the start-up type from the machine file; the inside-arc interference alarm stops on line 18 of F11 (`comp_interference`, RefusalKind kCutterCompInterference) | | |
| A15 | Arcs outside XY, helices | modelled or "cannot verify" | V2 refuses non-XY arcs, which fails closed | | |
| A16 | Motions outside the stock box | checked against fixtures and machine bodies (V4) | V4 checks every tool part and the spindle bodies against the job's fixtures and the machine bodies (F02, F03, F06, F18, F26 detected); G12/G13 checked with the machine file's `circular_pocket_path` (F27 detected; the shop file leaves it unset) | | |
| A17 | Non-flute contact (shank, holder profile, spindle nose) | V4 contact with the real geometry | V4 checks shank, holder profile and spindle nose against the stock mesh (F04, F05 detected; F06 spindle nose against the vise). A boring bar is modelled as a full round cutter, so a G76/G77 shift shows as a gouge (C10 false alarm, pending) | | |
| A18 | Axis travel in machine coordinates | V4 with V7 offsets | V4 checks travel on every motion in machine coordinates (F07, F08 detected; F25 too); V7 pre-run refuses offsets outside travel first | | |
| A19 | Work coordinate changes G10, G52, G92, G53, G54.1/G154, G51, G68 | modelled or "cannot verify" | V4 applies G53 (machine coordinates), G10 L2/L20/L10-L13, G52 and G92 (Setting 33 HAAS from the machine file); F31-F34 detected, C13-C16 verify. G51/G68 refused; V7 pre-run marks G154 without P "cannot verify" | | |
| A20 | Inch/metric G20/G21 against the control setting | compared with the profile | power-up units come from the machine file (Setting 9); G20 on an mm control (F17) and G21 on an inch control (F24) stop on their line; an inch job file is converted at load, and one typed in mm is caught only through its offsets (F25) | | |
| A21 | Spindle stopped or reversed while cutting | flagged | V4 reports `spindle_off_feed` on feed moves with the spindle stopped, including after M06 (F12, F30 detected), and with M03/M04 at S0; M03/M04 with no S word since program start is "cannot verify" | | |
| A22 | Feed rate zero or missing; F in G93/G95 | stops | G01 without feed stops (F13); G93/G95 rejected | | |
| A23 | Program without M30/M02, or text after M30 | warning shown; text after the end not silently dropped | warning only; lines after M30 ignored | | |
| A24 | Errors inside a check (library limits, resolution) | the whole result becomes "cannot verify", never a partial pass | V4 returns an error or a cannot-verify issue; the runner turns a simulation error, a status other than verified without a blocking issue, or motions not all simulated into `cannot_verify` | | |
| A25 | Crash, out-of-memory, or timeout in the WebAssembly build | the UI shows "cannot verify", never a stale result | A4: the engine is built with wasm exception handling, so an exception becomes "cannot verify"; an abort is reported by the worker as "cannot verify"; results of superseded runs are dropped; a result with another API version is refused | | |
| A26 | Result screen | "verified" only with zero issues, zero "cannot verify", and blocks modelled = blocks in the file, both counts shown | A4: "verified" needs zero pre-run issues (any pre-run error is "cannot verify"), zero simulation issues, and every motion accounted for; counts not yet shown on screen | | |
| A27 | Height-map limits (cell size, bottom of stock) | stated in the result; no false "verified" from resolution | cell size stated in the result's assumptions (the check runs at 0.25 mm, `SimOptions::stockResolution`; 0.5 mm is only the display grid). The statement understates the limit: contacts up to 0.36 mm deep and walls under 0.25 mm can be missed, see [stock-resolution.md](stock-resolution.md); the stock-bottom artifact is fixed in V2 | | |
| A28 | Machine data that is not measured | every run "cannot verify" until each value is measured and reviewed | V7 `placeholders` give one `placeholder_data` issue each; the web app shows the list and "cannot verify" for the shop Haas file | | |
| A29 | Machine bodies from STL files | loaded and checked, or "cannot verify" | the web app has no STL reader yet: any STL body is "cannot verify" | | |
| A30 | Haas cycles that need a setting (G12/G13 lead-in, G76/G77 Setting 27, G72 first hole) | "cannot verify" until the machine file gives the value | G76/G77 read Setting 27 from the machine file (F28 detected; C10 pending on the boring insert model); G12/G13 read `circular_pocket_path` from the machine file (F27 detected, C09 verifies on the test machine; `"unset"` in the shop file: cannot verify) | | |

## 6. Determinism across browsers (G5)

1. Build the release bundle once (A4). Record the commit and the bundle's SHA-256.
2. Run the full fault set, the clean set, and the correlation programs:
   - in the native test build (`bazel test //tests/hsim/...` plus the result export tool A4
     provides);
   - in the current stable Chrome, Firefox and Edge on the shop PC (record each version), loading
     the same files through the user interface.
3. Export each run's results as the canonical JSON A4 defines (issues sorted by line, then kind,
   then bodies; numbers printed with fixed precision) and compute SHA-256 per program.
4. Every hash must match across the four columns. Any difference blocks the release until the
   cause is found (typically floating-point contraction, a different library path, or iteration
   order) and fixed.

```text
program | native | Chrome ____ | Firefox ____ | Edge ____ | same?
```

## 7. Release record (template)

Copy this into `docs/hsim/releases/<version>.md` for every release and fill it in completely.

```text
hsim release record

Version: ____________   Commit: ____________   Bundle SHA-256: ____________
Date: ____________
Machine: ____________ (control generation and software version: ____________)
Machine profile file and version: ____________

G1 Fault set: ___ of ___ cases detected on their line; pending: ___ (must be 0)
   CI run: ____________   web build run: ____________
G2 Clean set: ___ programs, ___ issues, all explained and fixed: yes / no
   Explanations: ____________
G3 Air-cut correlation: ___ programs, ___ compare blocks, max difference ______ mm (limit 0.01)
   Sheets attached: yes / no
G4 Fail-closed audit: ___ items, all closed or justified: yes / no   Reviewed by: ________
G5 Determinism: native / Chrome ___ / Firefox ___ / Edge ___ all identical: yes / no
G6 Fuzzing: CI job ____________, hours ______, findings: ____________

Open limitations (things hsim does not check; shown to users in the app):
  - ______________________________________________
  - ______________________________________________

Conditions of use: first runs of new programs still use single block, feed override and
rapid override until the founder lifts this in writing.

Founder:    ______________________   signature ______________   date ________
Machinist:  ______________________   signature ______________   date ________
```
