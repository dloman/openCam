# Shop Haas: control settings

Status: read from photos of the control's settings pages, 2026-12-21 (task H5, first part).

To collect the open values in one session at the machine, print
[machine-day-checklist.md](machine-day-checklist.md).

Applies to: `fixtures/hsim/machines/shop_haas_vmc.machine.json` (`hsim.machine/4`). The values
below are its `controller_settings`, the settings of the Haas classic controller profile
(`controllers/haas_classic.controller.json`); in the version 3 original
(`fixtures/hsim/v3/`) they were `controller_profile`, with H & T agreement in `shop_rules`.

The control is a classic Haas control (CRT, settings numbered up to 118). **It is set to inch
(Setting 9).** Everything in the hsim setup files is in mm, so the inch values on the screen
are converted here (1 in = 25.4 mm). The machine's serial number (Setting 26) is not recorded
in the repository.

Not yet seen: the software version (diagnostics page), and settings 89–102, 105–107 and 113.
These may not exist on this software version, or may be on a page that wasn't photographed.
The parameter pages (travel limits, rapid and feed rates) and the offset pages are still to come; the model, software version and options come from the ID plate and data checklist (below).

## Settings the simulator uses

| Setting | Screen value | In the machine file | Effect in hsim |
| --- | --- | --- | --- |
| 9 Dimensioning | INCH | `power_up_units: inch` | Programs start in inch. G20 is accepted, and G21 is "cannot verify" at its line, because the control would read its offsets in different units than the program |
| 15 H & T code agreement | ON | `h_must_match_t: true` | The control alarms when H differs from T, so hsim reports an H that is not the tool number as an error |
| 22 Can cycle delta Z | 0.0100 in | `g73_retract: 0.254`, `g83_clearance: 0.254` | G73 retracts 0.254 mm after each peck. G83 rapids back down to 0.254 mm above the last peck (Haas Mill Programming Workbook, 2005, p. 75) |
| 28 Can cycle act w/o X/Y | ON | (interpreter behaviour) | A G81–G89 block without X/Y drills at the current position. The interpreter already does this |
| 29 G91 non-modal | OFF | (interpreter behaviour) | G91 stays active until G90, which is what the interpreter does |
| 40 Tool offset measure | DIAMETER | `d_offset_measure: diameter` | D values are diameters; comp uses half |
| 43 Cutter comp type | A | `comp_startup: type_a` | The tool enters and leaves comp perpendicular to the first and last contour element |
| 52 G83 retract above R | 0.0051 in | `g83_retract_above_r: 0.12954` | Each G83 chip-clearing retract goes 0.130 mm above R |
| 58 Cutter compensation | FANUC | `comp_style: fanuc` | Matches the comp the interpreter models |
| 27 G76/G77 shift dir | X- | `g76_g77_shift: x_minus` | G76/G77 boring cycles shift the bar toward X- at the hole bottom (interpreter `boringShift`). With a boring bar in the job (`boring_bars`) the machine model also orients its insert there |
| 33 Coordinate system | HAAS | `coordinate_system: haas` | G52 and G92 behave the Haas way (interpreter `coordinateSystem`); the machine model applies the shifts. A G52 left on the control survives power-up, RESET and M30, so the job says what it is (`g52_at_start`) |
| 49 Skip same tool change | ON | `skip_same_tool_change: on` | An M06 that asks for the tool already in the spindle does nothing: the machine model moves nothing for it (only when the spindle tool is known) |
| 30, 78 4th / 5th axis enable | OFF | three-axis machine | No rotary axis words are accepted |
| 45–48, 80 Mirror image | all OFF | (none) | Mirror image is not modelled; all off matches |
| 71, 72 Default G51 scale / G68 rotation | 1.000 / 0.000 | (none) | G51 and G68 are refused by the interpreter |

Block delete (front-panel switch, not a setting): **the machinist runs it sometimes on and
sometimes off** (founder, 2026-12-22). The shop's post puts the tool check at the start behind
`/`, and the founder notes the post decides what block delete does (for the shop, "it stops on
each tool change"); that is the post's and the operator's choice, not hsim's. The machine file
therefore has `block_delete: "either"` (no longer a placeholder): every program with `/` lines is
checked with the switch ON and with it OFF, "verified" needs both, and each issue says the
position it occurs in (`docs/formats/hsim-setup.md`, "Block delete `"either"`").

The shop's CAM post (Fusion 360 "SBHX HAAS (pre-NGC)") and what hsim does with each block it
writes are in `docs/hsim/fusion-sbhx-post.md`. Three machine-file keys matter for it: the new
`g53_ignores_length_offset` (question 9) and `g28_cancels_length_offset` (question 4, only with the
post's G28 option). A third, `shop_rules.positioning_feed` (question 14), is the post's high feed:
G1 moves at or above it are checked as rapids against the stock.

## Settings recorded, not modelled

| Setting | Screen value | Why it does not change the check today |
| --- | --- | --- |
| 85 Max corner rounding | 0.0100 in (0.254 mm) | The control may cut inside a programmed corner by up to 0.254 mm. That is less than the 2 mm near-miss band, so a contact it could cause shows as a near miss. The cycle-time estimate (V8) uses it as the corner junction deviation; the machine file has no key, so it is assumed and listed as a stub (`docs/hsim/cycle-time.md`) |
| 64 T OFS meas uses work | ON | Changes what the TOOL OFFSET MESUR key stores as H. The shop sets H with a macro from the Haimer reference tool instead (question 1), so it does not apply |
| 35 G60 offset | 0.3000 in | G60 is refused |
| 44 Min F in radius CC | 50 % | Feed only: the cycle-time estimate (V8) uses it, assumed (no machine-file key, listed as a stub) |
| 57 Exact stop canned X-Y | OFF | Timing only (V8); no effect in the estimate (rapids end at rest) |
| 10 Limit rapid at 50 % | OFF | Timing only: the cycle-time estimate (V8) uses it, assumed (no machine-file key, listed as a stub) |
| 56 M30 restore default G | ON | Matters only for a program run twice in a row |
| 42 M00 after M06 | OFF | No stop after tool changes |
| 31 Reset program pointer | ON | Operator behaviour |
| 3, 4, 5 3D graphics, rapid path, drill point | ON | The control's own graphics settings. See the note below |
| 7 Parameter lock | ON | Parameters can still be read, just not changed |
| 81 Tool at powerdown | 1 | Tool changer behaviour at power-off |
| 116 Pivot length, 117 G143 global offset | 0 | Five-axis only |
| RS-232 (11–14, 24, 25, 37, 41) | 38400 baud, even, 1 stop, 8 data, XMODEM, LF only | For sending programs to the machine, not for simulation |

## The machine (ID plate and data checklist, photos 2026-12-22)

From the Haas ID plate and the "Vertical Data Checklist" inside the cabinet door. Serial numbers
are deliberately not recorded here.

| Item | Value | Used for |
| --- | --- | --- |
| Model | VF-3 (plate says "3"; confirmed by the founder 2026-12-22) | travel and rapid placeholders use the VF-3 catalogue (40 x 20 x 25 in, 710 in/min rapid, 500 in/min feed) until the parameter pages arrive |
| Built | 3/97 | the control is a classic Haas of that era: 1996-1998 manuals are the authority |
| Software | 9.24F; MON30 12-16-96; floppy 1.09; MoCon ROM 6.08 | `controller_settings.control` (answers question 3) |
| Spindle | CAT40 (founder, 2026-12-22; the checklist was misread as 50 taper / BT at first); 10,000 rpm (10K option, confirmed by the founder); 15/20 hp | `max_spindle_rpm` 10000; holders are CAT40 (template), spindle nose body still to measure |
| Tool changer | 20 pockets, umbrella (carousel) type, parks on the -X (left) side of the spindle and slides toward it at M06 (founder, 2026-12-22) | `tool_capacity` 20; `tool_changer` (umbrella, 20 pockets), geometry from photos, still placeholders (question 15) |
| Options | brushless servos, rigid tap, macros, coordinate rotation/scaling, through-spindle coolant, programmable coolant, quick code, 1000 blocks/s, floppy, 1 MB memory; no high-speed machining (so no G187 smoothing); a 4th-axis drive is fitted but no 4th axis is enabled; not probe ready (all confirmed by the founder 2026-12-22) | rigid tap: G84 is modelled as rigid; macros: the shop's touch-off macro (question 1). Macro programs (#variables, G65) are refused by hsim today. hsim models 3 axes: any A or B word is refused ("cannot verify") |

## Questions for the machinist

1. **How are tool lengths set?** Answered by the machinist (2026-12-22): **T1, the Haimer 3D
   taster, is the reference tool** and has H1 = 0 (measured with the probe pressed in until the
   dial reads zero-zero). G54 Z is set with the Haimer resting on the part surface at zero-zero.
   At the end of the warm-up cycle the uncompressed Haimer touches the table tool setter; the
   measured compressed/uncompressed difference is applied, and every other tool is touched off
   on the setter by a macro, so its H is its length minus the Haimer's (positive or negative).
   So H = L - Lref and part zero sits at machine Z = G54 Z - Lref, with Lref the Haimer's
   gauge-line-to-ball length at zero-zero. The setter's height cancels out and is not needed.
   Job files say this with
   `"tool_length_reference": {"kind": "reference_tool", "tool": 1, "gauge_length": Lref}`; hsim
   checks that H1 reads 0 and every other H plus Lref matches its tool's gauge length
   (`tool_length_mismatch`), and that the program never turns the spindle with T1 in it
   (`reference_tool_in_spindle`: an error on the M03 or spindle-turning cycle; loading T1 only
   to indicate is a warning). The shop template `fixtures/hsim/jobs/shop_template.job.json` is
   set up this way, in inch. (The founder's first answer, 2026-12-21, read as "H is a machine Z
   reading on the setter"; the `table_setter` kind for that scheme stays available.)
   Setting 64 does not matter here: the macro, not TOOL OFFSET MESUR, writes the H values.
   **Still open:** Lref itself (measure one tool's real gauge length and subtract its H:
   Lref = L - H), and a photo of the tool offset and work offset pages for one job to confirm
   that H1 reads 0 and the other H values are small, as this scheme predicts.
2. ~~Does G83 rapid back down to Setting 22 above the last peck?~~ Answered yes by the Haas
   Mill Programming Workbook (2005, p. 75); the machinist may still confirm.
3. ~~What software version is on the diagnostics page?~~ 9.24F, from the data checklist in the cabinet (2026-12-22).
4. **Does G28 cancel the tool length offset (G43)?** The 2005 workbook says only that G28
   ignores it [p. 47]; later Haas manuals list G28 among the codes that cancel it. The
   machinist (2026-12-22) will check: the control dates from **1996-1998**, so a manual of that
   age is the authority, not the 2005 workbook. Machine file key `g28_cancels_length_offset`,
   `"unset"` (and a placeholder) until answered. Until then a Z move after a G28 made with G43
   active, before the next G43 H or G49, is "cannot verify", and so is a G91 Z after G28 Z.
   Test on the machine: with G43 H<n> active, run `G91 G28 Z0.` and look at the position page
   (does it still show the length offset?).
5. ~~What do X and Y do at M06?~~ Answered by the machinist (2026-12-22): **X and Y stay put.**
   The shop machine file has `tool_change_xy: stay`.
6. **What path does G12/G13 take?** The manual gives the words but not the lead-in. hsim's
   assumed path (key `circular_pocket_path: semicircle_lead_in`): from the centre, a half circle
   (diameter = path radius) to the +X side of the finish circle, the full circle, a half circle
   back to the centre; G12 clockwise, G13 counter-clockwise. Run `G13 I15. D0 F200.` (or the
   shop's own G12/G13 line) in the control's graphics mode and compare. Until confirmed G12/G13
   are "cannot verify". Also: does the shop use K and Q (multi-pass)? hsim refuses them because
   the step between circles is not documented; and please confirm from the shop's manual which
   of I and K is the first circle and which the finished one (hsim reads I as the finish
   radius when there is no K, as the 2005 workbook's single-pass examples do).
   Machinist (2026-12-22): would have to try it. The lead-in is not a setting or parameter, so
   the settings photos cannot settle it; it stays `"unset"` until tried in graphics mode.
7. **Which way does a boring bar's insert point after M19?** Machinist (2026-12-22): not known
   offhand. `boring_bars[].insert_direction_deg` stays `"unset"`, so G76/G77 shifts are
   "cannot verify". Setting 27 (G76/G77 shift direction) is X- per the settings photos
   (confirmed by the machinist).

8. **Does a DPRNT line ever hold the program?** The shop's Fusion post writes `DPRNT[...]`
   status lines (wrapped in `G103 P1` / `G103 P0`) at the start, at every operation and at the
   end. hsim accepts a DPRNT with plain text as serial output that moves nothing and does not
   wait (ASSUMPTION in `gcode_interpreter.cc`). Please confirm that programs run straight
   through these lines with nothing connected to the RS-232 port (or say what is connected).
9. **Does `G53 G0 Z0.` ignore the tool length offset while G43 is on?** The Fusion post
   retracts between tools and at the end with `G53 G0 Z0.` and no G49 (the workbook always shows
   `G53 G49`). Test at the control: make a tool with a non-zero H active (`G43 H<n> Z<safe>` in
   MDI), then MDI `G53 G0 Z0.` and read the POS page in machine coordinates: Z 0 means the
   offset is ignored (`g53_ignores_length_offset: true`); Z = -H (or an over-travel alarm) means
   it is applied (`false`, not modelled). Until answered every program from this post is "cannot
   verify" at its second G53 retract.
   Machinist (2026-12-22): expects that `G53 Z0` with an H > 0 active would drive Z past its
   limit, so the control would alarm instead of moving. That contradicts the post's default
   (G53 G0 Z0. before every M06 with G43 still on), so either the shop's post is set to "use
   G28" (retracts are `G28 G91 Z0.`) or G53 ignores H on this control. One program as the post
   writes it (the line before an M06) settles it. The key stays `"unset"` (refused, cannot
   verify) until then.
10. **Does software 9.24F know G187?** Only if the post's G187 option is turned on (it is off by
    default). hsim accepts `G187 P1`-`P3` as notes and refuses `G187` without P; on a control
    without G187 the program would alarm at that line.
11. **What does `#3006=1 (message)` do on this control?** The post writes it for Fusion's
    "print message" manual NC command. hsim refuses it (macro variable). If the control stops as
    for M00 (spindle and coolant off, cycle start to continue), it could be modelled as M00.
12. **Is repeat rigid tap (parameter 57 bit 6 on this generation) on?** Only for Fusion's tapping
    with chip breaking, which the post writes as repeated G84 blocks at one hole. hsim models each
    block as a full tap from R; if the parameter is off the control would alarm or behave
    differently.
13. **Which Fusion post properties does the shop change from the defaults?** Partly answered
    (founder, 2026-12-22): the defaults are not known; the shop sometimes runs with block delete
    on (now checked both ways, above). hsim's table
    (`docs/hsim/fusion-sbhx-post.md`) assumes the defaults: G1 F300. for multi-axis rapids, G53
    retracts, tool check at the start, preload, M1, home position centre. Also: Fusion work
    offsets 7 and up come out as `G154 P`, which on 9.24F is not a work offset (hsim refuses it).

14. ~~What is the post's high feed in Fusion?~~ Answered from the shop's own post file
    (2026-12-22): the high feed is fixed in the post at **300 in/min** (not a post-dialog
    property), so `shop_rules.positioning_feed` is 7620 mm/min and no longer a placeholder. Still
    worth knowing: is "use G0" ever turned on in the post dialog (then rapids are real G0 and
    this rule does not fire), and does the shop ever cut at or above 300 in/min outside canned
    cycles (such a cut would be reported as a rapid into stock)? The founder did not know the
    post defaults; one program as the post writes it would show them.

15. **Tool changer geometry (umbrella carousel).** At M06 the carousel slides in over the spindle
    with the other tools hanging from it; hsim checks that nothing on the table (vise, fixtures,
    tall stock, the tool setter) is under that envelope at the table position of each M06
    (`tool_changer_contact`). Estimates from the founder's photos (2026-12-22, tape, machine off,
    Z believed at home; all still placeholders in the machine file, so every M06 is checked only
    against a bound and a run cannot be "verified"):
    - pocket blocks (lowest point of the carousel) 22 1/4 in above the table top, disc underside
      23 1/8 in, spindle nose face 23 1/8 in: `underside_z` -22.2 mm (7/8 in below the gauge line,
      taken at the nose face);
    - diameter about 26 7/8 in (tape across the carousel, 26 3/4 - 27 in): 683 mm;
    - parked: spindle axis to the nearest point of the rim 7 1/2 in, so the centre is about
      21 in (533 mm) to -X; nearest hanging tool 10 in, the next 12 1/4 in from the spindle axis;
      pocket circle radius about 11 in, so slid in the centre is about 279 mm to -X (derived, not
      measured). Y offsets taken as 0.
    To confirm, **with Z at the tool-change position** (MDI `G91 G28 Z0.` or jog Z home):
    (a) table top to the spindle nose face and to the bottom of the pocket blocks; (b) the
    carousel's outer diameter over the pocket blocks; (c) spindle axis to carousel centre in X and
    Y, parked; (d) the same slid in (stop a tool change part-way, or ask the Haas service manual
    for the carousel travel); (e) does the head move up further during the exchange (it only adds
    clearance; hsim does not need it). **Tools from other jobs** stay in the carousel. hsim
    sizes the hanging tools from the job's tool list plus every other H register in the job file,
    so copy the whole TOOL OFFSET page into each job (founder: photo of the page to come). A tool
    loaded without being touched off, or with a stale H, is not seen. A real tool-management
    mechanism (which tool is in which pocket, with its holder) is planned for later.
16. **Renishaw TS27R tool setter** (permanent, right rear of the machine table, base on the
    table): modelled as a table body `tool_setter`, a placeholder box from the founder's photos
    (0.5 - 7 in left of the table's right edge, 0.75 - 5 in forward of its rear edge, 0 - 4 in
    above the table top; stylus disc about 3 3/4 in above the table, 5 1/2 in from the right edge,
    2 in from the rear). Confirm the box, and the table body's own edges it is placed from. The
    black two-button box on a cable in front of the setter is the vacuum table's switch (about
    3 1/4 in tall to the top of its button, 1 - 2 1/2 in from the table's right edge, 7 1/2 - 11 1/2
    in forward of the rear edge; founder's photos). The vacuum plate (25 in in X, 18 in in Y,
    3/4 in thick, measured) is often on the machine but not always: plate and switch are job
    fixtures, not machine bodies; see `fixtures/hsim/jobs/shop_vacuum_template.job.json`.
17. **P-Cool nozzle box** on the right (+X) side of the spindle head: a placeholder head body
    `pcool_nozzle_box` (about 5 x 5 in, from 1/2 in above the nose face up, starting about 4 in
    right of the spindle axis; Y position and height guessed). Confirm its size and position. The
    flexible coolant lines hanging beside the spindle are not modelled and can reach lower.

## The control's graphics mode

Settings 3–5 show that the control has the classic Haas graphics mode, which plots the
programmed path. It does not show the machine, the vise, the tool holder or the stock, and
it checks no collisions. hsim's checks (fixtures, holder and shank, spindle nose, travel limits,
offsets) are the ones the control does not have.
