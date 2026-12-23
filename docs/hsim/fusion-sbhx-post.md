# The shop's Fusion 360 post and hsim

Status: 2026-12-22. What the shop's post can write, and what hsim does with each block today.

The shop's programs come from Autodesk Fusion 360 with the post "SBHX HAAS (pre-NGC)", revision
42473 (2019), a shop-modified copy of the generic Haas pre-NGC post. The post file is copyrighted
by Autodesk and is **not** in this repository. Everything below is a description, in our own
words, of the blocks it writes; nothing is copied from it. The test programs in
`fixtures/hsim/fusion/` were written by hand in the same style (README there); they are not post
output.

The control is the shop's 1997 Haas VF-3 (classic control, software 9.24F, inch).

## How to read the tables

- **modelled**: hsim simulates the block (and "verified" is possible).
- **refused**: hsim stops with "cannot verify" (or a program error) on the line of the block,
  with the reason in the message. The run is never "verified".
- **not by default**: the post writes it only when a post property is changed from its default,
  or for an operation type the shop may not use. The hsim status is given for when it appears.
- **needs key**: modelled only when the named machine-file key has a value; until then refused on
  its line.

The status is what `tests/hsim/fusion_post_test.cc` and `engine/sim/interp/haas_dialect_test.cc`
(suite `FusionPost`) check.

## Defaults of the post that decide the output

| Property (default) | What it changes |
| --- | --- |
| use G0 for multi-axis rapids (**off**) | Rapids that move more than one axis are written as `G1 ... F300.` (inch; 3000 in mm). Single-axis rapids stay `G0`. |
| use G28 for retracts (**off**) | Z retracts are `G53 G0 Z<retract plane>` (with `G90` in front when the program is in G91); on: `G28 G91 Z0.` then `G90`. X/Y at the end always use G53. |
| preload tool (**on**) | A lone `T<next>` block after the tool's first G43 positioning. |
| cycle tools at start (**on**) | A block-deleted tool check after the header (below). |
| optional stop (**on**) | `M1` before every tool change except the first. |
| home position centre (**on**) | At the end X goes to the middle of the stock in **work** coordinates (`G0 X..`, or `X..` with G0 modal), then `G53 G0 Y0.`. Off: `G53 G0 X0. Y0.`. |
| sequence numbers (**on**, start 10, step 5) | Every block gets N; comment lines, DPRNT lines and blank lines do not. |
| write tools (**on**), write machine (**on**) | Comment lines only. |
| G187 (**off**), subroutines (**off**), parametric feed (**off**), G95 tapping (**off**), G73 accumulated depth (**off**), safe start (**off**), fast tool change (**off**), chip conveyor (**off**), measure tools at start (**off**), radius arcs (**off**) | See the tables. |

## Header and start

| Block pattern | hsim today |
| --- | --- |
| `%` first and last line; many blank lines after the last `%` | modelled (ignored) |
| Shop addition: `G103 P1`, then a line `DPRNT[<text>]` without N, then `G103 P0`. Written for the file, job and host names (before the O line), at job start, at the start and end of the tool check and for each tool in it, at each operation (with the tool number), and at job end. The text is cleaned to letters, digits, `+ - / * .` and spaces | **modelled since this change**: `G103 P` is accepted (look-ahead only); a DPRNT with plain text is a note (serial output, no motion). Before: every program was refused at its first DPRNT line ("letter 'D' without a number"). DPRNT with `#` is refused |
| `O<5 digits> (<comment>)` | modelled |
| Comment lines (high-feed note, machine, tool list with D, CR, ZMIN, type) | modelled (ignored) |
| Tool check (cycle tools at start): `/ N.. M0 (<note>)`, comments, then for each tool `/ N.. T<n> M6` and `/ N.. M0` | modelled for both switch positions: block delete on skips them; off loads each tool and stops (M0 stops spindle and coolant). The DPRNT/G103 lines between them are not block-deleted and run either way. The shop file says `block_delete: "either"` (the machinist runs the switch both ways), so every program from this post is **checked twice**, switch ON and OFF; "verified" needs both, and each issue says the position (`"blockDelete"`) |
| Measure tools at start: `/ G65 P9023 A.. T.. H.. D..` | not by default; refused (G65) when block delete is off; skipped when on |
| `G90 G94 G17` then `G20` | modelled (G20 accepted on the inch control; G21 would be "cannot verify") |
| Chip conveyor `M31` | not by default; refused (unsupported M code). The post never writes `M33` |

## Each operation

| Block pattern | hsim today |
| --- | --- |
| Before a tool change (not the first): `M5`, then the Z retract | modelled |
| `G53 G0 Z<retract plane>` (G0 in the G53 block itself; `G90` too when in G91) | modelled. The retract plane comes from Fusion's machine configuration, normally `Z0.` (machine Z home). Before the first M06 hsim accepts it only as a move to the top of Z travel |
| The same retract with G43 still active (every tool after the first, and the end) | **needs key** `g53_ignores_length_offset` (new). `true`: the move goes to the machine Z without the offset; a later program-Z move is refused until the next `G43 H` (the post always writes one). Unset (shop file today): "cannot verify" on the first such line (machinist question 9) |
| `G28 G91 Z0.` then `G90` (G28 option) | not by default; modelled, but with G43 active it **needs key** `g28_cancels_length_offset` (question 4) |
| Coolant off: `M9`; `M89` after through-spindle; `M89` and `M9` after flood plus through-spindle | modelled |
| `M1` | modelled (`optional_stop` key; unset = worst case: it stops) |
| `T<n> M6` alone in its block, then a tool comment | modelled |
| Through-spindle coolant before the spindle: `M88`, or `M88` then `M8` | modelled (the 1997 machine has the option) |
| `S<rpm> M3` (or `M4`) | modelled |
| Work offset `G54`..`G59` (written again after every tool change) | modelled |
| Work offset 7 and up: `G154 P<n>` | **refused** on 9.24F: before software 12.02 G154 is not a work offset (`g154_selects_work_offset`). Fusion work offsets above 6 must not be used for this machine |
| `M8` (flood) after the work offset | modelled |
| Mist `M52`/`M62`, air `M83`/`M84`, air through the tool `M73`/`M74` | refused (unsupported M codes); only if a tool's coolant is set that way in Fusion |
| `G187 P1`/`P2`/`P3`, or `G187` alone (drilling, no tolerance) | not by default. `G187 P1-P3` are accepted as notes; `G187` without P is refused. Whether 9.24F knows G187 at all is question 10 |
| `G17` (only when the plane changes) | modelled |
| `G0 X.. Y..` (with `G90` in front when needed), then `G43 Z<clearance> H<n>` (G0 modal) | modelled; shop rule H = T is checked |
| Lone `T<next>` (preload) | modelled: a preselect, not a tool change (the spindle tool stays; Motion::requestedTool changes) |
| Next operation with the same tool and work offset: no retract; `G0 Z..` if below the new start, then `G1 X.. Y.. F300.` (or `G0 X.. Y..` with the G0 option) | modelled |
| Probing operation: `G65 P9832` (probe on) ... `G65 P9833` (off) | refused at the first `G65` (macro call) |
| Tool break check after a tool (when set on the tool): `M5`, `M9`, `G65 P9853 T.. B0. H..` | refused (G65) |
| Safe start (all operations): block-deleted copies (`/ N..`) of the retract and tool call; the coolant copies come out with the slash after the sequence number (`N.. / M8`) | not by default. The `/ N..` blocks are modelled for both switch positions; a slash after N is refused (unsupported word '/'): where the control allows a block-delete slash is not documented |

## Moves

| Block pattern | hsim today |
| --- | --- |
| Single-axis rapid `G0 Z..` | modelled |
| Multi-axis rapid as `G1 X.. Y.. Z.. F300.` (with `G94` when the feed mode changed) | modelled as a straight feed move, and **checked as a rapid against the stock** when its feed is at or above the machine file's `shop_rules.positioning_feed` (7620 mm/min = 300 in/min in the shop file, a placeholder until the post's high feed is confirmed, question 14): the cutter entering stock is `rapid_into_stock` on its line ("positioning feed"). With the key unset such a move is a cut and a positioning move through stock is not reported (shank, holder, spindle and fixture contacts still are) |
| `G0 X.. Y.. Z..` (G0 option) | modelled (straight and dog-leg paths swept) |
| `G1 X.. Y.. Z.. F..` | modelled |
| Cutter comp: `G17` block, `G1 G41`/`G42 X.. Y.. D<n> F..`, contour, `G1 G40 X.. Y..` (comp in control only) | modelled (Setting 40 diameter, Setting 43 type A, Setting 58 Fanuc); shop rule D = T checked |
| Arcs `G2`/`G3 X.. Y.. [Z..] I.. J..` (I and J always both written), `G18 ... I.. K..`, `G19 ... J.. K..`; helical allowed | modelled |
| Full circle `G2`/`G3 I.. J..` without an end point | not written: the post splits arcs above 355 degrees. hsim would refuse it ("arc without end point") |
| Radius arcs `G2`/`G3 ... R..` (negative R above 180 degrees) | not by default; modelled |
| Spirals | written as lines (modelled) |
| Dwell `G4 P<milliseconds>` (with `G94` when the feed mode changed) | modelled; P without a decimal point is read per `dwell_p_without_decimal` (the shop file has it unset: the dwell time is unknown, which changes no path) |
| Lone `S<rpm>` | modelled |
| Parametric feed: `#1xx=<feed> (<name>)` blocks and `F#1xx` | not by default; refused (macro variables) |
| Manual NC "print message": `#3006=1(<text>)` | refused (macro variable). It is a programmable stop with a message; treating it as M0 would be safe only if the control is known to stop the spindle and coolant as for M0, which is not documented (question 11) |
| Other manual NC commands (stop, optional stop, dwell, comment, pass-through text) | as the blocks they become: `M0`, `M1`, `G4 P..`, comments are modelled; pass-through text is whatever the user typed |

## Canned cycles

Every cycle is written with `G98` (return to the initial level) except the chip-breaking tap
series, and is ended by `G80`. Hole positions after the first are `X.. Y..` (and `Z..` when the
depth changes) blocks.

| Fusion cycle | Block pattern | hsim today |
| --- | --- | --- |
| drilling | `G98 G81 X Y Z R F` | modelled |
| counterbore, dwell | `G98 G82 X Y Z R P<ms> F` (no dwell: G81) | modelled |
| chip breaking | `G98 G73 X Y Z R Q [P] F`, or `I J K` instead of Q with a depth reduction; with an accumulated depth below the hole depth: written out as moves | modelled (Setting 22 retract) |
| chip breaking, accumulated-depth option | `G98 G73 ... Q K [P] F` | not by default; refused (Q with K is not modelled) |
| deep drilling | `G98 G83 X Y Z R Q [P] F` or `I J K` | modelled (Setting 22, Setting 52) |
| tapping, right / left | `G98 G84`/`G74 X Y Z R F<pitch x rpm>` | modelled (rigid tap; the spindle reverses in the cycle) |
| tapping with chip breaking | a series per hole: `G99 G84 X Y Z<first depth> R F`, then `X Z<next>` blocks, the last with `G98`; `G80` before the next hole | modelled: each block is a full tap from R to its depth (what the series asks). Requires the control's repeat rigid tap parameter, which the post's notes mention; question 12 |
| G95 tapping option | `G95` block, `G84 ... F<pitch>`, `G80 G94` | not by default; refused (G95 unsupported) |
| fine boring | `G98 G76 X Y Z R P<ms> Q<shift> F` (P always written) | modelled with Setting 27 and the job's `boring_bars` (insert direction still unset for the shop) |
| back boring | `G98 G77 X Y Z R Q F`; with a dwell: written out as moves | modelled with Setting 27 and `boring_bars` |
| reaming | `G98 G85 X Y Z R F` | modelled |
| stop boring | `G98 G86 X Y Z R F`; with a dwell: written out | modelled |
| manual boring | `G98 G88 X Y Z R P F` | refused (the operator jogs out) |
| boring | `G98 G89 X Y Z R P<ms> F` | modelled |
| shop addition: serial engraving (a drilling operation whose notes carry a serial line) | `G47 E F I<angle> J<size> P1 X Y Z R (<text>)`, then `G103 P1`, `DPRNT[... #599[44]]`, `G103 P0`; later points as bare `X Y` blocks | refused at the G47 line (engraving not modelled); the DPRNT with `#` is refused too |
| thread milling, bore milling, circular pocket and other cycles | written out as G1/G2/G3 moves | modelled |
| any cycle with the subroutine-cycles option | `M97 P<n>` calls | not by default; see subprograms |

## Subprograms, rotation, end

| Block pattern | hsim today |
| --- | --- |
| Subroutine options: `M97 P<n>` calls; after `M30` the bodies: `N<n> (<comment>)`, blocks without sequence numbers, `M99`; patterns may run in `G91` | not by default; M97/M99 modelled; canned cycles in G91 are refused |
| `G68`/`G69` | only after angle probing (G68 with macro values); refused. `G69` at the end is not written unless G68 was |
| End: DPRNT, `M5`, `M9`, `G53 G0 Z0.` (or the G28 form), `X<middle>` (home position centre), `G53 G0 Y0.`, `M30` | modelled (the G53 Z with G43 active needs the key, above) |
| 4th/5th axis words, `M10`-`M13`, inverse time `G93` | not written for this 3-axis machine configuration |

## What changed in hsim for this post (2026-12-22)

- DPRNT with plain text is a note in the interpreter, the pre-run scan and V4's line reader
  (`sim::findDprnt`). Before, every program from this post was refused at its first DPRNT.
- New optional machine-file key `g53_ignores_length_offset` (`docs/formats/hsim-setup.md`).
- Clearer refusals: G65 macro calls, G47 engraving and macro variables (`#3006`, `#1xx`, `F#..`)
  now say what they are.
- New optional machine-file key `shop_rules.positioning_feed` (V4, later the same day): `G1`/`G2`/
  `G3` at or above it (not in canned cycles) are checked as rapids against the stock. Closes the
  gap below ("Needed elsewhere", first item). V9 fault F36 is a `G1 F300.` link through the stock.
- Block delete both ways (later the same day): the founder's answer is that the machinist runs
  the switch sometimes on, sometimes off, and that what the `/` lines do is the post's business.
  New machine-file value `block_delete: "either"` (the shop file has it): programs with `/` lines
  are checked with the switch ON and with it OFF, each issue names its position, and the playback
  shows the OFF run (the app can switch to ON). The clean Fusion test programs verify both ways
  (`tests/hsim/fusion_post_test.cc`, `BlockDeleteEitherChecksBothPositions`).
- Checked and unchanged (already right): G53 with G0 in its own block, the lone T preselect,
  both block delete positions, M88/M89, `G4 P` in milliseconds (`dwell_p_without_decimal`),
  `G103 P`.

## Needed elsewhere

- ~~V4 (`engine/sim/machine`): positioning moves written as `G1 F300.` through stock were not
  found.~~ Done 2026-12-22: `shop_rules.positioning_feed` (above). Residual: a positioning move
  below the positioning feed (if the shop lowers the post's high feed without changing the
  machine file) is a cut again; the machine file must follow the post setting (question 14).
- App (`app/web/setup_editor.js`): add `g53_ignores_length_offset` (`"unset"`, `true`, `false`)
  to its enums and the machine-behaviour group.
