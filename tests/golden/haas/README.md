<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# Haas post golden files (package O3)

> **UNVERIFIED.** None of these programs has been run on a machine or reviewed by a machinist.
> They prove that the post is deterministic and matches the CLData. They do not prove that a
> program is safe to run. Do not run them on a machine until a machinist has signed off each
> file and the first run has been done as an air cut.

| Golden | CLData fixture (`engine/fixtures/fixtures.cc`) | Hand-written draft |
| --- | --- | --- |
| `haas_simple_contour.nc` | `clSimpleContour()` | `fixtures/gcode/haas_simple_contour.nc` |
| `haas_drill_cycle.nc` | `clDrillCycle()` | `fixtures/gcode/haas_peck_drill.nc` |
| `haas_helix_ramp.nc` | `clHelixRamp()` | none |
| `haas_two_tools.nc` | `clTwoTools()` | none |

Machine: `genericHaasVmc()`: metric, 12000 rpm maximum, 20 tools, cycles G73 G81 G82 G83 G84
G85, arcs split at 180 degrees, IJK incremental. Post: `post/posts/haas/haas_post.py` with
default properties (G28 retract, spindle clamp on, no sequence numbers).

`//tests/golden/haas:haas_golden_test` makes each file again through the real sandboxed
runtime and compares it byte for byte. It posts each stream twice to check that the bytes
repeat. It reads each program back with the V1 interpreter (`engine/sim/interp`) and checks it
against the CLData: every feed end point and rapid end point is reached, every hole reaches its
bottom, nothing goes deeper than the CLData, every arc sweeps 180 degrees or less, and every
feed move runs with the spindle on and within the machine's rpm. It also runs the post's Python
unit tests inside the sandbox.

## Differences from the drafts

The motion blocks are **identical** to the drafts in both files. That covers every G00, G01,
G02, G03 and G83 block, every coordinate, feed, and I/J word, the G43 block, and the G80 /
M09 / G28 G91 Z0. / G90 / M30 ending. The differences are in the header and comments, plus one
safety block:

| # | Draft | Golden | Why |
| --- | --- | --- | --- |
| 1 | `(DRAFT - HAND WRITTEN - NOT VERIFIED ON A MACHINE)` | `(OPENCAM HAAS POST - OUTPUT NOT VERIFIED ON A MACHINE)` | Every program from this post carries this warning until the machinist review is done. Remove it from the post after sign-off. |
| 2 | none | `(MACHINE: GENERIC 3-AXIS VMC HAAS-LIKE CONVENTIONS)` | Machine definition name, so the operator can see which machine the program was posted for. Parentheses in the name become spaces (a nested `(` would end the comment). |
| 3 | `(T1 D=10. FLAT END MILL)` / `(T3 D=6.8 DRILL)` | `(T1 D=10. - 10MM 3FL CARBIDE FLAT END MILL)` / `(T3 D=6.8 - 6.8MM CARBIDE DRILL 140DEG)` | Tool list in the header: T number, cutter diameter, and the tool's description from the CLData, in upper case. One line per tool, in order of first use. |
| 4 | `G90 G17 G40 G49 G80 G21` | `G90 G17 G40 G49 G80 G94 G21` | `G94` (feed per minute) was added to the safe-start block, as in FreeCAD's Haas post preamble. It makes sure that F is read as mm/min even if an earlier program left G93 (inverse time) active. |
| 5 | none | `(CONTOUR)` / `(PECK DRILL)` | Operation name from the section, written before its tool change. |
| 6 | `T1 M06` / `T3 M06` | `T1 M06 (10MM 3FL CARBIDE FLAT END MILL)` / `T3 M06 (6.8MM CARBIDE DRILL 140DEG)` | Tool description on the tool-change block, so the operator can check that the right tool is in the pocket. |
| 7 | none | `M05` after `M09`, before `G28 G91 Z0.` | Stops the spindle on purpose before the Z return and the program end (FreeCAD's Haas postamble does the same: `M05` before the retract). M30 also stops the spindle on a Haas, so this only makes the stop explicit. Before a second tool's change, the same `M05` comes before its `G28 G91 Z0.`. |

There are no other differences. Line endings are `\n` and there is no trailing whitespace, as
in the drafts.

## The two programs without a draft

`haas_helix_ramp.nc` (10 mm end mill, helical bore around X50 Y30, radius 4):
- Same start as the contour: `T1 M06`, then `G00 G90 G54 X54. Y30. S9549 M03`, then
  `G43 H01 Z25.`. There is no coolant line because the CLData turns no coolant on.
- The two-turn helix from Z1 to Z-5 becomes four `G03` half circles of exactly 180 degrees each
  (the machine limit). Each one drops 1.5 mm: Z-0.5, Z-2., Z-3.5, Z-5. Then the flat circle
  at Z-5 becomes two more half circles at F1200. After the first block, the `G03` and `Y30.`
  words are modal and `G03` is not repeated. `X` and `Y` are written on every arc block (a
  Haas G02/G03 with no end point is a full circle). `I`/`J` are always written and are
  incremental from the start of each arc.
- `G01 X50.` moves to the centre at F1200 (feed still modal), then `G00 Z25.`, `M05`, return,
  `M30`.

`haas_two_tools.nc` (spot drill, then drill, two holes each, G98 return to Z25):
- `T2 M06`, XY move with `S4775 M03`, `G43 H02 Z25.`, then
  `G98 G82 X15. Y15. Z-2. R2. P0.2 F382.` and `X85.`, then `G80`.
- **P0.2 is 0.2 seconds.** A Haas reads a P with a decimal point as seconds and one without a
  decimal point as milliseconds. The post always writes the decimal point (`G04 P1.` for one
  second).
- Second tool: `M05`, `G28 G91 Z0.`, `G90`, `(DRILL)`, `T3 M06`, `G00 G90 G54 X15. Y15. S5617 M03`,
  `G43 H03 Z25.`, `G98 G81 X15. Y15. Z-12. R2. F674.`, `X85.`, `G80`, then the program end.

## Layout rules the reviewer should check (all files)

1. **Tool change.** Before every tool change except the first: `M09` (if coolant is on),
   `M05`, `G28 G91 Z0.`, `G90`. After `T M06`, the first move is always split in two:
   `G00 G90 G54 X Y S M03` (XY at the tool-change height, spindle starting), then
   `G43 Hnn Z.. [M08]` (length offset applied with the first Z move, coolant on). The post
   refuses a feed move or arc as the first move after a tool change, and refuses H0.
2. **Canned cycles.** The first block of every cycle carries `G98`/`G99`, X, Y, Z, R, (Q for
   G83/G73, P for G82), and F. Later holes carry only the X/Y that changed. Every cycle ends
   with `G80`, and the next move restates `G00`/`G01` and all of X, Y, Z. With G98, if the tool
   is not already at the record's clearance height, the post first moves there with
   `G00 Z<clearance>`, because a Haas returns to the Z the cycle started from. With G99 the
   first hole is approached at the current Z, then R, as on the control. A cycle that would
   start below its R plane is refused.
3. **Rigid tapping (G84)**, not in these fixtures and covered by the unit tests: the post
   writes `S<rpm>` alone on the block before `G84` (no `M29`: on a Haas M29 is an output relay,
   not rigid tapping). It refuses a tap whose F does not equal pitch x S, a clamped spindle,
   a counterclockwise spindle, peck tapping, and a dwell. G74 is not on this machine's list:
   left-hand taps are refused unless `allow_tap_expansion=true` (floating holder).
4. **Spindle limit.** S above the machine maximum is clamped to it with a warning (or refused
   with `clamp_spindle=false`).
5. **Coolant.** Flood is M08/M09. Through-spindle is M88/M89. Mist and air are refused: Haas
   M07 is the shower option, and the air codes (M73, M83) depend on machine options. Coolant
   that is still on at a tool change is turned off before the change and turned on again on
   the next tool's G43 block.

## Open questions for the machinist

- `G28 G91 Z0.` (the drafts' choice and the post default) or `G53 G00 Z0.` (FreeCAD's Haas post
  default, property `retract=g53`).
- G83 peck clearance and G73 chip-break retract are set on the control (the canned-cycle
  delta-Z settings; check the numbers for your control), not in the program. The interpreter
  check assumes 1.0 mm and 0.5 mm.
- Spindle start during the XY rapid at tool-change height (`G00 G90 G54 X Y S M03`), as in the
  drafts.
