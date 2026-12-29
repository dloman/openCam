<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# Stock resolution: what hsim sees between sample points

Status: 2026-12-23, card V20 prerequisite (RFC 0010 section 3a). Audit of the 3-axis (Haas)
path: the V2 height map (`engine/stock/heightmap`), how V4 (`engine/sim/machine`) turns it into
collision geometry, and V2's own checks. It ends with the rule the dexel stock must meet too.

## Short answer

**Yes: real material between sample points can be missing from the collision geometry, and a
contact with it can be missed.** Two kinds:

1. **Thin material can vanish completely, at any height.** A wall narrower than one cell, or a
   pin narrower than one cell diagonal, left between two cuts can contain no cell centre. The
   height map then holds the cut depth there, and neither V4 nor V2 sees it. A holder, shank or
   rapid that crosses it 10 mm below its top is not reported. At the 0.25 mm cell hsim runs at:
   walls under 0.25 mm, pins under 0.35 mm.
2. **A contact with a wall can be missed if it goes in less than one cell diagonal.** V4
   compares tool bodies shrunk by h*sqrt(2)/2 + 0.01 mm with columns that stand over whole
   cells. A body can go into real material by up to **h*sqrt(2) + 0.01 mm** (0.36 mm at
   h = 0.25) before V4 reports it: 0.31 mm for a wall along a grid axis, 0.36 mm in the worst
   case. V2's independent checks (holder cylinder, flutes on rapids) find a straight wall within
   one cell (0.25 mm). Nothing but V4 checks the shank.

The result says "stock contacts are decided to the height-map resolution (0.25 mm)". That is
true for kind 2 to within a factor of 1.45 (0.36 mm, not 0.25 mm). It does not tell the reader
about kind 1, which has no depth limit. `qualification.md` A27 named the wrong number: 0.5 mm
is the display grid's smallest cell (`hsim_scene.cc`, `kMinStockResolution`), not the cell the
check uses (`SimOptions::stockResolution`, 0.25 mm). Proposed wording below.

A separate problem, now fixed: arcs were cut as chords with the full tool, so material on the
inner side of every arc was removed when the real tool leaves it. In V4 the error was up to the
chord deviation (0.01 mm). When the height map cut an arc itself it was up to h/4 (0.0625 mm).

## How the pieces work

### What a cell holds (V2, `heightmap_stock.cc`)

- Square cells of side h from the stock box's min corner. Each cell stores one height: the top
  of material **at its centre**.
- `remove()` visits the cells whose centres are within the tool radius of a segment and lowers
  each to the lowest point the tool reaches over the **centre** (`lowestAt`). For flat tools
  this is exact. For ball, bull and cone tips it takes the least of samples along the segment.
  That least sample is at or above the true minimum, so sampling only leaves material.
- So at a cell centre the stored height is always at or above the real material
  (conservative). Between centres nothing is recorded:
  - the uncut corner of a cell whose centre was cut is lost: the cell holds the cut depth over
    its whole square;
  - a cell whose centre was not cut keeps its height over its whole square, even where the tool
    did cut part of it. This is the reason V4 shrinks tool bodies (next section).

### How V4 uses the cells

- `heightGridMesh` (`heightmap_mesh.cc`) exports each non-empty cell as a column over its
  **whole square**, from the stock bottom up to the centre height. The FCL world holds that
  mesh (refreshed at tool changes and every 2000 mm^3). Between refreshes it holds more
  material, never less.
- Every revolved tool body used against the stock (flutes, shank, holder, boring bar) is shrunk
  across the spindle axis by `erosion_ = h*sqrt(2)/2 + stockContactTolerance` and raised by the
  tolerance (`tool_bodies.h erodeProfile`). Without it, columns left standing next to the cut
  would touch the tool's own body (a shank riding in its slot) and give false contacts. With
  it, a contact with the mesh means "the full body covers a cell centre that holds material",
  which is V2's own sense of a contact. But it also means that material within the erosion of
  the real body is not seen.
- Level 1 (`provablyFar`, `HeightBound::maxOver`) bounds the **mesh**: it skips a sweep only
  when the mesh is far, so it adds no gap of its own. Level 2 is the FCL sweep of the shrunk
  bodies against the mesh. FCL makes revolved solids up to 0.01 mm larger, which can only add
  contacts.
- Contacts on an older mesh are confirmed on the current one. The shank and holder go through
  `ownCut` piece by piece. None of this changes what a cell means.

### V2's own checks (run on every removal, reported as `heightmap_*`)

- `heightmap_holder_contact`: a flat-bottomed cylinder of the largest holder radius, stickOut
  above the tip. It is reported when it covers a cell **centre** whose height is above its
  bottom. Not shrunk.
- `heightmap_rapid_into_stock`: the cutter on a rapid (or a positioning feed) lowers a cell
  centre. Not shrunk.
- There is no V2 shank check (`kShankCollision` is never emitted by the height map).

## How much can be missed

h = cell size, e = h*sqrt(2)/2 + t the erosion, t = `stockContactTolerance` (0.01 mm). Depth of
a contact ("penetration") = how far the real body goes into real material, measured across the
wall.

| Situation | V4 (FCL, shrunk bodies) | V2 holder / rapid checks | h = 0.25 (hsim) | h = 0.5 |
|---|---|---|---|---|
| Wall along a grid axis, large body | missed while p < h/2 + e | missed while p < h | V4 0.31, V2 0.25 | V4 0.61, V2 0.50 |
| Wall at any angle, any body shape | missed while p < h*sqrt(2)/2 + e = h*sqrt(2) + t | p < h for large bodies; up to h*sqrt(2) for bodies about one cell wide | V4 0.36 | V4 0.72 |
| Wall thinner than h (two cuts, no centre left in it) | missed at any depth | missed at any depth | walls < 0.25 | walls < 0.5 |
| Pin or post narrower than h*sqrt(2) | missed at any depth | missed at any depth | pins < 0.35 | pins < 0.71 |
| Shank | V4 only (rows above) | none | 0.36 | 0.72 |
| Top of sloped material (moving down onto it) | the material between centres can stand up to slope x h*sqrt(2)/2 above the columns, + t | slope x h*sqrt(2)/2 | 45 deg: 0.18 + 0.01 | 0.35 + 0.01 |

Where the V4 numbers come from (for review):
- A point y lies in the square of the cell whose centre c is nearest in the max norm. Along the
  wall's normal n, n.c >= n.y - c(theta), with c(theta) = h(|cos theta| + |sin theta|)/2 <=
  h*sqrt(2)/2, the half-width of a square along n. So every point deeper than c(theta) into a
  half-plane of real material lies in a column whose centre holds material (the cut is
  conservative at centres). The shrunk body touches such a column once the real body is
  e + c(theta) deep: worst case h*sqrt(2)/2 + e. For an axis-aligned wall the column faces form
  a straight face at most h/2 beyond the real wall, so a body with a straight edge needs h/2 + e.
- V2 tests centres only. A large body's edge sweeps a strip, and lattice rows are at most h
  apart along any normal, so h. A small body's lens-shaped overlap can slip between centres
  until it contains a disc of radius h*sqrt(2)/2 (the lattice covering radius).
- A wall contains a whole row of centres when it is at least h thick, and a pin contains at
  least one when it is at least h*sqrt(2) wide (covering radius). Below those sizes the
  alignment decides.

When a thin wall forms: two passes leave a rib only if they do not overlap. The spacing s of
the passes must exceed the tool diameter 2R, and the rib is s - 2R wide: separate pockets,
slots, or a part's thin wall. With a normal stepover (s < 2R) a ball or bull tool leaves cusps
of height about s^2/(8 R_b), and the height map samples them to within about
(h/2) * (s/2) / R_b. Example: R_b 3.175, s 0.5, h 0.25 gives 0.01 mm. Cusps are not a
collision risk.

### Worked examples (hsim's 0.25 mm cell unless said)

1. **Thin wall between two pockets.** Wall from x = 10.13 to 10.37 (0.24 mm), 10 mm tall, stock
   corner at x = 0. The centres x = 10.125 and 10.375 are both in the pockets, so both columns
   hold the pocket floor and the wall is not in the map. A holder or a following tool's shank
   that crosses it 5 mm below its top is a real crash. Nothing reports it. Pinned at the 0.5 mm
   cell by `HeightMapStock.KnownLimitRibNarrowerThanACellVanishes`: a 0.4 mm rib, both centres
   cut, a 0.2 mm tool plunged 10 mm into it and a 10 mm tool crossing it 5 mm below its top are
   both "clear".
2. **Shank rubbing a slot wall.** `MachineSimFcl.KnownLimitShankRubBelowTheStockResolution`: a
   10 mm stub with a wider shank runs along a slot whose wall is at y = 9.88. The centres are at
   y = 9.875 (cut) and 10.125 (kept), so the kept column starts at y = 10. V4's shrunk shank
   reaches it only when the rub exceeds 10 - 9.88 + 0.1868 = 0.307 mm. A real 0.25 mm rub is
   not reported; 0.35 mm is.
3. **A cell's uncut corner.** `HeightMapStock.KnownLimitWallIsKnownToHalfACell` (0.5 mm cell):
   the slot wall is at x = 10.26, just past the centre 10.25. The column over x = 10..10.5 is
   cut over its whole square, although x = 10.26..10.5 (0.24 mm) still stands.
4. **Arc island (fixed).** `MachineSimFcl.ArcChordsLeaveTheMaterialInsideTheRealArc`: with
   0.2 mm chords, a full circle left an island of radius 5. The old chords had cut it back to
   4.81 mm at the middle of a chord, so a rapid 0.15 mm into the real island was "verified" (it
   still is at 8e22901). Now V2's check reports `heightmap_rapid_into_stock`. V4's own sweep
   does not see it, because 0.15 mm is below its limit (row 1 of the table).

## The arc-chord fix (done)

- **Height map** (`segmentsOf`, `lowestAt`). The chord vertices are the arc's points at equal
  angle steps D, and Z is linear in both. The distance between a chord's point and the arc's
  point at the same parameter is at most r D^2 / 8. Proof in the code: the error vanishes at
  both ends, and the Green's function of -d^2/dt^2 bounds it by max|S''| / 8. Each chord carries
  that bound, plus the snap of the last vertex onto `arc.to` and 1e-9 mm for rounding, as a
  deviation. `remove()` cuts a chord with the **inner tool**: radius R - dev, profile
  max(P(d - dev), P(d + dev)). Every real tool position within the deviation removes at least
  that much, so the cut never removes material the real tool leaves. The holder check uses the
  cylinder grown by the deviation. On a rapid the cutter check uses the **outer tool** (radius
  R + dev, profile min(P(d - dev), P(d + dev))), which finds every cell any real position cuts.
  The number of chords and their vertices are unchanged, so every cell is cut no deeper than
  before. The chord vertices lie on the arc, so the full tool standing at each vertex is cut
  too (`Deviation::endsOnPath`). Otherwise the inner tool would leave a thin ring around the
  arc's end point, and a retract from there would be a false "rapid into stock". The contour
  fixture of `posted_program_check_test` showed this; `RetractFromTheEndOfAnArcIsClean` pins it.
  For straight moves (deviation 0) the code takes exactly the old steps.
- **V4** (`arcChords`, `StockTracker`). V4 cuts arcs into chords itself (0.01 mm) and gave them
  to the height map as straight moves. `arcChords` now also returns the bound
  D^2 (R + 2|r1 - r0| / |sweep|) / 8 + 1e-9: the same argument, with the radius allowed to vary
  linearly. The chords go through the new `HeightMapStock::removeWithin`, with `endsOnPath`
  (not for `ownCut`'s pieces of a chord, whose ends are not on the arc). XY arcs deviate only
  across; XZ and YZ arcs also up and down, so for those the cut is raised and the checks
  lowered. Clearances (`Seg::extra`) are untouched.
- **Tests.** `ArcChordsNeverCutInsideTheRealTool` (exact ring), `ArcRemovalNeverDeeperThanTheAnalyticSweptTool`
  (property: 300 random arcs, helices, multi-turn, flat / ball / bull, about 1.2 million cut
  cells against the closed-form swept tool), `InnerAndOuterToolsBoundEveryShiftedTool`,
  `RemoveWithinDeviation`, `ZeroDeviationIsBitIdenticalToRemove`, and the V4 arc-island test.
  The first two and the V4 test fail without the fix.
- **Haas results.** `machine_result_dump` is byte-identical before and after (every manifest
  case and the 20k-motion synthetic program, on the fast and on the reference path). No verdict in the fault and clean sets depends on
  material within 0.01 mm inside an arc. The four cases with arcs (C01, C03, C09, F27) record
  only the initial stock snapshot, so no stock volume after an arc appears in the dump.

## Proposal for the between-sample gap (not implemented)

There is no small fix that is clearly safe. Growing the bodies by h*sqrt(2)/2 instead of
shrinking them would close kind 2. But every shank riding in its own slot would then touch the
columns left beside the cut, and the clean set would turn into "issues found". The erosion is
there for that reason. Changing what a cell means changes every stock verdict. Both belong to
V20 together with its refinement step, not here. The proposal:

1. **A second, upper-bound height per cell** (`hmax`, 8 bytes per cell): the highest real
   material anywhere over the cell's square. A segment lowers it only where its swept tool
   covers the whole square. The swept capsule is convex, so the whole square is covered when
   its 4 corners are. The new value is then the highest bottom over the square:
   max(z_a, z_b) + P(min(R, the largest corner distance to the segment)). The largest distance
   is at a corner, because distance to a segment is convex. Kind 1 is then visible: a thin wall
   keeps `hmax` at its top in the cells it crosses.
2. **"Possible contact" from `hmax`.** For each non-flute tool part (shank, holder), and for the
   flutes on rapids, every cell square its footprint meets with `hmax` above the body's bottom
   is a contact the coarse grid cannot decide. That is RFC 0010 3a rule 2's trigger. It is
   refined at a finer spacing or reported as "cannot verify", never as a pass. Contacts proven
   on the centre heights (today's checks) stay as they are.
3. **Refine near misses.** Also refine a stock near miss whose shrunk-body distance to the mesh
   is under h*sqrt(2) + t (from the table, not h*sqrt(2)/2: kind 2 can hide that far).
4. **Until then, state it honestly.** Proposed assumption text for `machine_sim.cc` (a one-line
   change, but it changes every result's assumptions, so it needs founder approval):
   "stock contacts are decided on a 0.25 mm height map: a tool or holder can go up to 0.36 mm
   (one cell diagonal + 0.01 mm) into material before it is reported, and walls thinner than
   0.25 mm or pins thinner than 0.36 mm left between cuts may not be seen at all".

## Rule for every stock model (the dexel stock included)

The Z-grid dexel stock holds material at ray positions just as the height map does at cell
centres, so it has exactly the limits in the table, with h = the ray spacing. It must meet:

1. **Conservative cut.** Never remove material that some admissible real tool position leaves.
   Sampling in time or angle may only leave more. Arc chords and rotary steps carry a proven
   bound on their distance from the real path, and the cut uses the tool reduced by it (as
   `lowestAt` does here). Rounding goes toward keeping material (segment ends in int32
   micrometres rounded outward). Prove each bound in the code, and pin it with an analytic
   property test like `ArcRemovalNeverDeeperThanTheAnalyticSweptTool`.
2. **Checks only widen.** A check may report what any admissible position could hit (grown
   bodies, the outer tool). Any shrinking of bodies against the stock (V4's erosion) is a
   loosening. Its consequence must be stated in the result as numbers: the largest missed
   penetration, and the thinnest wall and pin that are surely seen.
3. **Say what a sample stands for.** Document what a ray or cell records and what it cannot see,
   with the table above recomputed for that model. With X and Y grids (M4), a thin vertical
   wall is crossed by X or Y rays and is seen. Only a check that reads those grids gets that
   benefit.
4. **The same known-limit tests.** Port the `KnownLimit*` tests. They flip when the gap is
   closed, which is the evidence that it is.

## Not done here (follow-ups)

- **Determinism.** The height map's chord vertices use `std::acos`, `std::cos` and `std::sin`.
  V4's `arcChords` uses `std::hypot`, `std::atan2`, `std::cos` and `std::sin`. Results can
  differ in the last bits between native libms. All browsers run the same WebAssembly libm, so
  this is not a G5 problem. The fix did not need a change: its bounds carry a 1e-9 mm margin
  that covers any faithful libm. `engine/sim/machine/det_trig.h` could replace them.
- **V4 clearance bound for spiral arcs.** `Seg::extra = e + |r0 - r1|` is a valid chord bound
  except for arcs of radius under e/2 (0.005 mm), where the rigorous value above can exceed it.
  Negligible, noted for completeness.
- **V2 rapid check with profiled tools** uses the sampled minimum, which is at or above the true
  one. So a rapid that only just dips a ball or cone tip into material between samples along
  the move can be missed by V2 (V4 still sweeps it). This predates the fix and is far below the
  cell size.
