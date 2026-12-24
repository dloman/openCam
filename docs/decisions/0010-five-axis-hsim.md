# 0010 Five-axis hsim: rotary axes, a stock model for any orientation, and the InfiMaker K1

Status: proposed; milestone plan accepted by the founder 2026-12-23 (see Decision). Date: 2026-12-23. Author: Claude (for the founder).

Builds on decisions 0007 (machine kinematics, accepted), 0008 (CollisionWorld port, accepted) and
0009 (Haas web simulator, accepted), which parked rotary axes as card V5. Founder direction
(2026-12-23): **the goal is full simultaneous 5-axis.** The milestones below are the build order
of one design. Each milestone contains only pieces the finished design keeps; nothing is written
for 3+2 alone and thrown away later.

## Problem

The founder has bought an **InfiMaker K1** desktop 5-axis mill, to be delivered in the next few
months, and wants everything hsim does for the shop's Haas VF-3 done for it as well.

What the manufacturer publishes (press coverage and spec sheets, **unverified**): the table tilts
and turns the part under the spindle, B from about -30 to +110 deg and C through 360 deg, so the
machine is **table-table B/C**. The 5-axis work volume is about 120 x 120 x 120 mm (other sources
say 120 x 120 x 150 mm, and one spec sheet gives X/Y/Z 220 x 160 x 180 mm). It has a 1.5 kW,
20,000 rpm spindle and a 6-station changer (5 tools and a touch probe), ships with InfiStudio
software, and accepts "standard G-code" from third-party CAM. **Unknown:** the controller and
firmware, the G-code dialect, RTCP/TCPC support, the pivot locations, the holder type, and whether
tool length is applied by G43 H or automatically at M6.

What public post-processor samples show (Autodesk's samples, run locally; only facts recorded
here, no Autodesk code read or used). The HAAS UMC-750 (B/C table-table), MASSO and 5AXISMAKER
samples are all 3+2: B and C move only on G0, between 3-axis cuts. The Haas sample wraps each
index in G254 (dynamic work offset: the work offset follows the rotated table) and G255 (cancel),
and does not use G234 (TCPC). The MASSO and 5AXISMAKER posts never emit G43/H: the control
applies tool length at the tool change. So different controls build the same program in
different ways, and hsim must not guess which way the K1 does it.

### What carries over unchanged

- **Fail closed** (0009 rule 1), the setup formats' strictness, placeholders, and "cannot verify"
  for anything unknown.
- **The machine model** (RFC 0007): the link tree already has rotary joints (`JointType::kRotary`,
  axis, origin, travel, continuous), `KinematicType::kTableTable`, and the capabilities
  `tiltedPlane`, `toolCenterPoint`, `inverseTimeFeed`. The `hsim.machine/3` reader already
  accepts rotary joints and validates `table_table` trees (the K1 fixture loads; see below).
  `KinematicModel::linkPoses` already poses rotary joints.
- **The CollisionWorld port** (RFC 0008) and its FCL adapter. The port already says "callers
  sample rotations themselves"; `setPose` plus `query(clearance)` is all the rotary sweep needs.
- Tool bodies (flutes, shank, holder as solids that contain the real ones), fixtures, the M06
  check structure, cycle-time model, browser app shell, pre-run checks, the determinism gate
  (qualification G5).

### What is missing

1. **Interpreter:** A/B/C words are refused ("unsupported word 'B'"). There is no option for
   dynamic work offsets, tool length applied at M6, G93, or TCPC.
2. **Machine model:** `MachineSim` refuses any machine whose moving joints are not exactly linear
   X, Y and Z (`machine_sim.cc`, "milestone 1"). Level 1 (`provablyFar`) leaves rotating moves to
   level 2, and level 2 sweeps only translations.
3. **Stock:** the stock model is a top-down height map (`HeightMapStock`), one Z value per cell.
   It cannot show a cut made with the part tilted (an undercut, a side hole, a pocket floor that
   is vertical in the table frame). This is the core decision below.
4. **Setup formats:** no keys for the rotary modes, the work-offset pose, or a non-umbrella tool
   changer.
5. **A gap that exists today:** the machine file's `controller` key is read and written but never
   checked. A machine file that says `"controller": "grbl"` would be interpreted with the Haas
   dialect. That does no harm for the shop's Haas, but a K1 file must not run through the Haas
   dialect by accident. A one-line pre-run refusal fixes it (card V19 below).
6. **Determinism of rotations:** `kinematics.cc` uses `std::cos`/`std::sin`. Native builds use the
   platform libm and the wasm build uses musl, and the two can differ in the last bit. That
   cannot happen on the 3-axis Haas, where every rotation is the identity, but on a rotary
   machine it would break qualification gate G5 (native and every browser must give
   byte-identical results).

## Proposal

### 1. Milestones (build order of one design)

The sampled rotary sweep and the new stock model come first, because both indexed and
simultaneous programs need them. An index move swings the part, the vise and the table toward
the head along a continuous rotary path, so it is a continuous rotary motion like any other.
The same code checks a G0 B90 and a simultaneous B/C cut.

Each milestone below says plainly what it is worth on its own.

#### M1: rotary motion in joint mode, the rotary sweep, and the dexel stock

Contents (all kept in the final design):
- Deterministic trig (`sin`/`cos` ported from fdlibm; see section 7) used by the
  kinematics.
- Interpreter: A/B/C words for the addresses the machine actually has, on G0 and G1, absolute
  and incremental. The words are **joint values**: XYZ are machine-axis positions relative to the
  active work offset, and the control moves every joint. This is the plain mode every control has.
  The interpolation rule and the continuous-axis wrap rule are fail-closed machine-file options
  (section 4).
- Machine model: rotary joints posed through the tree, rotary travel limits and rates, and the
  **sampled rotary sweep with the proven bound** (section 2) for every motion that changes a
  rotary joint, whether rapid or feed. Level 1 gets a rotary bound so far-away moves stay cheap.
- Stock: the **dexel stock** (section 3) with its Z grid. It is carried on the workpiece link,
  cut in the workpiece frame from tool poses in any orientation, and exported per tile into the
  CollisionWorld.
- Setup: the new keys of section 4, added to the existing formats in place (beta, no version bump), with the rotary keys required for rotary
  machines and every mode allowed to be `"unset"`.
- The K1 fault set started (section 6): every case that needs only M1.

Worth on its own:
- **Programs it can verify:** programs that use rotary words as joint positions with G94 feeds and
  explicit G43 H. That covers 3+2 programs posted without a dynamic work offset (the post computes
  XYZ for the tilted part) and simultaneous 4- and 5-axis programs posted **without** TCPC.
- **Crash risks it catches:** the part, vise, clamps or trunnion swinging into the tool, holder or
  head during an index or a simultaneous move; B over-travel; the tool left too low before an
  index; rapids into stock cut at another tilt; shank, holder and head contact on tilted cuts;
  fixtures gouged on tilted cuts.
- **Where it is thin:** whether M1 verifies any real K1 program depends on the K1's control. If
  the K1 applies tool length at M6 with no G43 (as the MASSO and 5AXISMAKER samples suggest of
  similar desktop controls), or expects a dynamic work offset like G254, every real K1 program is
  "cannot verify" until M2. For the Haas VF-3, M1 adds nothing users see (it has no rotary axis).
  M1 is mostly the foundation. Its standalone value depends on InfiMaker's answers.

#### M2: the control modes the K1 actually uses

Contents: whichever of these the K1's control needs, each a fail-closed machine-file option
(section 5), **in the order InfiMaker's answers make necessary**:
- tool length applied at M6 (no G43 H);
- a dynamic work offset (G254/G255-like: the work offset follows the rotated table);
- G93 inverse-time feed, and how F is read on mixed linear and rotary moves under G94 (this
  changes feed checks and cycle time, never the path);
- tilted work plane (G68.2/G53.1-like), only if the K1's posts use it;
- a tool-changer model for the K1's 6-station changer, once seen.

Worth on its own: **the first milestone that verifies the K1's real posted programs** (3+2 and
non-TCP simultaneous). It catches the most common crash class on any machine, wrong offsets and
lengths, as they appear on a rotary machine: a work offset taken at the wrong B/C, double-applied
length, and a probe left in the spindle with the spindle on.

#### M3: simultaneous 5-axis with TCPC/RTCP

Contents: TCPC on/off codes as options (section 5). The interpreter reports the programmed tool
tip and tool axis. The machine model turns them into joints with the closed-form `kTableTable`
inverse kinematics RFC 0007 already requires. Sampling is in the program's own parameter, with a
joint-path bound (section 2.4). Moves that pass near the singularity (B near 0, where C is
undefined) are "cannot verify" unless the bound is proven there.

Worth on its own: verifies simultaneous 5-axis programs posted with TCPC, which are the swarf,
flowline and 5-axis contouring jobs that are the reason to own a 5-axis machine. If the K1 has no
TCPC (unknown), M3 is needed only for other machines and can wait.

#### M4: tri-dexel fidelity, display, and release gate

Contents: the X and Y dexel grids (the other two thirds of the tri-dexel model), which give a
tighter conservative stock and a smooth display surface; the browser viewer animating the table
and trunnion; the K1 qualification and release gate (section 6).

Worth on its own: fewer false shank/holder contacts on walls that are steep in the Z grid, and a
display a machinist can judge. The release gate decides when hsim may be the first check on the
K1, as V9 does for the Haas. Safety is unchanged from M1 to M3: those milestones already never
miss a contact. M4 adds trust and comfort, not safety.

### 2. Rotary sweep with a proven sampling bound

#### 2.1 Displacement bound

A body B is carried by link L, and L's ancestors carry joints j1..jk (root first). The pose of a
point x of B is P(q)x = M1(q1)...Mk(qk)x, in the home-frame product-of-exponentials form of
RFC 0007. Suppose joint values move from q to q' along any path that is monotone in every joint
(a straight joint-space line, or each axis at its own rate). Then for every point of B and every
configuration on the path:

```
|P(q(t))x - P(q)x|  <=  sum_i rho_i * |q_i(t) - q_i|
```

- linear joint: rho_i = 1;
- rotary joint: rho_i is an upper bound on the distance from joint i's axis to any point of B,
  over all configurations in the joint box [q, q'].

*Proof:* move one joint at a time. Every intermediate mixed configuration lies in the joint box.
Moving rotary joint i by an angle a moves each point along a circle of radius r <= rho_i, a chord
<= r|a|. Moving linear joint i moves it by exactly |a|. Add the bounds with the triangle
inequality. Joint i's own motion and every joint upstream of i carry axis i together with the
body. So only joints between i and L change the distance from axis i to B, and rho_i needs a
maximum only over those joints.

For the K1 (B upstream of C, both upstream of the workpiece link, no linear joint between them):
- rho_C = R_C, the largest distance of B (stock box, fixtures, platter) from the C axis. It is a
  constant, because C keeps distances to its own axis.
- rho_B <= d(c0, B axis) + r, for any ball (c0, r) containing B with c0 on the C axis. It is a
  constant, because every C angle keeps B inside that ball.
- The trunnion cradle (on the B link) only needs rho_B.

Tool-side bodies on the K1 only translate: rho = 1 for X and Z.

#### 2.2 Sampling rule that never misses a contact

Let delta be the bound above for the relative motion of a pair over one step:
delta = delta_A + delta_T. Two facts hold:
- Distance between two solids is 1-Lipschitz in the relative displacement.
- Along a monotone path the joint changes add: the bound from s_i to t plus the bound from t to
  s_{i+1} equals the bound for the whole step.

Together they give, for every t in the step:

```
d(t) >= (d(s_i) + d(s_{i+1}) - delta) / 2
```

So if a CollisionWorld `query(clr + delta/2)` reports neither the pair at s_i nor the pair at
s_{i+1}, then d(t) > clr on the whole step. The port contract (every pair with distance <=
clearance is returned) is all this needs. Steps are chosen so that delta <= delta_max, with
delta_max <= the near-miss clearance (default 0.5 mm, a `SimOptions` value). A pair that is
reported is checked again by halving the step, down to a floor. A pair still inside clr at a
sample is a contact. A pair still inside clr + delta/2 at the floor is a near miss, or
"cannot verify" when the floor is reached without resolving it. Nothing is ever passed on an
unresolved bound.

Example: rho_B = 120 mm, an index of B 0 -> 110 deg (1.92 rad) is a path bound of 230 mm. With
delta_max = 0.5 mm that is 461 samples, each a `setPose` on the workpiece-side bodies and one
`query`. Level 1 skips most of them: over a step the body stays inside its starting bounding box
grown by delta, so the existing "provably far" test applies to grown boxes without any
assumption about translation.

#### 2.3 Which joint path

- **Feed moves in joint mode:** controls interpolate joints together, in a straight joint-space
  line. This is an ASSUMPTION, behind the option `rotary_interpolation: "joint_linear"`.
- **Rapids:** some controls move each axis at its own rate. The path is still monotone in every
  joint, so the bound in 2.1 holds, but the path itself is unknown. With
  `rapid_path: "independent_axes"` the simulator samples the dog-leg path the control runs (axis
  finish order from the rates), like the 3-axis dog-leg today. With `"synchronized"` it samples
  the straight joint-space line. With `"unset"`, a rapid that moves a rotary together with any
  other axis is "cannot verify" (a rotary-only rapid has one path either way).
- **Corner blending/look-ahead:** not modelled, as on the Haas (Setting 85 territory). The
  near-miss band covers small deviations, and qualification measures them.

#### 2.4 TCPC (M3)

With TCPC, joints follow the inverse kinematics of a straight tool-tip path, which is not
monotone in joints near the singularity. The plan: sample in the program's parameter and compute
the joints at each sample. Between samples, bound the joint changes by the per-step maximum over
the parameter interval, using a Lipschitz bound on the IK away from the singularity (cone of
half-angle beta around B = 0). Inside the cone, "cannot verify" unless the move is a pure rotation
about C. This part needs its own review in card V16.

### 3. Stock model (the core decision)

Requirements: stock cut by tools in any orientation (undercuts included). Results stated with
their resolution, as the height map does. Byte-identical across native and browsers. It must fit
the browser and cut a ~100k-motion program in reasonable time, and display.

| | (a) height map per tilt | (b) tri-dexel | (c) sparse voxel / narrow-band SDF | (d) mesh booleans |
|---|---|---|---|---|
| Serves simultaneous 5-axis | **No**: one map per fixed orientation; a simultaneous cut has no fixed orientation. Rejected by the founder as throwaway | Yes | Yes | Yes |
| Conservative, resolution stated | Per map yes; combining maps of different tilts does not preserve it | Yes: the Z grid alone holds material at ray samples exactly as the height map does at cell centres; V4's existing rule (erode the bodies by h*sqrt(2)/2 + tolerance) carries over unchanged. Intersecting the three grids' conservative sets is still conservative and tighter | Yes, same argument per voxel (erode by h*sqrt(3)/2) | Exact in principle; conservativeness depends on how swept volumes are meshed (outer approximation needed) and on robust booleans |
| Determinism | Yes | Yes: segment ends stored as int32 micrometres, rounded in the direction that keeps material; doubles only in IEEE basic ops and sqrt; own trig | Yes, same technique | Floating-point mesh booleans; library parallelism. **Unverified** whether Manifold is byte-identical across platforms |
| Browser memory | Small per map, many maps | 120 mm cube at h = 0.2 mm: 600 x 600 rays per grid, ~2 segments x 8 B: ~6 MB per grid, ~17 MB for three (estimate). Copy-on-write 32 x 32-ray tiles share unchanged tiles between snapshots | Narrow band ~ surface area / h^2: comparable to tri-dexel. A dense 1200^3 voxel grid at 0.1 mm is impossible (1.7 G voxels) | Mesh grows with every cut: millions of triangles after a 100k-motion program |
| Speed (100k motions) | Fast | Per motion: rays in the motion's footprint (~2k for a 6 mm tool moving 5 mm at 0.2 mm) x samples. Ray against solid of revolution is closed form (quadratic per profile segment), so roughly 10^9 simple operations worst case, seconds to tens of seconds in wasm (estimate, to be measured in V12) | Similar order, more cells touched per motion than rays | One boolean per motion on a growing mesh: far too slow for 100k motions at interactive time (judgement; Manifold is fast per boolean but the count kills it) |
| Display | Simple | Z grid alone: blocky prisms (enough for M1). Three grids: a smooth surface by contouring the dexels (M4) | Marching cubes or dual contouring: good | Native mesh: best |
| Fits the existing V4 code | Yes | Yes: tile meshes go through `setGeometry`; the "older mesh holds more material" argument holds as is | Yes | Yes |

**Recommendation: (b) tri-dexel, our own implementation**, built Z grid first (M1), X and Y grids
in M4. No licence-compatible open-source tri-dexel library was found (section 8). The data
structure is small and analytic, and the parts that are hard to get right (conservative rounding,
deterministic ray/solid intersection, tile copy-on-write) are exactly the parts we must review
line by line anyway. Ideas may be taken from CAMotics (GPL-2.0-or-later) and cutsim
(GPL-3.0-or-later), both combinable with AGPL-3.0, with notices if any code is ported.

- One stock model for both machines. The Z-grid dexel stock is a strict generalisation of the
  height map (several segments per column instead of one top). Once it passes the Haas fault and
  clean sets byte-for-byte where the two models agree, the Haas moves to it too. Until then the
  height map stays the Haas's stock and V2's independent second check, so nothing is thrown away
  either way.
- It implements the existing `StockModel` port (createBox, remove for 3-axis toolpaths, isClear,
  topAt; `materialAtZ` kUnsupported like the height map) and registers in
  `stock_model_conformance`. The 5-axis operations it needs (cut with a posed tool, tiles, export)
  are its package header, used by `engine/sim/machine` as `HeightMapStock::snapshotGrid` and
  `release` are used today.
- Cuts with the part rotating are sampled with the bound of 2.1. Leaving material between samples
  only ever leaves more, which is conservative for every stock check. The step is chosen so the
  scallop is under the resolution (fidelity, not safety).

**Fallback: (c) sparse voxel blocks, our own,** if the tri-dexel's surface fidelity or speed
disappoints in V12's benchmark. It has the same conservative argument, the same tiles and the same
export path. OpenVDB (Apache-2.0) would be evaluated only if it builds for wasm without TBB and
passes the determinism gate. Both are **unverified**: OpenVDB lists TBB as a dependency. Mesh
booleans (d) are not the stock model. Manifold (Apache-2.0) remains a candidate for exporting a
finished stock for display or STEP comparison.

### 3a. Dynamic resolution (founder request, 2026-12-23)

A fixed stock resolution is a poor fit for both machines: a coarse grid can miss thin ribs and
shallow contacts, and a fine grid everywhere costs memory and time. The founder asked for the
resolution to be dynamic. The design combines two rules, for the dexel stock (K1) and the height
map (Haas) alike:

1. **Automatic spacing per job.** Before the run, the spacing is chosen from the job and program
   alone: at most a quarter of the smallest cutter radius used, at most half of the smallest
   stepover the program shows (so every pass has sample lines and a rib left between passes is
   seen), clamped to a stated floor and ceiling. The rule depends only on the inputs, never on
   timing or memory, so the choice is deterministic.
2. **Re-check when in doubt.** The run is made at that spacing. Every motion whose verdict could
   change within the resolution is re-checked at a finer spacing over a local window: a near miss
   closer than the cell diagonal, a contact shallower than one cell, or a stock check the coarse
   grid cannot decide. The window's stock is rebuilt at the fine spacing from every earlier motion
   whose swept footprint touches it (deterministic, local), then the motion is checked again. The
   fine result replaces the coarse one for that motion.

Rules that keep it safe:
- Both passes follow the conservative cutting rule (never remove material the tool did not cut),
  so the coarse pass cannot hide a contact; refinement can only settle a borderline case or find
  a new contact, never clear a contact that the coarse rule proves.
- The refinement steps, the fine spacing and a work budget are fixed by the inputs. A borderline
  motion that is still undecided at the finest spacing, or when the budget runs out, is "cannot
  verify", never a pass.
- Results state the resolution: each issue says the spacing it was decided at, and the summary
  says the coarsest spacing used for any motion that could have mattered.
- Prerequisite: an audit of how V4 treats material between sample points (cells or rays), and the
  height-map arc-chord fix (its chords can remove up to resolution/4 too much on the inner side),
  so both stock models meet the conservative rule before refinement relies on it.

Per-tile spacing (fine tiles only where small tools, thin walls or fixtures are) is a later
option inside `engine/stock/dexel`, if memory is tight; it needs its own tests at the boundary
between tiles of different spacing. None of this changes `engine/types` or `engine/ports`.

### 4. Setup format additions (in place; see the Decision section)

By the format's version rules, a new allowed meaning is a new version. Readers accept 3 and 4;
writers write 4. A version 3 file with rotary joints still loads, as today, but a run on it is
"cannot verify" ("rotary machine needs hsim.machine/4"), so no file is ever read "mostly".
Unknown keys stay errors.

Machine file, required when any link has a rotary joint (forbidden otherwise), every value
allowed to be `"unset"`:

```json
"rotary": {
  "B": {"interpolation": "joint_linear", "wrap": "not_continuous"},
  "C": {"interpolation": "joint_linear", "wrap": "shortest_path"}
},
"rapid_path": "unset"
```

| Key | Values | Meaning |
|---|---|---|
| `rotary.<addr>.interpolation` | `unset`, `joint_linear` | how feed moves interpolate this joint without TCPC (2.3). `unset`: feed moves that change it are "cannot verify" |
| `rotary.<addr>.wrap` | `unset`, `not_continuous`, `shortest_path`, `signed_direction`, `unwound` | how an absolute word moves a continuous axis (`not_continuous` required for limited joints, forbidden for continuous). `unset`: absolute words on a continuous axis are "cannot verify" |
| `rapid_path` | `unset`, `synchronized`, `independent_axes` | 2.3 |
| `controller_profile.tool_length_at_m6` | `unset`, `true`, `false` | M2. `true`: the control applies the length of the tool in the spindle at M6, with no G43. Whether a G43 H then adds to it, replaces it or is refused comes from the K1 manual; until then a G43 with `true` is "cannot verify" |
| `controller_profile.dynamic_work_offset` | `unset`, `none`, `{"on": "G254", "off": "G255"}` | M2. The codes the control uses; with codes, the work offset is carried by the workpiece link from the job's `work_offset_pose` |
| `controller_profile.rotary_feed_g94` | `unset`, `combined_deg_mm`, `tool_tip` | M2: how F is read on a mixed move under G94. Feed checks and cycle time only |
| `controller_profile.inverse_time` | `unset`, `none`, `"G93"` | M2, with `capabilities.inverse_time_feed` |
| `controller_profile.tcpc` | `unset`, `none`, `{"on": "G43.4", "off": "G49"}` | M3, with `capabilities.tool_center_point` |
| `tool_changer.type` | adds a type for the K1's changer | M2, after the machine is seen. Today only `umbrella` exists, so the K1 file leaves `tool_changer` out (not checked, said in the assumptions) |

Job file:

| Key | Content |
|---|---|
| `work_offset_pose` | `{"B": 0, "C": 0}` in degrees (`_deg` suffix in the final key names): the rotary positions at which the work offsets were measured. Required for a rotary machine; `"unset"` makes every run "cannot verify" |
| `stock.shape` | optional `"cylinder"` besides the box (round blanks are common on 5-axis) |

### 5. Interpreter (V5, re-scoped)

The options are all in `InterpOptions` and filled from the machine file. **Never assumed.**

- A/B/C accepted only for addresses the machine has. An A word on a B/C machine stays "unsupported
  word 'A'". Values are degrees in the program and radians in `Motion`.
- Rotary words on G0/G1 (M1). They are refused in G2/G3 (rotary helices), in canned cycles, in
  G28/G53 unless documented by the K1 manual, and in cutter compensation.
- G254/G255-like dynamic work offset (M2): only the codes named in `dynamic_work_offset`.
  Anything else in that family is refused.
- Tool length at M6 (M2): with `true`, motions carry the length from the tool table after M6.
  With `unset`, a program without G43 on a rotary machine is "cannot verify" at the first Z move
  after M6 (no silent "length 0").
- G93/G94 (M2): G93 only if `inverse_time` names it. A G93 move without F is an error, as on
  every Fanuc-style control.
- TCPC (M3): only the named codes. `Motion` reports the tip and the tool axis, and V4 solves the
  joints.
- G68.2/G53.1 (tilted plane): only if a K1 post needs it; the default stays refused.
- **Stays refused:** G68 2D rotation, G51 scaling, macros/G65 (including the probe cycles of the
  6th station), probing (G31/G38.x), polar coordinates, and any rotary code not listed.

`Motion` gains rotary from/to, a TCPC flag, a tool axis, and an inverse-time value, as V5's sketch
has them. `gcode_interpreter.h` is a package header, not a port: no RFC is needed and existing
fields keep their meaning.

### 6. Testing and qualification

**K1 fault set** (style of `tests/hsim`, V9; hand-written, unverified, on a synthetic
`test_table_table.machine.json` with invented numbers and no placeholders):

| id | fault | expected | milestone |
|---|---|---|---|
| K01 | B index swings a tall vise into the spindle head | `fixture_contact` on the G0 B line | M1 |
| K02 | index made with the tool not retracted: part sweeps into the flutes | `rapid_into_stock` | M1 |
| K03 | C turn swings a clamp into the holder | `fixture_contact` | M1 |
| K04 / K05 | B over-travel (B120) / under-travel (B-35) | `travel_limit` | M1 |
| K06 | holder into a wall at B90 with short stick-out | `holder_contact` | M1 |
| K07 | rapid into material cut at an earlier tilt (an undercut the height map cannot hold) | `rapid_into_stock` | M1 |
| K08 | trunnion cradle into the spindle nose at B110, Z low | `spindle_contact` / machine contact | M1 |
| K09 | **sampling bound test:** a thin body that crosses the tool only between 1-degree samples | detected (naive sampling misses it) | M1 |
| K10 | near pass within the near-miss band during an index | `near_miss` warning | M1 |
| K11 | simultaneous B/C feed move gouging a fixture (non-TCP) | `fixture_contact` | M1 |
| K12 | continuous C absolute word with `wrap: unset` | cannot verify, line | M1 |
| K13 | combined B/C/Z rapid with `rapid_path: unset` | cannot verify, line | M1 |
| K14 | rotary word in a G2 block; A word on a B/C machine | cannot verify / unsupported word | M1 |
| K15 | G254 with `dynamic_work_offset: unset` | cannot verify | M2 |
| K16 | no G43 and `tool_length_at_m6: unset` | cannot verify | M2 |
| K17 | work offset measured at C90, job says C0 (wrong `work_offset_pose`): part at the wrong place | contact or travel issue | M2 |
| K18 | G93 move without F; G93 with `inverse_time: unset` | error / cannot verify | M2 |
| K19 | probe (T6) in the spindle with M3 | issue (shop rule) | M2 |
| K20 | TCPC code with `tcpc: unset`; TCPC move through the B = 0 singularity | cannot verify | M3 |

Clean set: a 3+2 pocket at five indexes, a 4-axis wrap (B90, C continuous), and a short non-TCP
simultaneous swarf segment. Each must verify, and each is checked by hand-computed poses.

Unit-level: analytic poses (1e-12), a property test of the bound in 2.1 (random bodies and joint
steps, measured displacement <= bound), fast-path vs reference path byte-identical (as
`machine_fast_path_test`), and dexel stock against analytic cuts (box minus cylinder at several
tilts, exact to the stated resolution).

**Qualification on the K1** (in the style of `docs/hsim/qualification.md`, a new
`docs/hsim/k1-qualification.md`):
1. Jog each axis and record the direction for + program values; read the travel at each limit.
2. Measure the B and C pivots. Indicate a bore or sphere on the platter at several B and C angles,
   compute the axis lines, and compare them with the vendor's calibration values. Replace the
   placeholders.
3. Tool length: run M6 and read the position page with and without G43 H, and confirm
   `tool_length_at_m6`.
4. Work offset under rotation: set G54 at B0 C0, index to B90, and read the positions. This
   decides `dynamic_work_offset` and `work_offset_pose`.
5. Rapid path: a combined B/Z rapid in single block with rapid override low, watched and filmed,
   decides `rapid_path`. Do the same for the C wrap rule.
6. TCPC (if offered): a TCPC move at the tool tip with a dial indicator on a sphere.
7. Air-cut correlation of index moves and tilted cuts, as section 4 of the Haas plan.
8. Determinism G5 with rotary programs, then machinist and founder sign-off.

**Questions for InfiMaker:**
1. Which controller and firmware (and version) does the K1 run? Is there a G-code reference
   listing every supported G and M code?
2. Is tool length applied automatically at M6, or by G43 H? Where is the tool table kept?
3. Work offsets: which codes (G54-G59, more)? Is there a dynamic work offset (G254-like), or must
   the post compute XYZ for each index?
4. Is TCPC/RTCP supported, and with which codes? G68.2 or another tilted plane? G93?
5. Under G94, how is F read on a move that combines linear and rotary axes?
6. Are G0 moves synchronised across all axes, including B and C, or does each axis run at its own
   rate?
7. Is C continuous? How does an absolute C word choose its direction? Is incremental C allowed?
   Does the control unwind C?
8. Exact B travel and soft-limit behaviour; machine zero and home positions; axis directions.
9. Pivot geometry: B-axis to C-table-face distance and C axis offset from the B axis; how they are
   calibrated and where they are stored. Is a CAD model (STEP) of the table, trunnion, head and
   enclosure available for collision modelling?
10. Travels, maximum feeds, rapid rates and accelerations per axis (linear and rotary).
11. Tool changer: type, pocket positions, the motion sequence at M6 (which axes move, to where),
    and its clearance envelope.
12. Holder type and gauge-line definition; spindle nose dimensions.
13. Touch probe: how it is called (macros, G31/G38), and how the control prevents spindle start
    with the probe loaded.
14. Arcs (planes, R and IJK modes, tolerance), canned cycles, subprograms, block delete,
    power-up units.
15. Which Fusion 360 or other post does InfiMaker recommend, and under what licence?

### 7. Determinism

Rotations use a deterministic `sin`/`cos` in our tree (`engine/sim/machine/det_trig`), identical
on every platform. It is a port of fdlibm's `__ieee754_rem_pio2` argument reduction (medium-size
path; the domain ends below 2^20 quarter turns, so the Payne-Hanek large-argument path is not
needed and not ported) and its `__kernel_sin` / `__kernel_cos` polynomials, from FreeBSD
`lib/msun` (registry entry `fdlibm-trig`, Sun fdlibm notice, approved by the founder
2026-12-23). Accuracy is fdlibm's (below one ulp); the arguments nearest a multiple of 90 deg
snap to exact 0 / +-1. It is used by the kinematics, the rotary sweep and the dexel cutter poses.
No platform libm call is in the result path, and all builds keep floating-point contraction off.
Dexel segment ends are integers.

### 8. Reuse (licence findings, checked 2026-12-23)

| Candidate | What it offers | Licence (source) | AGPL-3.0 compatible (registry) | Use |
|---|---|---|---|---|
| OpenVDB | sparse voxel / level sets | Apache-2.0 (LICENSE on master, **verified**) | yes (approved) | fallback (c) only if it builds for wasm without TBB (**unverified**) and passes G5 |
| NanoVDB (in OpenVDB) | compact read-mostly VDB | Apache-2.0 (SPDX in `NanoVDB.h`, **verified**) | yes | not suited to incremental cutting (read-mostly) |
| Manifold | robust mesh booleans, wasm build | Apache-2.0 (LICENSE, GitHub API, **verified**) | yes | not the stock; possible export/display tool later |
| OpenCAMLib | drop/push-cutter for CAM | LGPL-2.1 (COPYING, **verified**; "only" vs "or later" per file **unverified**) | yes (both approved) | no stock model of its own (the cutting simulation lives in cutsim); none here |
| cutsim (aewallin) | octree cutting simulation, 3-axis | GPL-3.0-or-later (COPYING GPLv3; header "version 3 or later" in `octree.hpp`, **verified**; last change 2011) | yes | ideas only |
| CAMotics | 3-axis cutting simulation (README: 3-axis) | GPL-2.0-or-later (LICENSE and a source header, **verified** on two files; not every file checked) | yes (use under GPL-3.0) | ideas, or ported with notices |
| libfive | implicit (F-rep) kernel | core MPL-2.0 (README and source header, **verified**; no "Incompatible With Secondary Licenses" in README; per-file not checked); Studio GPL-2.0-or-later | yes | not suited to incremental stock |
| CGAL | Nef polyhedra, booleans | GPL-3.0-or-later / LGPL-3.0-or-later per package (`Installation/LICENSE`, **verified**) | yes | too slow for 100k booleans (judgement) |
| FreeCAD CAM simulator (MillSim) | GPU display simulation, 3-axis | LGPL-2.1-or-later (SPDX in `MillSimulation.h`, **verified**) | yes | display reference only; not a checkable stock |
| FCL | already the CollisionWorld backend | BSD-3-Clause (registry) | yes | unchanged; rotary sweep is sampled through the port |
| Tri-dexel libraries | none open-source found (web search 2026-12-23; RhinoCAM's tri-dexel engine is commercial) | n/a | n/a | write our own |
| MillSimSharp | voxel milling simulation, C# | MIT per NuGet listing (**unverified** from its LICENSE) | yes if MIT | not usable (C#), ideas only |
| musl / FreeBSD msun trig | sin/cos kernels | Sun fdlibm notice on the kernels (FreeBSD `lib/msun/src` files, **verified** at commit 9f2beae; musl itself is MIT) | yes (`SunPro`, approved by the founder 2026-12-23) | ported from FreeBSD msun into `det_trig.cc` (section 7) |

Autodesk's posts are "All rights reserved". Nothing in this RFC copies, quotes or derives from
them, and nothing from them may enter the tree.

### 9. Frozen interfaces (`engine/types`, `engine/ports`)

**No change is needed for M1 to M3.**
- `engine/types/machine.h` already has rotary joints, origins, continuous axes, the table-table
  kinematic type, and the capabilities `tiltedPlane`, `toolCenterPoint`, `inverseTimeFeed`
  (RFC 0007). Rotary modes (wrap, interpolation, rapid path), dynamic work offsets and tool length
  at M6 are controller behaviour the simulator needs. They live in the hsim setup package
  (`engine/sim/setup`, not frozen), like every other controller-profile value.
- `engine/ports/collision_world.h`: the rotary sweep uses only `setPose`, `setGeometry` and
  `query`. The translation-only `sweep` keeps its contract (RFC 0008 already says callers sample
  rotations).
- `engine/ports/stock_model.h`: the dexel stock implements it unchanged. The posed-tool cutting
  API is its package header, used by the simulator.
- `engine/types/toolpath.h` has no tool axis. That matters for 5-axis **CAM operations** and posts,
  not for hsim, which reads NC programs.

Deferred to a later RFC (out of scope here): when a 5-axis **post** is written for the K1, posts
must read the same wrap rule and TCPC codes as the simulator (RFC 0007 "one source"). That RFC
would move `wrap` into `Joint` and add a tool axis to `LinearMove`, and it would update
`genericTrunnionAC()`, `WasmtimePostRuntime::machineJson()`, `post_runtime_conformance` and
`types_test` in the same change.

## Affected fakes and conformance suites

- None changed by this RFC (no frozen interface changes).
- New: the dexel stock registers in `engine/conformance/stock_model_conformance`
  (`registerStockModelSuite("dexel", ...)`). It passes the existing cases and gains new cases
  (undercut, tilted cut) only in its own test target, so the height map and `FakeStockModel` are
  untouched.
- `FakeCollisionWorld` (exact for spheres, boxes and z-cylinders) is used by the rotary-sweep
  tests with bodies posed by rotations. It returns kUnsupported for rotated cylinders, so the
  analytic sweep cases use spheres and boxes. Analytic cases with rotated boxes may need the fake
  to handle oriented boxes. If so, V11 says so and stops (a fake change is part of the
  conformance contract).
- `engine/fixtures`: `genericTrunnionAC()` stays as RFC 0007 defined it. The K1-like synthetic
  machine for tests is a setup fixture (`fixtures/hsim/machines/`), not an engine fixture.

## Proposed task cards (scopes only; cards to be written after acceptance)

| Card | Milestone | Scope | Owns |
|---|---|---|---|
| V19 | now | pre-run refuses a machine whose `controller` is not `haas` until a dialect profile exists | `engine/sim/setup` |
| V10 | M1 | deterministic trig; kinematics uses it; property tests | `engine/sim/machine/kinematics*`, a small math helper |
| V5 (re-scoped) | M1, M2, M3 | interpreter: A/B/C joint words, then the M2 options, then TCPC, all from `InterpOptions` | `engine/sim/interp` |
| V11 | M1 | rotary sweep with the 2.1 bound, level-1 rotary bound, rotary travel and rates | `engine/sim/machine` |
| V12 | M1 | dexel stock (Z grid, tiles, posed-tool cuts, export mesh), StockModel conformance, benchmark against the height map | `engine/stock/dexel` |
| V13 | M1 | machine sim on the dexel stock in the workpiece frame; cuts under rotation; Haas parity run | `engine/sim/machine` |
| V14 | M1, M2 | the section 4 keys in the machine/job readers and writers (in place), docs | `engine/sim/setup`, `docs/formats` |
| V15 | M2 | the K1's control modes, split per mode once InfiMaker answers; K1 tool changer | `engine/sim/*` |
| V16 | M3 | TCPC: table-table IK, joint-path bound, singularity handling | `engine/sim/machine` |
| V17 | M4 | tri-dexel X/Y grids, contoured display, viewer animating rotary links (with A4) | `engine/stock/dexel`, `app/web` |
| V18 | M1 to M4 | K1 fault and clean sets, synthetic table-table machine, K1 qualification doc and release gate | `tests/hsim`, `docs/hsim` |
| V20 | after M1 (Haas and K1) | dynamic resolution (section 3a): automatic spacing per job and re-checking borderline motions at a finer spacing; prerequisite audit of between-sample material and the height-map arc-chord fix | `engine/sim/machine`, `engine/stock/heightmap`, `engine/stock/dexel` |

## The K1 placeholder fixture

`fixtures/hsim/machines/infimaker_k1.machine.json` loads in `hsim.machine/3`
(`HsimSetup.InfimakerK1PlaceholderLoads`). Every published or guessed value is in `placeholders`.

- **Expressed:** a table-table tree (base, Y saddle, B trunnion, C platter as the workpiece link;
  X carriage and Z head on the tool side, a **guess**), B -30..110 deg, C continuous, 20,000 rpm,
  6 pockets, box/cylinder bodies for the platter, cradle, spindle nose and head, a controller
  profile with every unknown setting `"unset"`.
- **Not expressible, left out:** the 6-station tool changer (only `umbrella` exists); the
  controller family (`fanuc` is a placeholder guess, and the key is not checked today; see
  Problem 5); rotary interpolation, wrap and rapid path; dynamic work offset; tool length at M6;
  TCPC and G93 codes; the work-offset pose. All are proposed in section 4.
- It cannot be simulated: `MachineSim` refuses rotary joints and the interpreter refuses A/B/C.

## Alternatives considered

- **3+2 first with one height map per tilt.** Quick for indexed work, but its stock and its
  per-orientation logic would be thrown away for simultaneous 5-axis. Rejected by the founder.
- **Continuous collision for rotations in FCL.** Rejected in RFC 0008 (determinism and
  conservativeness across versions). The sampling bound in 2.1 and 2.2 is simple to review and
  provably never misses.
- **Exact analytic swept volumes of the tool under 5-axis motion.** Exact, but the geometry
  (envelope surfaces of solids of revolution under screw motion) is research-grade and hard to make
  robust. Sampling plus conservative rounding gives a stated bound with much less code.
- **Sparse voxels as the main model.** A good fallback (section 3). Dexels need fewer cells for the
  same resolution along one direction and keep exact segment ends along it.
- **Mesh booleans as the stock.** Too slow over 100k motions, with determinism unverified.
- **GPU image-space simulation (FreeCAD MillSim style).** Good display, but not a checkable,
  deterministic stock for contact decisions.
- **Porting CAMotics' simulator.** 3-axis only, so it would need the same 5-axis work. Its
  licence is fine (GPL-2.0-or-later).
- **Wait for the K1 and do nothing now.** The rotary sweep, the dexel stock and the format work do
  not depend on the K1's unknowns, so M1 can proceed. M2 is ordered by InfiMaker's answers.

## Decision

Decided by the founder:
- 2026-12-23: the one-design milestone plan, M1 to M4, accepted, with the aim of finishing all
  four before the K1 is delivered.
- 2026-12-23: trig: the fdlibm (SunPro) notice is approved (added to the registry's approved
  licences), so the sin/cos kernels may be ported from fdlibm (FreeBSD msun or musl) in place of
  our own series code.
- 2026-12-23: stock model: tri-dexel, written in our own code, accepted (sparse voxels stay the
  fallback).
- 2026-12-23: formats: this is beta software, so the new keys go into the existing machine and
  job formats in place, with no version bump and no compatibility readers until 1.0. Safety rules
  stay: unknown keys are refused and "unset" means cannot verify. Where section 4 says `/4`, read
  "the current format". Controller profiles (RFC 0011) may reshape these files further.
- 2026-12-23: dynamic resolution (section 3a) added at the founder's request: automatic spacing
  per job plus re-checking borderline motions at a finer spacing, for both machines (card V20).

Still to decide:
1. (decided above)
2. (decided above: tri-dexel)
3. (decided above: fdlibm)
4. (decided above: in place, no version bump)
5. whether V19 (controller check) goes in now, ahead of everything else;
6. who sends the questions in section 6 to InfiMaker.
