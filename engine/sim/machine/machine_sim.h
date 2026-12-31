// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4, milestone 1: runs an interpreted NC program (V1/V6) on the machine model of the
// shop's 3-axis Haas (RFC 0007 tree, V7 setup) and checks every motion for axis travel, feed
// limits, and contact between machine bodies, the tool assembly, fixtures, and stock through
// the CollisionWorld port (RFC 0008). Safety-critical: decides whether hsim may say "verified".
//
// FAIL CLOSED (decision 0009 rule 1). The result is kVerified only if every interpreted motion
// was simulated and nothing was found. A motion that cannot be modelled exactly (or
// conservatively, as stated below) is a kCannotVerify issue carrying its program and line;
// never a silent pass. simulatedMotions must equal interpretedMotions, or the result is
// kCannotVerify. A program with no motion at all is kCannotVerify ("no motion in the program";
// founder decision): nothing was verified.
//
// Where the state comes from. The interpreter (V1/V6) reports every motion with the modal state
// of its block (Motion::wcs, incremental, lengthComp, hRegister, tool, g28Block, machineCoords /
// machineTo, localShift, offsetChanges) and, between motions, its events (InterpResult::events:
// tool changes, stops, dwells, coolant, notes) and offset changes (InterpResult::offsetChanges),
// each with the number of motions before it. V4 replays exactly that stream; it does not replay
// program flow. Two facts are not on the motions yet (needed change, V6: Motion axis words, and
// an event for G43/G49 blocks without motion), so V4 reads single lines (line_words.h): the axis
// words of a motion's own block, and the blocks between two motions when the flow between them
// is plain file order (same program, no M97/M98/M99 on the way). Where the flow goes through a
// call or jump, a G43/G49 there is seen only through the next motion's state; a G43/G49 there
// that leaves the state as it was is not seen (documented residual, see V4.md). If V4's
// tool length state ever differs from the interpreter's on a motion, that motion is "cannot
// verify".
//
// Machine state (what the control does, not what the program text shows)
//   - Axis positions are the control's machine coordinates (RFC 0007 joint values): for a
//     commanded axis, X = x + W.x, Y = y + W.y, Z = z + W.z + H, with W = work offset (as G10
//     left it) + the job's G52 at start + Motion::localShift (G52 / G92), and H only while G43
//     is active (the H value is the job's geometry + wear, as G10 L10/L11 left it). An axis the
//     block does not name does not move. Offsets and H therefore change machine positions only
//     on axes commanded afterwards (assumption, see assumptions()).
//   - Offset changes (G10 L2/L20/L10-L13, G52, G92 with Setting 33 HAAS) are applied before the
//     motion at their motionIndex. Nothing moves when an offset changes; the part does not move
//     either (stock and fixtures stay where the job's setup work offset puts them). G10 on a
//     work offset the job does not give makes the axes it does not set unknown ("cannot
//     verify" when placed). G10 on an H the job does not give makes that H unknown. The
//     interpreter refuses later use of a G10-changed H or D.
//   - G52 at program start (JobFile::g52AtStart): under Setting 33 HAAS a G52 shift survives
//     power-up, RESET and M30. "unset" makes every run "cannot verify" (setup issue; the pre-run
//     check reports g52_at_start_unset too). A non-zero value is added to every work offset;
//     a program that then changes G52 or G92 is "cannot verify" at that block (the
//     interpreter's G52/G92 arithmetic starts from a zero G52).
//   - G53 (Motion::machineCoords): a rapid to Motion::machineTo on its non-NaN axes, in machine
//     coordinates with no tool length offset; other axes stay. Straight and dog-leg paths are
//     swept. The interpreter refuses G53 Z while G43 is active (program G53 G49 Z..) unless the
//     machine file says g53_ignores_length_offset (then this rule is the one the control
//     follows, and the interpreter refuses program Z moves until G43 H / G49 again), G53 in
//     G91 and in a canned cycle.
//   - G43 / G49: a G43/G49 in a block that places Z (G0/G1 with Z, G28 with Z, G53 with Z)
//     takes effect on that Z move; anywhere else Z is unknown afterwards (the control may move Z
//     to apply it).
//   - The physical tool hangs from the spindle gauge point by the tool's REAL gauge length
//     (ToolAssembly::gaugeLength), not by H: a wrong H puts the real tool where the control
//     sends it, which is what crashes.
//   - Part zero (where the stock and fixtures of the setup work offset sit) depends on how the
//     shop measured H (JobFile::toolLengthReference). H = S + L, with L the real gauge length
//     and S = 0 for "tool_length" or the machine Z of the setter top for "table_setter" (tool
//     lengths touched off on a setter mounted on the table; G54 Z measured from the setter
//     top). The control puts the gauge line at Zprog + offset.z + H, so the real tip is at
//     Zprog + offset.z + S: part zero is where the gauge point stands at machine
//     (offset.x, offset.y, offset.z + S). Same formula for every work offset. With S = 0 this
//     is the old H = L rule.
//   - Tool length check: when a motion first places Z with a (spindle tool, H) pair, H - S must
//     equal the tool's gauge length within JobFile::lengthCheckTolerance, else
//     kToolLengthMismatch (error, with both numbers, on the line that set the H). This also
//     catches an H left active across a tool change. V7's pre-run check reports the same
//     before the run.
//   - Program start: every axis position is unknown (the control is wherever the last program
//     left it) unless SimOptions::initialPosition is set, and no tool is known.
//   - M06 (InterpEvent kToolChange, before the motion at its motionIndex): Z moves to
//     tool_change_position.z with the old tool, then X/Y as the dialect's tool.change xy_move
//     says (the machine file's tool_change_xy on a Haas; "unset" falls back to
//     SimOptions::toolChangeXY, whose default
//     kUnknown makes X/Y unknown afterwards). With tool_change_position, the X/Y move to the
//     tool-change position (at the tool-change Z) is a second leg with the old tool. Each leg
//     is simulated as a rapid (straight and dog-leg swept, travel checked, stock removed);
//     from a position that is not fully known a leg is accepted only by vertical separation,
//     else "cannot verify". With no tool known in the spindle (no M06 before) nothing is swept,
//     with a stated assumption. The tool bodies are swapped and the stock is refreshed.
//     M06 asking for the tool already in the spindle (spindle tool known) follows the
//     dialect's tool.change skip_same_tool (Haas Setting 49, skip_same_tool_change): ON,
//     nothing moves; OFF, the full move above; unset, the move is swept in case it happens
//     and Z is unknown afterwards.
//   - G28 (Haas: return to machine zero): rapid to the intermediate point (G91: current plus
//     the increment; G90: work coordinates), then the named axes to joint value 0. G28 with no
//     axis word: every axis to joint value 0, swept straight, dog-leg, and Z first (the order
//     the control moves the axes in is not confirmed). With the dialect's home.reference_return
//     cancels_length_offset true (the machine file's g28_cancels_length_offset on a Haas), G43
//     is cancelled after the G28 block's moves (the interpreter's rule, so the safety net
//     below holds);
//     the interpreter then knows machine home in program coordinates (from the job's work
//     offsets), and G91 words after G28 are placed.
//   - G43 H / G49 in a block that also has a G91 Z word: the interpreter keeps its program Z
//     when H changes, so its start Z is checked against the machine with the H in force before
//     the block, and the end with the new H: the move is the increment plus the change of H.
//   - Motions that depend on where the interpreter thinks the tool is (G91 words, arcs, canned
//     cycles, cutter compensation) are "cannot verify" unless the interpreter's start point,
//     mapped through the current offset and H, equals the machine position (1e-6 mm). This
//     closes the first move after M06 / G28 / an offset change.
//   - Unknown start position: a motion from an axis position that is unknown is simulated
//     only if every unknown axis is linear and horizontal and every moving-vs-static body set
//     stays vertically separated by more than the near-miss clearance over the whole motion
//     (then no X/Y path can make contact); otherwise "cannot verify".
//
// Motion paths
//   - Linear feed: one straight segment in joint space. On this machine every link only
//     translates, so the translation-only sweep of RFC 0008 is exact.
//   - Rapid and G28: the straight segment AND the dog-leg path (every axis at its own
//     rapid_rate, all starting together) are both swept, because the control's rapid path is
//     not confirmed. Rapid rates of 0 leave only the straight path (stated in assumptions).
//   - Positioning feed (machine file shop_rules.positioning_feed, ShopRules::positioningFeed):
//     the shop's Fusion post writes rapids that move more than one axis as G1 at a fixed high
//     feed (F300. in/min). A G1/G2/G3 motion not from a canned cycle whose feed is at or above
//     the positioning feed keeps its programmed path (straight line or arc: it is a feed move,
//     no dog-leg) but is treated as a rapid for the stock: flutes entering stock are
//     kRapidIntoStock (same kind, so every consumer of rapid_into_stock blocks on it; the
//     message says "positioning feed"), the shank / holder are checked against the stock before
//     the motion (no own-cut re-check: the move is not a cut), and V2's second check sees it as
//     a rapid. Stock: like every rapid, V2 removes what it cuts. That is chosen over leaving the
//     material because it keeps V2's independent check (which also catches contacts shallower
//     than the stock tolerance), and removal changes the stock only where V2 reports a rapid into
//     stock, i.e. only in a run that is already not verified. Canned-cycle feeds are never
//     positioning: a rigid-tap feed (pitch x rpm) can legitimately be as high. Unset: every feed
//     move is a cut (stated in assumptions).
//   - Arcs: chords with deviation <= maxChordDeviation (curvature bound R * phi^2 / 8, valid
//     for helices), plus the start/end radius mismatch; that total is added to every clearance
//     on the arc, so chords never hide a contact. Travel is checked at the chord vertices and
//     at the arc's own axis extremes (every multiple of 90 deg inside the sweep), so the arc's
//     bulge past its chords never hides an over-travel.
//
// Contacts (per motion, per moving body and world, the first contact along the motion)
//   flutes vs stock while feeding ................ cutting, not an issue
//   flutes vs stock on a rapid / G28 ............. kRapidIntoStock
//   flutes vs stock on a positioning feed ........ kRapidIntoStock, message "positioning feed"
//   shank / holder vs stock ...................... kShankContact / kHolderContact
//   spindle-link machine body vs stock ........... kSpindleContact
//   anything vs a fixture ........................ kFixtureContact
//   tool / spindle bodies vs other machine bodies, kMachineContact
//     and workpiece-side bodies vs machine bodies
//   distance in (0, nearMissClearance] ........... kNearMiss (warning); not for flutes vs stock
//   table-side body vs the tool changer at M06 ... kToolChangerContact (see "Tool changer")
//   axis past travel ............................. kAxisOverTravel (axis, value, limit)
//   joint feed above max_feed .................... kFeedOverLimit (warning)
//   feed move with the spindle off ............... kSpindleOffFeed
//   spindle turning with the reference tool in ... kReferenceToolInSpindle (job tool_length_reference
//     kind reference_tool; on the first motion with the spindle on, or the M03/M04 line between
//     motions in plain file order; once per load of the tool)
//   feed move with M03/M04 at S0 ................. kSpindleOffFeed (an S word ran, speed <= 0)
//   feed move with M03/M04 and no S since start .. kCannotVerify (the last program's S)
// Each issue carries program, line, motion index, body names, axis positions at the contact,
// the work offset and the H register and value in use, and the stock snapshot.
//
// Boring bars (job "boring_bars", setup::BoringBarSpec). A boring bar cuts with one insert on
// one side, so it is a solid of revolution only while its spindle turns. Per motion
// (Motion::spindleOn, Motion::spindleOriented from the interpreter):
//   - spindle turning: the tool's revolved flutes, which the job requires to be the circle the
//     insert sweeps (cutter diameter = 2 x insert reach). Same as any other tool.
//   - spindle oriented (M19, or the G76/G77 oriented stop) and the insert direction known:
//     "boring bar" (a cylinder of the bar diameter, tip to flute length) and "insert" (a prism
//     from the spindle axis out to the circle the cutting edge sweeps, insert width across,
//     insert height up from the tip, turned to the job's direction in program XY;
//     tool_bodies.h insertMesh) replace the flutes, with the flutes' role. So a G76/G77 shift
//     away from the wall is clear and a shift into it (or a direction that points the insert
//     the way the bar shifts) is kRapidIntoStock. The prism contains the real insert and its
//     joint to the bar (conservative). Level 1 covers the prism by its local box, the bar by
//     its profile bands.
//   - spindle stopped otherwise (M05, M06, G86, or oriented with the direction "unset"): the
//     revolved flutes contain the insert at every angle, so nothing found means nothing can
//     touch; a contact they find is reported as kCannotVerify (the insert direction is not
//     known), never as a pass. Near misses stay warnings.
//   - a motion with a boring bar's spindle stopped removes no stock (a stopped insert does not
//     cut; leaving the material is conservative) and is not given to V2's round-tool check.
// A drag of the insert along the bore wall at zero clearance (a retract without a shift) is
// below the stock resolution and is not reported (see "Stock contacts").
//
// Tool changer (machine file "tool_changer", setup::ToolChangerSpec; umbrella / carousel type).
// At M06 the carousel slides in over the spindle, the tools are exchanged, the carousel turns to
// the pocket and slides back. The spindle tool is checked by the M06 Z move above; this check is
// for the carousel and the tools hanging in it, against everything on the table side.
//   - When: at every M06 that moves (not a Setting 49 skip), after Z reached
//     tool_change_position.z and X/Y did what tool_change_xy says, with the stock as cut so far
//     (the export made at that tool change; the job's stock box if tracking stopped).
//   - Envelope, in the frame of the machine's root link (the column carries the carousel): the
//     disc of radius diameter / 2 + R, its centre moving on the straight segment from
//     center_parked to center_in (both relative to the spindle axis), as a convex prism over the
//     hull of two circumscribed 32-gons (tool_changer.h, contains the swept disc), from
//     zLow = min(G + underside_z, G - L) up to G + 1000 mm. G = spindle gauge line Z at the
//     tool-change position; L = the longest gauge length and R = the largest tool radius
//     (cutter, shank, holder) of EVERY tool of the job: during the exchange the old tool and
//     every other tool hang in the carousel from the pocket, which holds the holder at the
//     spindle's gauge line height. Tools left in the carousel from other jobs are not seen
//     (assumption). The real carousel is inside the envelope (the disc radius grows by R
//     everywhere, the tools hang down over the whole footprint).
//   - Table-side bodies: fixtures, the stock, and machine bodies on links that are rigidly
//     connected neither to the root nor to the spindle, posed at the current X/Y. A body within
//     nearMissClearance of the envelope is kToolChangerContact (error, touching or inside) or
//     kNearMiss (warning), on the M06 line, bodies {"tool changer", body}. Each body is first
//     tested by its box (a lower bound on the distance; skipping a far body changes nothing),
//     then exactly by a CollisionWorld query (a fresh world per M06).
//   - Placeholders (fail closed): a tool_changer value listed in the machine file's placeholders
//     is never used. If center_in, center_parked, diameter or underside_z is a placeholder, or
//     X/Y are unknown at the M06, the changer may be anywhere in X/Y; the M06 is then accepted
//     only if the highest point of every table-side body (its posed box) is more than
//     nearMissClearance below zLow, with zLow = min(G + underside_z, G - L) when underside_z is
//     known and G - L - 50 mm when it is not (the 50 mm margin: assumed, stated in the result,
//     for the pocket clips below the gauge line). Otherwise "cannot verify" on the M06 line. Any
//     placeholder also makes the whole run "cannot verify" (setup issue), as always.
//   - Needs a head that does not move in X/Y and X/Y axes that move horizontally (checked; else
//     every M06 is "cannot verify"). No tool_changer: not checked (stated in assumptions).
//
// Stock contacts (3-axis machines; rotary machines: "Rotary axes" below). The stock is V2's
// height map (HeightMapStock), cut motion by motion by this
// simulation, exported as a closed mesh (heightmap_mesh.h) into the CollisionWorld at each tool
// change and whenever stockRefreshVolume mm^3 were removed since the last export. Between
// exports the mesh holds at least as much material as the current stock (removal only takes
// material away), so it never misses a contact. A stock contact or near miss found on a
// mesh older than the current stock is confirmed before it is reported: for flutes on a rapid
// by V2's own isClear() on the current snapshot, for the other bodies by exporting the current
// snapshot and checking the motion again. A shank, holder, or spindle contact with the stock
// on a feed is then checked once more against the motion's own cut (the flutes cut ahead of
// the bodies that trail them, as in a plunge): the motion is split into pieces of at most
// min(5, half the height of the lowest non-flute tool part above the tip) mm, and piece k is
// swept against the stock after pieces 0..k-1; a body trailing the flutes never reaches what
// the current piece removes, so this cannot hide a contact. Each issue says which snapshot
// decided it. Near misses are not reported for the shank against the stock (it rides in its
// own cut).
//   - "G91 G28 Z0." or "G53 Z<top of Z travel>" before the first M06 (no known tool) is
//     accepted as a straight retract to machine Z home, with a stated assumption; other motions
//     without a known tool cannot be verified.
// The height map records material at cell centres; to compare bodies with it consistently the
// tool bodies used against stock are shrunk radially by resolution * sqrt(2) / 2 +
// stockContactTolerance and raised by stockContactTolerance (tool_bodies.h erodeProfile): a
// contact reported against the mesh then is a contact in V2's own terms. Stock contacts
// shallower than that tolerance are left to V2's checks, which run on every removal as an
// independent second check (holder as V2's conservative cylinder) and are reported as
// kHeightMap* issues.
//
// Result data for the browser (MachineSimResult)
//   - sweptPaths: one entry per simulated motion and per tool-change move, in execution order:
//     the joint values (machine X/Y/Z) at every segment boundary of the path V4 swept (G28 via
//     point and home, arc chords, the tool-change retract), plus `alternates`: every other path
//     swept for the same motion (the dog-leg of each rapid leg with every axis at its own rapid
//     rate; Z-first for G28 without axis words). `fromUnknown`: accepted by vertical separation
//     from an unknown position (NaN joints), not swept against bodies. Motions that were not
//     simulated ("cannot verify") have no entry. The app draws these instead of re-deriving the
//     machine path.
//   - Issue::contactMachine / contactWork: on every contact and near-miss issue
//     (hasContactPoint), the closest point on the body that was hit, in the machine frame (RFC
//     0007 base frame at the contact pose) and in the motion's work coordinates (part zero of
//     its work offset, G52 at start and local shift included; Z as the tip program Z); the
//     moving body's closest point as movingPointMachine / movingPointWork (equal when
//     touching). Stock contacts use the eroded tool (see "Stock contacts").
//   - interpreterWarnings, events, offsetChanges: InterpResult::warnings / events /
//     offsetChanges passed through unchanged.
//
// Performance (two levels; SimOptions::referencePath turns every fast path off, and tests
// compare whole results with it on and off)
//   - Level 1, "far away" (provablyFar in machine_sim.cc, argument there line by line): before
//     a moving body is swept exactly against its world, a lower bound on its distance to every
//     static body is checked: boxes of the tool's profile bands, posed at both ends of each
//     piece of the move (diagonal moves cut into pieces of at most 2 mm), against the static
//     bodies' boxes, and against the stock through a max-height pyramid over the exact stock
//     mesh the world holds (height_bound.h). If the bound exceeds the clearance plus 0.1 mm,
//     the exact sweep could report nothing and is skipped. Not a likelihood: a bound.
//   - Level 2, exact: the CollisionWorld sweep, unchanged in meaning. A new stock mesh is put
//     into a world only when a level-2 query there needs it (lazy upload); queries see the
//     same geometry as if every refresh had been uploaded at once.
//   - The height map frees each snapshot once replaced, so memory does not grow with the
//     program; SimOptions::sweptPathSink streams swept paths for very long programs.
//   - SimOptions::progress reports motions handled; it never affects the result.
//
// Rotary axes (RFC 0010 M1, cards V11 and V13). Machines whose moving joints are linear X, Y, Z
// plus rotary joints (A/B/C) are replayed in joint mode: X/Y/Z words are machine-axis positions
// relative to the work offset, A/B/C words joint values; no dynamic work offset, no TCPC.
//   - Every machine or control behaviour comes from the options, never from the code: wrap and
//     interpolation per axis and the rapid path (SimOptions::rotaryAxes / rapidPath, which must
//     equal the interpreter's InterpOptions), the rotary pose at which the work offsets were
//     measured (workOffsetPose; a missing address makes every run "cannot verify", naming
//     work_offset_pose) and the joints at program start (initialRotary; must equal the
//     interpreter's InterpOptions::rotaryStart where that is given).
//   - Each motion uses the interpreter's Motion::rotaryFrom/rotaryTo, checked against the joints
//     this replay followed. A rotary position not known at the start of a motion (NaN, no initial
//     value) is "cannot verify": where the table and everything on it stand is not known.
//   - Every motion is checked with the posed bodies, tilted or not (rotary_replay.h): rotating
//     motions through the proven sampled sweep (rotary_motion.h sweepJointPath, RFC 0010 2.2),
//     non-rotating motions as straight sweeps at the current pose. Nothing assumes an untilted
//     table.
//   - The stock is a DexelStock in the part frame (engine/stock/dexel), cut by the posed tool;
//     under rotation it is cut at sampled poses and only ever under-removed (the conservativeness
//     rule in rotary_replay.h). Its own checks add kDexelRapidIntoStock, kDexelHolderContact and
//     kDexelShankContact; MachineSimResult::stockHash is its content hash at the end of the run.
//     3-axis machines keep the height map described above, unchanged.
//   - SweptPath::rotary holds the joint values at each entry of SweptPath::joints.
//   - Not modelled yet on rotary machines (each is "cannot verify" or stated as an assumption):
//     the tool changer check, boring bars, feed-rate limits on rotating moves, and accepting a
//     move from an unknown X/Y/Z position other than by vertical separation.
//
// Determinism: issues are sorted by motion index (execution order), then line, kind, and body
// names. No unordered containers, no clocks, single-threaded. The CollisionWorld factory is
// injected; the FCL adapter (engine/adapters/fcl) and the test fake both work.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/ports/collision_world.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::sim::machine {

using CollisionWorldFactory = std::function<std::unique_ptr<CollisionWorld>()>;

// Where X and Y go at M06 (used while the machine file says tool_change_xy "unset"; a set value
// in the machine file replaces this). The machine file's tool_change_position gives all three axes, but
// many Haas mills move only Z for a tool change; until the shop confirms, the default treats
// X/Y as unknown after M06 (see "Unknown start position").
enum class ToolChangeXY { kUnknown, kStay, kMoveToToolChangePosition };

struct SweptPath;

// Counters of the two-level contact check, for tests and benchmarks (SimOptions::stats). They
// describe the work done, never the result.
struct SimStats {
  long long level1Skipped = 0;   // exact sweeps skipped: level 1 proved the body far (boxes or bounds)
  long long level2Sweeps = 0;    // exact sweeps run (CollisionWorld::sweep calls)
  long long stockUploads = 0;    // stock meshes put into a collision world
  // Rotary sweep (rotary_motion.h, V11).
  long long rotarySamples = 0;   // CollisionWorld queries at samples
  long long rotarySteps = 0;     // sampling steps before halving
  long long rotaryLevel1Skipped = 0;   // steps skipped by the grown-box test
  long long rotaryRefinements = 0;     // halvings
};

// Rotary-axis behaviour that the CONTROL decides (RFC 0010 sections 2.3 and 4). One definition
// for the interpreter and this simulator: sim::RotaryWrap, sim::RotaryInterpolation,
// sim::RapidPath and sim::RotaryAxisOptions in engine/sim/interp/gcode_interpreter.h (this
// package depends on the interpreter, not the other way round). Never assumed: every default is
// "unset", and a motion that depends on an unset value is "cannot verify" (rotary_motion.h).
// The setup readers (hsim.machine/4, V14) fill these from the machine file. What each value
// means for the machine model:
//   wrap: how an ABSOLUTE word moves a continuous rotary axis.
//     kUnset           absolute words on a continuous axis are "cannot verify"
//     kNotContinuous   for limited axes (the word is the joint value); "cannot verify" on a
//                      continuous axis (contradiction)
//     kShortestPath    the axis turns by the shorter way to the word's angle modulo 360 deg; a
//                      move of exactly 180 deg is "cannot verify" (either way is shortest)
//     kSignedDirection accepted for the format, not implemented by RotaryMachineModel: its
//                      meaning differs between controls and is not confirmed, so absolute words
//                      are "cannot verify" there
//     kUnwound         the word is the joint value, like a linear axis (C720 turns twice)
//     Incremental words move by the increment under every value (no ambiguity).
//     A limited axis takes the word as the joint value with kUnset or kNotContinuous; any other
//     value there is "cannot verify" (contradiction).
//   interpolation: how a FEED move interpolates the joint without TCPC.
//     kUnset           feed moves that change the joint are "cannot verify"
//     kJointLinear     straight line in joint space with every other joint
//   rapid path: the path of a rapid that moves a rotary axis together with any other axis (2.3).
//     kUnset            such a rapid is "cannot verify" (a rapid of one axis has one path)
//     kSynchronized     straight line in joint space
//     kIndependentAxes  every axis at its own rapid rate, all starting together (the dog-leg);
//                       needs a rapid rate on every moving joint, else "cannot verify"
//     A rapid of linear axes only keeps the 3-axis rule whatever this says: both the straight
//     and the dog-leg path are swept.
// Aliases (the same types, so code that names them through this package needs no change):
using RotaryWrap = sim::RotaryWrap;
using RotaryInterpolation = sim::RotaryInterpolation;
using RapidPath = sim::RapidPath;
using RotaryAxisBehaviour = sim::RotaryAxisOptions;

struct SimOptions {
  double nearMissClearance = 2.0;        // mm
  double maxChordDeviation = 0.01;       // mm, arcs
  double stockResolution = 0.25;         // mm, height-map cell
  double stockContactTolerance = 0.01;   // mm, see "Stock contacts"
  double stockRefreshVolume = 2000.0;    // mm^3 removed before the stock mesh is re-exported
  int stockCommitMotions = 1000;         // motions cut into the height map per batch
  int maxStockSnapshots = 16;            // unused: replaced snapshots are released at once
  ToolChangeXY toolChangeXY = ToolChangeXY::kUnknown;
  std::optional<Vec3> initialPosition;   // machine X/Y/Z at program start, if known
  // Progress for the browser: called after each interpreted motion (and once more at the end)
  // with the number of motions handled and the total, in execution order, from the calling
  // thread. It only observes: what it does never changes the result.
  std::function<void(std::size_t done, std::size_t total)> progress;
  // Streaming for long programs: when set, every swept path (see "Result data") is handed to
  // the sink, in execution order, as soon as it is final, instead of being kept in
  // MachineSimResult::sweptPaths (which then stays empty). Nothing else changes.
  std::function<void(SweptPath&&)> sweptPathSink;
  // Debug: run the reference path, without any of the fast paths described under
  // "Performance" (exact, slower). The result is identical either way; tests compare the two.
  bool referencePath = false;
  SimStats* stats = nullptr;             // filled in when set (not part of the result)
  // Rotary axes (rotary_motion.h, card V11). Control behaviour, fail-closed defaults:
  std::map<std::string, RotaryAxisBehaviour> rotaryAxes;   // by address; a missing axis is all unset
  RapidPath rapidPath = RapidPath::kUnset;
  // Rotary sweep (RFC 0010 2.2): the largest pair displacement bound per sampling step (the
  // step used is min(this, nearMissClearance) when nearMissClearance > 0), the halving floor,
  // and the most CollisionWorld queries one motion may take ("cannot verify" beyond).
  double rotaryStepBound = 0.5;          // mm (delta_max)
  double rotaryStepFloor = 1e-3;         // mm
  long long rotaryMaxSamples = 2000000;
  // Rotary machines (see "Rotary axes"): the rotary joint values (rad, by address) at which the
  // job's work offsets were measured (RFC 0010 section 4, job work_offset_pose; V14 will read
  // it from the job file). A rotary address missing here is "unset": every run is "cannot
  // verify". Ignored on 3-axis machines.
  std::map<std::string, double> workOffsetPose;
  // Rotary joint values (rad, by address) at program start, if known (as initialPosition for
  // X/Y/Z). A missing address is unknown until the program's first absolute word for it.
  std::map<std::string, double> initialRotary;
};

enum class RunStatus { kVerified, kIssuesFound, kCannotVerify };

enum class Severity { kError, kWarning, kCannotVerify };

enum class IssueKind {
  kCannotVerify,
  kAxisOverTravel,
  kFeedOverLimit,
  kSpindleOffFeed,
  kRapidIntoStock,
  kShankContact,
  kHolderContact,
  kSpindleContact,
  kFixtureContact,
  kMachineContact,
  kNearMiss,
  kHeightMapRapidIntoStock,   // V2 second check
  kHeightMapHolderContact,    // V2 second check (conservative holder cylinder)
  kHeightMapShankContact,     // V2 second check
  kToolLengthMismatch,        // G43 H: H - S differs from the spindle tool's gauge length
  kToolChangerContact,        // M06: a table-side body within the tool changer envelope (see "Tool changer")
  kReferenceToolInSpindle,    // the spindle turns with the job's reference tool (tool_length_reference
                              // kind reference_tool: a probe or indicator) in it
  kDexelRapidIntoStock,       // rotary machines: the dexel stock's own check (rotary_replay.h)
  kDexelHolderContact,        // rotary machines: the dexel stock's own check
  kDexelShankContact,         // rotary machines: the dexel stock's own check
};

enum class BodyRole { kFlutes, kShank, kHolder, kSpindleBody, kMachineBody, kFixture, kStock };

struct AxisPosition {
  std::string address;
  double value = 0.0;          // mm; NaN if unknown
};

struct Issue {
  IssueKind kind = IssueKind::kCannotVerify;
  Severity severity = Severity::kCannotVerify;
  std::string program;
  int line = 0;
  long long motionIndex = -1;  // index into the interpreted motions; -1 for setup issues
  std::vector<std::string> bodies;  // contacts: moving body first
  std::vector<BodyRole> roles;
  double distance = 0.0;       // contacts and near misses, mm
  std::vector<AxisPosition> axes;   // machine axis positions at the event
  std::string axis;            // over-travel / feed: address
  double value = 0.0, limit = 0.0;
  int tool = 0;
  std::string workOffset;      // e.g. "G54"
  Vec3 workOffsetValue;        // as G10 left it (NaN axis: not known)
  Vec3 localShift;             // G52 at start + G52 / G92 shift in force
  // Contacts and near misses (see "Result data"): closest point on the body hit, and on the
  // moving body, in the machine frame and the motion's work coordinates.
  bool hasContactPoint = false;
  Vec3 contactMachine, contactWork;
  Vec3 movingPointMachine, movingPointWork;
  int lengthOffset = -1;       // H register in use (-1: G49 / none)
  double lengthOffsetValue = 0.0;
  std::string stockSnapshot;   // stock state that decided a stock contact
  std::string message;
};

struct StockSnapshotInfo {
  int index = 0;               // 0 = initial box
  long long throughMotion = -1;  // last motion cut into it (-1: none)
  std::string reason;          // "initial", "tool change", "volume", "confirm"
  double volume = 0.0;         // material, mm^3
};

// What a swept path is (see "Result data").
enum class PathKind { kFeed, kArc, kRapid, kHome, kMachineCoordinates, kToolChangeMove };

struct SweptPath {
  long long motionIndex = -1;  // interpreted motion; a tool-change move: the next motion's index
  PathKind kind = PathKind::kRapid;
  std::string program;
  int line = 0;
  int tool = 0;                // tool in the spindle during the move
  std::vector<Vec3> joints;    // machine X/Y/Z at segment boundaries (NaN: unknown axis)
  std::vector<std::vector<Vec3>> alternates;  // other polylines swept for the same motion
  bool fromUnknown = false;    // accepted by vertical separation, not swept against bodies
  // Rotary machines only (empty on 3-axis machines): the rotary joint values (rad, by address)
  // at each entry of `joints`.
  std::vector<std::map<std::string, double>> rotary;
};

struct MachineSimResult {
  RunStatus status = RunStatus::kCannotVerify;
  std::vector<Issue> issues;
  std::vector<std::string> assumptions;   // what the result depends on, for the machinist
  std::size_t interpretedMotions = 0;
  std::size_t simulatedMotions = 0;
  std::size_t toolChangeMoves = 0;        // M06 retracts simulated (not interpreted motions)
  std::vector<StockSnapshotInfo> stockSnapshots;   // meshes exported, in order
  std::vector<SweptPath> sweptPaths;      // execution order
  std::vector<std::string> interpreterWarnings;    // InterpResult::warnings
  std::vector<InterpEvent> events;        // InterpResult::events
  std::vector<OffsetChange> offsetChanges;          // InterpResult::offsetChanges
  // Rotary machines only: contentHash of the dexel stock at the end of the run (the
  // determinism gate compares it across builds); 0 on 3-axis machines or when stock tracking
  // stopped.
  std::uint64_t stockHash = 0;
};

// Inputs of one run. `assemblies` from setup::buildSimulationInputs(); `mainText` and
// interpOptions->subprograms are the texts the program was interpreted from (named
// InterpOptions::mainProgramName and "O<n>" in Motion::program); V4 reads single lines of them.
struct MachineSimInput {
  const setup::Setup* setup = nullptr;
  const std::map<int, ToolAssembly>* assemblies = nullptr;
  const InterpResult* interp = nullptr;
  const InterpOptions* interpOptions = nullptr;   // the options the program was interpreted with
  std::string_view mainText;
};

Result<MachineSimResult> simulateOnMachine(const MachineSimInput& input, const CollisionWorldFactory& factory,
                                           const SimOptions& options = {});

// Whole pipeline for one program: prerunCheck (V7), buildSimulationInputs, interpret (V1/V6),
// simulateOnMachine. Setup problems and interpreter errors become issues (interpreter errors:
// kCannotVerify with the interpreter's line), so the result is always a report.
Result<MachineSimResult> runProgramOnMachine(const setup::Setup& setup, std::string_view mainText,
                                             const std::string& mainName,
                                             const std::map<int, std::string>& subprogramTexts,
                                             const CollisionWorldFactory& factory, const SimOptions& options = {});

const char* issueKindName(IssueKind kind);   // e.g. "fixture_contact"
const char* severityName(Severity severity);
const char* runStatusName(RunStatus status);
const char* bodyRoleName(BodyRole role);
const char* pathKindName(PathKind kind);   // e.g. "tool_change_move"

}  // namespace cam::sim::machine
