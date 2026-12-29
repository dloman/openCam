// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API version 3, display data for the browser viewer (task A4): the machine timeline
// (joint values X/Y/Z over time), motion timestamps, tool changes, and the meshes the viewer
// draws (machine bodies per link, fixtures, tool assemblies, stock snapshots), packed into one
// binary blob of named typed arrays (BlobWriter) next to the small JSON header.
//
// DISPLAY ONLY. Nothing here decides "verified": the verdict and every issue come from the V4
// machine simulation (engine/sim/machine/machine_sim.h). The machine timeline is V4's own result:
// MachineSimResult::sweptPaths (joint values at every segment boundary of the path V4 swept, in
// execution order: motions, G28 via point and home, G53, arc chords, M06 moves). Nothing here
// re-derives machine positions. Where V4 reports an axis as UNKNOWN (NaN), the display holds the
// last shown value (program start: machine home, all joints 0). Motions V4 did not simulate
// ("cannot verify") have no path: the machine holds its position and a display note says so.
// Without a V4 result (it failed, or the interpreter stopped) the machine is not moved.
//   - Tool changes: InterpEvent kToolChange from MachineSimResult::events; the M06 move V4 swept
//     (its tool-change-move path before that motion), then a swap segment.
//   - Ghost paths ("machinePath/*"): the alternates V4 swept for the same move (dog-leg of each
//     rapid leg, Z-first for G28 without axis words) and the main path of moves the program
//     backplot does not show (G28, G53, M06 moves), as tool-tip polylines in the workpiece-link
//     home frame, drawn faintly.
//   - Issue places: at V4's contact point (Issue::contactMachine, the closest point on the body
//     that was hit, moved from the machine frame at the contact pose into the workpiece-link home
//     frame) and the moving body's closest point (movingPointMachine); the tool tip for issues
//     without a contact point. The playback time is the nearest point of the motion's path to the
//     issue's machine axes.
//
// Frames (all meshes are in the HOME MACHINE FRAME of the link that carries them; the viewer
// translates each link by its joint chain):
//   - machine bodies: as in the machine file, on their link;
//   - fixtures, stock snapshots, the toolpath: on the workpiece link, placed at the setup's part
//     zero (partZero below, workpiece-link home coordinates of program zero of a work offset);
//   - tool parts (flutes, shank, holder): on the spindle link, hanging from the gauge point by the
//     tool's gauge length (the REAL tool, not the H value).
//
// Timing (V8). Motion start and duration ("motion/t0", "motion/t1") are the V8 cycle-time
// estimate's (SceneInput::cycle, hsim_cycle_time.h). The machine timeline is first laid out with
// DisplayPacing (feed moves at the programmed feed, rapids at each axis's rapid rate) and then
// mapped onto the V8 times: the segments of a motion share its V8 interval in proportion to their
// paced durations, and the M06 segments (Z move, swap) share the V8 tool-change event before the
// next motion (or the gap between the two motions when V8 counts no change there: a same-tool
// M06 with skip_same_tool_change on, which V4 does not move either). V8 times a same-tool M06
// from the same machine-file setting V4 follows (off or unset: a full tool change).
// Without a V8 estimate (it refused the program) DisplayPacing alone is used and the JSON
// "timing.model" says so.
//
// Determinism: output depends only on the inputs; no unordered containers, no clocks.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "app/core_api/web/hsim_cycle_time.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/mesh.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::hsim {

// ---- Binary blob: named typed arrays, each 8-byte aligned, little endian (wasm and every
// native target we build for). The JSON header lists {name, type, offset, length}; length counts
// elements, not bytes.
class BlobWriter {
 public:
  enum class Type { kU8, kI32, kU32, kF32, kF64 };
  void add(const std::string& name, Type type, const void* data, std::size_t count);
  void addF32(const std::string& name, const std::vector<float>& v) { add(name, Type::kF32, v.data(), v.size()); }
  void addF64(const std::string& name, const std::vector<double>& v) { add(name, Type::kF64, v.data(), v.size()); }
  void addI32(const std::string& name, const std::vector<std::int32_t>& v) { add(name, Type::kI32, v.data(), v.size()); }
  void addU32(const std::string& name, const std::vector<std::uint32_t>& v) { add(name, Type::kU32, v.data(), v.size()); }
  void addU8(const std::string& name, const std::vector<std::uint8_t>& v) { add(name, Type::kU8, v.data(), v.size()); }
  // Adds "<prefix>/positions" (f32, 3 per vertex, each vertex moved by `offset`) and
  // "<prefix>/indices" (u32).
  void addMesh(const std::string& prefix, const Mesh& mesh, Vec3 offset = {});
  // {"byteLength":N,"arrays":[...]}
  std::string json() const;
  const std::vector<std::uint8_t>& bytes() const { return bytes_; }
  void clear() { bytes_.clear(); entries_.clear(); }

 private:
  struct Entry {
    std::string name;
    Type type;
    std::size_t offset, count;
  };
  std::vector<std::uint8_t> bytes_;
  std::vector<Entry> entries_;
};

// ---- Display pacing: lays out the machine timeline before it is mapped onto the V8 times, and
// is the whole timing only when there is no V8 estimate. See the header comment.
struct DisplayPacing {
  double fallbackRapid = 15000.0;   // mm/min, an axis whose rapid rate the machine file omits
  double fallbackFeed = 1000.0;     // mm/min, a feed move with no feed (the interpreter rejects most)
  // Used only without a V8 estimate: V8's default (a stub, not the shop's measured time).
  double toolChangeSeconds = sim::cycle_time::kDefaultToolChangeSeconds;
};

// Kinds of machine timeline segments ("timeline/kind").
enum class SegmentKind : std::uint8_t {
  kRapid = 0,
  kFeed = 1,
  kArc = 2,          // one chord of an arc (feed)
  kHome = 3,         // G28 (rapid)
  kToolChangeMove = 4,  // M06: Z to the tool-change position (rapid, old tool)
  kToolSwap = 5,     // M06: the swap itself (no motion, new tool)
  kMachineCoordinates = 6,  // G53 (rapid, machine coordinates)
};

struct SceneInput {
  const sim::setup::Setup* setup = nullptr;
  const std::map<int, ToolAssembly>* assemblies = nullptr;   // may be null (no simulation inputs)
  const sim::InterpResult* interp = nullptr;                 // may be null (interpreter failed)
  const sim::InterpOptions* interpOptions = nullptr;
  std::string_view mainText;
  std::vector<std::string> programs;   // index list for "motion/program" ("" = main)
  DisplayPacing timing;
  const CycleTimeSetup* cycleSetup = nullptr;   // may be null (no interpreter result)
  const CycleTimeRun* cycle = nullptr;          // may be null or unavailable: display pacing only
  const sim::machine::MachineSimResult* sim = nullptr;   // V4's result; null: the machine is not moved
  // Progress of the stock display, fraction in [0, 1] (UI only; may be null).
  void (*progress)(double fraction) = nullptr;
};

// Where to show an issue: playback time (seconds) and a 3D point (workpiece-link home frame).
struct IssuePlace {
  std::optional<double> time;
  std::optional<Vec3> point;        // V4's contact point on the body hit (atContact), else the tool tip
  std::optional<Vec3> pointWcs;     // the same point in setup work coordinates
  std::optional<Vec3> movingPoint;  // the moving body's closest point (contacts only)
  bool atContact = false;           // point is V4's contact point
};

// Keeps a pointer to the SceneInput (and what it points to): build() and every later call need
// them alive.
class Scene {
 public:
  // Never fails: what cannot be shown is left out and explained in notes().
  static Scene build(const SceneInput& in);

  // Streaming (to keep long programs' swept paths out of memory): begin() before V4 runs, with
  // SceneInput::sim still null; addSweptPath() for every path V4 hands to
  // SimOptions::sweptPathSink, in the order it hands them; then set SceneInput::sim to V4's result
  // (left null when V4 failed: what was streamed is dropped, as build() without a result) and call
  // finish() once. Gives exactly what build() gives with the same paths kept in
  // MachineSimResult::sweptPaths (build() is begin + addSweptPath for each + finish).
  static Scene begin(const SceneInput& in);
  void addSweptPath(const sim::machine::SweptPath& path);
  void finish();

  IssuePlace place(const sim::machine::Issue& issue) const;
  // Appends the display arrays and meshes to `blob` and returns the JSON members (each
  // starting with ',') for the result header: machine, workOffsets, bodies, tools, toolChanges,
  // timing, stockSnapshots, displayNotes.
  std::string write(BlobWriter& blob) const;
  const std::vector<std::string>& notes() const { return notes_; }
  double totalSeconds() const { return total_; }

  struct Segment {
    double t0 = 0.0, t1 = 0.0;
    std::array<double, 3> from{}, to{};
    std::int32_t motion = -1;       // interpreted motion, -1 for M06 segments
    SegmentKind kind = SegmentKind::kRapid;
    std::int32_t tool = 0;          // tool in the spindle during the segment
    std::int32_t change = -1;       // M06 segments: index into the tool changes
  };
  struct ToolChange {
    double time = 0.0;
    std::int32_t nextMotion = 0;
    int tool = 0, previousTool = 0;
    std::string program;
    int line = 0;
  };
  struct StockSnapshot {
    long long throughMotion = -1;
    double time = 0.0;              // shown from this time on
    std::string reason;
    Mesh mesh;                      // workpiece-link home frame
  };

  const std::vector<Segment>& segments() const { return segments_; }
  const std::vector<double>& motionT0() const { return t0_; }
  const std::vector<double>& motionT1() const { return t1_; }

 private:
  const SceneInput* in_ = nullptr;
  bool kinematic_ = false;          // translation-only X/Y/Z machine: timeline available
  std::vector<std::string> notes_;
  std::vector<Segment> segments_;
  std::vector<std::int32_t> motionSegStart_;  // per motion, first segment (size n + 1)
  std::vector<std::int32_t> motionSegEnd_;    // per motion, one past its last segment
  std::vector<double> t0_, t1_;
  std::vector<ToolChange> toolChanges_;
  std::vector<StockSnapshot> stock_;
  struct Ghost {                    // see "Ghost paths"
    std::int32_t motion = -1;       // -1: M06 move
    std::int32_t change = -1;       // M06 move: index into the tool changes
    sim::machine::PathKind kind = sim::machine::PathKind::kRapid;
    bool alternate = false;         // an alternate path, not the main one
    int tool = 0;
    std::vector<Vec3> joints;
  };
  std::vector<Ghost> ghosts_;
  double stockResolution_ = 0.0;
  double total_ = 0.0;
  Vec3 setupOrigin_;
  std::map<std::string, Vec3> partZero_;   // work offset code -> part zero
  // Kinematics cache.
  std::vector<Link> links_;
  int spindle_ = -1, wp_ = -1;
  std::array<double, 3> rapid_{};
  // Machine-frame helpers (valid when kinematic_).
  Vec3 tipInWorkpiece(const std::array<double, 3>& q, double gaugeLength) const;
  Vec3 gaugeInWorkpiece(const std::array<double, 3>& q) const;
  Frame toolLocal(double gaugeLength) const;
  std::vector<Frame> poses(const std::array<double, 3>& q) const;
  double gaugeOf(int tool) const;
  void buildTimeline();
  // Machine timeline from V4's swept paths, one path at a time (hsim_scene.cc, stepTimeline).
  struct TimelineState {
    enum class Phase { kToolChanges, kSkip, kDraw, kDone };
    Phase phase = Phase::kToolChanges;
    std::size_t motion = 0;         // motion being laid out (n: after the last)
    bool drawn = false;             // the current motion got a path
    double t = 0.0;                 // paced time
    std::array<double, 3> q{};      // joint values last shown (machine home at the start)
    int tool = 0;
    std::vector<const sim::InterpEvent*> changes;   // M06 events, execution order
    std::size_t ci = 0;
    std::vector<std::int32_t> segEnd;
    std::size_t notSimulated = 0, fromUnknown = 0;
    bool outOfOrder = false;
  };
  TimelineState tl_;
  bool streaming_ = false;          // begin() done, the timeline takes V4's paths
  bool stepTimeline(const sim::machine::SweptPath* head);
  void followPath(const sim::machine::SweptPath& p, std::int32_t motion, double feed, std::int32_t change);
  void pushSegment(const std::array<double, 3>& to, SegmentKind k, std::int32_t motion, double feed,
                   std::int32_t change);
  double segmentSeconds(const std::array<double, 3>& from, const std::array<double, 3>& to, SegmentKind k,
                        double feed) const;
  void applyEstimate();
  void buildStock();
  bool v8Timing_ = false;           // times are the V8 estimate's
  std::optional<sim::machine::KinematicModel> kin_;
};

}  // namespace cam::hsim
