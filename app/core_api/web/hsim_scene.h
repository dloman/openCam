// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API version 3, display data for the browser viewer (task A4): the machine timeline
// (joint values X/Y/Z over time), motion timestamps, tool changes, and the meshes the viewer
// draws (machine bodies per link, fixtures, tool assemblies, stock snapshots), packed into one
// binary blob of named typed arrays (BlobWriter) next to the small JSON header.
//
// DISPLAY ONLY. Nothing here decides "verified": the verdict and every issue come from the V4
// machine simulation (engine/sim/machine/machine_sim.h). The machine timeline below replays the
// same rules as machine_sim (axis = program value + work offset, + H on Z under G43; axes a block
// does not name stay; G28 through the intermediate point to joint 0; M06 retracts Z to the
// tool-change position) but where machine_sim says a position is UNKNOWN, the display holds the
// last shown value (program start: machine home, all joints 0). Needed engine change (V4): expose
// machine_sim's own joint path per motion so the display can use it instead of this replay.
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
// next motion (or the gap between the two motions when V8 counts no change there, Setting 49).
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
  // Progress of the stock display, fraction in [0, 1] (UI only; may be null).
  void (*progress)(double fraction) = nullptr;
};

// Where to show an issue: playback time (seconds) and a 3D point (workpiece-link home frame).
struct IssuePlace {
  std::optional<double> time;
  std::optional<Vec3> point;        // tool tip at the event (the contact is on the named bodies)
  std::optional<Vec3> pointWcs;     // the same point in setup work coordinates
};

// Keeps a pointer to the SceneInput (and what it points to): build() and every later call need
// them alive.
class Scene {
 public:
  // Never fails: what cannot be shown is left out and explained in notes().
  static Scene build(const SceneInput& in);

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
  void applyEstimate();
  void buildStock();
  bool v8Timing_ = false;           // times are the V8 estimate's
  std::optional<sim::machine::KinematicModel> kin_;
};

}  // namespace cam::hsim
