// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V7: shop setup for hsim (decision 0009). Two versioned JSON files, specified in
// docs/formats/hsim-setup.md:
//
//   machine file "hsim.machine/2"  the machine (MachineDefinition, RFC 0007), its controller
//                                  profile, shop rules, and placeholder markers
//   job file     "hsim.job/2"      work offsets, H and D tables, how H was measured (tool
//                                  length reference), tools (cam.tools/1 entries), stock,
//                                  do-not-cut fixtures, and placeholder markers for one job
//
// Contract
//   - Readers are strict (fail closed): unknown keys, missing required fields, duplicate keys,
//     wrong types, non-finite or out-of-range values are errors naming the field, as
//     "machine: links[2].joint.min: must not exceed max". No silent defaults for anything that
//     decides where the tool or the machine goes.
//   - Readers do no I/O. STL bodies are referenced by path; the caller loads them and calls
//     attachBodyMesh(). Subprogram texts are passed by the caller to buildSimulationInputs().
//   - Writers are deterministic. parse(write(x)) gives x back exactly, except angles written in
//     degrees (rotary joint limits and rates, max arc sweep, tool tip angles), which come back
//     within 1e-12 relative.
//   - Units: mm, mm/min in memory; angles are degrees in the files ("_deg" keys) and radians in
//     memory. Machine files are mm. Job files may say "units": "inch" so values can be copied
//     straight off an inch control's screens: the reader multiplies every length by 25.4 once,
//     at load. Writers always write mm.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/types/box.h"
#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::sim::setup {

inline constexpr const char* kMachineSchema = "hsim.machine/2";
inline constexpr const char* kJobSchema = "hsim.job/2";
// mm per inch: inch job files are converted with exactly this factor.
inline constexpr double kMmPerInch = 25.4;

// Highest H / D register number accepted (classic Haas control: 200 tool offsets).
inline constexpr int kMaxOffsetRegister = 200;
// Highest T number accepted by the reader; the machine's tool capacity is checked before a run.
inline constexpr int kMaxToolNumber = 999;
// Cylinders are tessellated as prisms on a regular polygon with this many sides, circumscribed
// about the true circle (the mesh contains the cylinder: conservative for contact checks).
inline constexpr int kCylinderSides = 32;

// --- Shapes -------------------------------------------------------------------------------

enum class ShapeKind { kBox, kCylinder, kStl };

struct Shape {
  ShapeKind kind = ShapeKind::kBox;
  // kBox: axis-aligned, min < max on every axis.
  Box3 box;
  // kCylinder: base centre, unit axis from the base toward the other end, radius, length.
  Vec3 baseCenter;
  Vec3 axis{0, 0, 1};
  double radius = 0.0;
  double length = 0.0;
  // kStl (machine bodies only): path relative to the machine file; placement maps STL
  // coordinates into the home machine frame. Loaded by the caller.
  std::string stlPath;
  Frame placement;
};

// Closed, outward-oriented mesh of a box or cylinder in the shape's own coordinates.
// kInvalidArgument for kStl (the caller loads those).
Result<Mesh> tessellate(const Shape& shape);

// --- Machine file ---------------------------------------------------------------------------

enum class Units { kMm, kInch };
// Cutter compensation style (Haas Setting 58). The interpreter models only Fanuc-style comp.
enum class CompStyle { kUnset, kFanuc, kYasnac };

// How the control reads a dwell P without a decimal point (G04 P, G82 P).
enum class DwellPWithoutDecimal { kUnset, kMilliseconds, kSeconds };

// Haas Setting 49 (SKIP SAME TOOL CHANGE). kOn: an M06 that asks for the tool already in the
// spindle does nothing. kOff: it runs a full tool change. kUnset (the in-memory default): the
// machine model cannot know whether Z moved, so it treats Z as unknown afterwards (fail closed).
enum class OnOffSetting { kUnset, kOff, kOn };

// Controller settings the program text does not show (Haas settings pages). Every field is
// required in the file; "unset" values make the interpreter refuse the code that needs them.
struct ControllerProfile {
  std::string control;                       // free text: control generation, software version
  Units powerUpUnits = Units::kMm;           // Setting 9 (dimensioning) at power-up
  DOffsetMeasure dOffsetMeasure = DOffsetMeasure::kUnset;  // Setting 40
  CompStartup compStartup = CompStartup::kUnset;          // Setting 43 (type A / B)
  CompStyle compStyle = CompStyle::kUnset;                // Setting 58
  double g73Retract = 0.0;                   // mm, > 0
  double g83Clearance = 0.0;                 // mm, > 0
  double g83RetractAboveR = 0.0;             // mm, >= 0 (Setting 52)
  double arcRadiusTolerance = 0.0;           // mm, > 0
  bool blockDelete = true;                   // block delete switch as set for the run
  int maxSubprogramNesting = 0;              // 1..20
  int compMaxNonPlaneBlocks = 0;             // 0..10
  DwellPWithoutDecimal dwellPWithoutDecimal = DwellPWithoutDecimal::kUnset;
  OnOffSetting skipSameToolChange = OnOffSetting::kUnset;  // Setting 49
};

// Shop rules checked before a run.
struct ShopRules {
  bool hMustMatchT = false;                  // G43 H must equal the tool in the spindle
  bool dMustMatchT = false;                  // G41/G42 D must equal the tool in the spindle
};

// A value in the file that is not a measurement yet. Any placeholder (machine or job file)
// makes a run "cannot verify" (see prerunCheck).
struct Placeholder {
  std::string field;                         // path in the file, e.g. "links[1].joint.min"
  std::string note;
};

struct BodySpec {
  std::string name;
  std::string link;
  Shape shape;                               // in the home machine frame (kStl: via placement)
};

struct MachineFile {
  std::string id;                            // referenced by job files
  std::string description;
  // Kinematics, limits, and bodies. x/y/z equal the joints addressed X/Y/Z. Box and cylinder
  // bodies carry their tessellated mesh (identity placement); STL bodies carry an empty mesh
  // and their placement until attachBodyMesh().
  MachineDefinition machine;
  std::vector<BodySpec> bodies;              // same order as machine.bodies
  ControllerProfile profile;
  ShopRules shopRules;
  std::vector<Placeholder> placeholders;
};

Result<MachineFile> parseMachineFile(std::string_view json);
std::string writeMachineFile(const MachineFile& file);

// Fills the mesh of STL body `name`. kNotFound if there is no such STL body; kInvalidArgument
// if the mesh is empty or not structurally valid.
Status attachBodyMesh(MachineFile& file, const std::string& name, Mesh mesh);

// --- Job file -------------------------------------------------------------------------------

struct OffsetRegister {
  double geometry = 0.0;                     // mm
  double wear = 0.0;                         // mm, added by the control
  double total() const { return geometry + wear; }
};

struct WorkOffset {
  std::string code;                          // "G54".."G59", "G154 P1".."G154 P99"
  Vec3 value;                                // machine coordinates, mm
};

enum class FixtureKind { kViseJaw, kViseBody, kParallel, kClamp, kPlate, kTable };

// Workholding in the job's setup work offset coordinates. Always do-not-cut: any contact is a
// fixture contact. Shapes are kBox or kCylinder.
struct FixtureSpec {
  std::string name;
  FixtureKind kind = FixtureKind::kViseJaw;
  Shape shape;
};

// How the shop measured the H values (decides where part zero is; see machine_sim.h).
//   kToolLength   H is the tool's gauge-line-to-tip length (S = 0).
//   kTableSetter  H is the machine Z reading with the tool tip on a tool setter mounted on the
//                 table: H = S + L, where S = setterTopZ is the machine Z (spindle gauge-point
//                 frame) of the setter top, and L the tool's real gauge length. G54 Z is then
//                 measured from the setter top, so part zero sits at machine Z = G54.z + S.
enum class ToolLengthReferenceKind { kToolLength, kTableSetter };

struct ToolLengthReference {
  ToolLengthReferenceKind kind = ToolLengthReferenceKind::kToolLength;
  double setterTopZ = 0.0;                   // mm, S; 0 for kToolLength
  // S: the amount every H exceeds the real gauge length.
  double offset() const { return kind == ToolLengthReferenceKind::kTableSetter ? setterTopZ : 0.0; }
};

struct SubprogramRef {
  int number = 0;                            // O number called by M98 P
  std::string path;                          // file the caller loads, relative to the job file
};

struct JobFile {
  std::string description;
  std::string machineId;
  std::vector<WorkOffset> workOffsets;       // canonical order: G54..G59, then G154 P1..P99
  std::map<int, OffsetRegister> lengthOffsets;    // H register -> value
  std::map<int, OffsetRegister> diameterOffsets;  // D register -> value (Setting 40 measure)
  std::vector<Tool> tools;                   // sorted by T number; unique numbers
  std::string setupWcs;                      // work offset the stock and fixtures are given in
  Box3 stock;                                // in setupWcs coordinates
  std::vector<FixtureSpec> fixtures;
  std::vector<SubprogramRef> subprograms;    // sorted by number
  ToolLengthReference toolLengthReference;
  // mm. For each H used with tool T, H.total() - S must equal T's gauge length within this.
  // 0 in memory (setups built in code) means exact agreement; the file requires > 0.
  double lengthCheckTolerance = 0.0;
  std::vector<Placeholder> placeholders;     // paths into the job file
};

Result<JobFile> parseJobFile(std::string_view json);
std::string writeJobFile(const JobFile& file);

const WorkOffset* findWorkOffset(const JobFile& job, std::string_view code);
const Tool* findTool(const JobFile& job, int number);

// --- Names used by the files -----------------------------------------------------------------

const char* fixtureKindName(FixtureKind kind);
const char* kinematicTypeName(KinematicType type);
const char* jointTypeName(JointType type);

}  // namespace cam::sim::setup
