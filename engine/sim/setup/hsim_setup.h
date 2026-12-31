// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V7: shop setup for hsim (decision 0009). Two versioned JSON files, specified in
// docs/formats/hsim-setup.md:
//
//   machine file "hsim.machine/4"  the machine (MachineDefinition, RFC 0007), the controller
//                                  profile it runs (a reference to a controllers/*.controller.json
//                                  file, RFC 0011) and that profile's setting values, the rotary
//                                  axis behaviour (RFC 0010 section 4), timing for the cycle-time
//                                  estimate, shop rules, and placeholder markers
//   job file     "hsim.job/4"      work offsets, H and D tables, how H was measured (tool
//                                  length reference), the G52 shift left on the control,
//                                  tools (cam.tools/1 entries), stock, do-not-cut fixtures, the
//                                  rotary pose the work offsets were measured at, and placeholder
//                                  markers for one job
//
// Versions. Readers accept 3 and 4; writers write 4.
//   - A version 3 machine file means the Haas classic controller profile
//     (controllers/haas_classic.controller.json): its "controller_profile" values are that
//     profile's settings (v3_dialect.h). A version 3 file whose "controller" is not "haas", or that
//     has rotary joints, still reads; the pre-run check makes its runs "cannot verify".
//   - A version 4 machine file names its profile ("controller_profile": {"path", "id"}) and gives
//     the values of the settings the profile declares ("controller_settings"). The reader checks
//     their JSON form only; which keys and values are allowed comes from the profile, so they are
//     checked when the dialect is compiled (machineDialect(), v3_dialect.h), and an error there is
//     "cannot verify" before the run.
//   - Version 3 and 4 job files differ only in what they may say: /4 job files may give
//     work_offset_pose_deg, and their work offset names and H / D register numbers are not fixed in
//     the reader but checked against the machine's controller profile before the run.
//
// Contract
//   - Readers are strict (fail closed): unknown keys, missing required fields, duplicate keys,
//     wrong types, non-finite or out-of-range values are errors naming the field, as
//     "machine: links[2].joint.min: must not exceed max". No silent defaults for anything that
//     decides where the tool or the machine goes.
//   - Readers do no I/O. STL bodies are referenced by path; the caller loads them and calls
//     attachBodyMesh(). The controller profile of a /4 machine file is referenced by path; the
//     caller loads it and calls attachControllerProfile(). Subprogram texts are passed by the
//     caller to buildSimulationInputs().
//   - Writers are deterministic. parse(write(x)) gives x back exactly, except angles written in
//     degrees (rotary joint limits and rates, max arc sweep, tool tip angles, work offset pose),
//     which come back within 1e-12 relative, and a version 3 machine file in memory, which is
//     written as its version 4 form (toVersion4()).
//   - Units: mm, mm/min in memory; angles are degrees in the files ("_deg" keys) and radians in
//     memory. Machine files are mm. Job files may say "units": "inch" so values can be copied
//     straight off an inch control's screens: the reader multiplies every length by 25.4 once,
//     at load. Writers always write mm.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/controller/controller_profile.h"
#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/types/box.h"
#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::sim::setup {

inline constexpr const char* kMachineSchema = "hsim.machine/4";   // written
inline constexpr const char* kJobSchema = "hsim.job/4";           // written
inline constexpr const char* kMachineSchemaV3 = "hsim.machine/3";  // still read
inline constexpr const char* kJobSchemaV3 = "hsim.job/3";          // still read
// The profile a version 3 machine file means (RFC 0011 section 1), by id and by file name.
inline constexpr const char* kHaasClassicProfileId = "haas-classic-mill-9x";
inline constexpr const char* kHaasClassicProfileFile = "haas_classic.controller.json";
// mm per inch: inch job files are converted with exactly this factor.
inline constexpr double kMmPerInch = 25.4;

// Highest H / D register number a version 3 job file accepts (classic Haas control: 200 tool
// offsets). Version 4 job files accept 1..kMaxOffsetRegisterV4; the machine's controller profile
// gives the real range, checked before the run.
inline constexpr int kMaxOffsetRegister = 200;
inline constexpr int kMaxOffsetRegisterV4 = 9999;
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
// Version 3 controller_profile values (Haas settings). The interpreter does not read these: it
// reads the dialect's settings (v3_dialect.h maps a /3 file onto them; a /4 file gives them by
// name in controller_settings).
// D-register measure (Haas Setting 40).
enum class DOffsetMeasure { kUnset, kRadius, kDiameter };
// Comp start-up / cancel type (Haas Setting 43): sim::CompStartup (the comp geometry uses it).
using CompStartup = ::cam::sim::CompStartup;
// Haas Setting 27: direction G76/G77 shift the boring bar away from the wall.
enum class BoringShift { kUnset, kXPlus, kXMinus, kYPlus, kYMinus };
// Haas Setting 33: coordinate system style, which decides what G52 and G92 do (only HAAS is
// modelled; /4 name "persistent_through_reset").
enum class CoordinateSystemStyle { kUnset, kHaas, kFanuc, kYasnac };
// G12/G13 tool path (circular_pocket_path; the only known value is an assumption, see
// gcode_interpreter.cc doPocket).
enum class CircularPocketPath { kUnset, kAssumedSemicircleLeadIn };
// G72 (bolt holes along a line): where the first hole is.
enum class BoltLineFirstHole { kUnset, kAtStartPoint, kOneSpacingFromStart };
// Cutter compensation style (Haas Setting 58). The interpreter models only Fanuc-style comp.
enum class CompStyle { kUnset, kFanuc, kYasnac };

// How the control reads a dwell P without a decimal point (G04 P, G82 P).
enum class DwellPWithoutDecimal { kUnset, kMilliseconds, kSeconds };

// Haas Setting 49 (SKIP SAME TOOL CHANGE). kOn: an M06 that asks for the tool already in the
// spindle does nothing. kOff: it runs a full tool change. kUnset (the in-memory default): the
// machine model cannot know whether Z moved, so it treats Z as unknown afterwards (fail closed).
enum class OnOffSetting { kUnset, kOff, kOn };

// A yes/no fact about the control that the shop has to look up (e.g. from the software
// version). kUnset: the interpreter refuses the code that depends on it.
enum class YesNoSetting { kUnset, kNo, kYes };

// Where X and Y go at M06 (machine file "tool_change_xy"). Z always goes to
// tool_change_position.z. kUnset: not confirmed; the machine model treats X/Y as unknown after
// M06 (fail closed). kStay: only Z moves. kToolChangePosition: X and Y go to tool_change_position.
enum class ToolChangeXYSetting { kUnset, kStay, kToolChangePosition };

// Controller settings the program text does not show (Haas settings pages): the version 3
// machine file's "controller_profile" object. Every field is required in a /3 file; "unset" values
// make the interpreter refuse the code that needs them.
//
// For a version 4 file the reader derives these fields from "controller_settings" by setting name
// (applyClassicSettingsView() below). Since RFC 0011 card C6 the machine model, the pre-run scanner
// and the cycle-time model read what codes mean and the settings codes act on through the dialect
// (v3_dialect.h codeParam); the view remains for the block delete switch (the "either" runs,
// withBlockDelete), the web API's setup panel (control units) and the v3 writer. A setting the /4
// file does not have leaves its field unset, block_delete false (a '/' line is scanned as if it
// runs; the interpreter refuses it without a switch position), power_up_units mm.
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
  // Machine file "block_delete": "either": the operator runs the switch on or off, so a program is
  // checked in both positions (blockDelete is then not a setting). Such a profile is not a run:
  // buildSimulationInputs refuses it until withBlockDelete() has chosen a position (fail closed:
  // a caller that does not know about "either" cannot check one position only).
  bool blockDeleteEither = false;
  int maxSubprogramNesting = 0;              // 1..20
  int compMaxNonPlaneBlocks = 0;             // 0..10
  DwellPWithoutDecimal dwellPWithoutDecimal = DwellPWithoutDecimal::kUnset;
  OnOffSetting skipSameToolChange = OnOffSetting::kUnset;  // Setting 49
  // Setting 27: direction G76/G77 shift the boring bar; the dialect setting g76_g77_shift (v3_dialect.h).
  BoringShift g76G77Shift = BoringShift::kUnset;
  // Setting 33: coordinate system style (what G52 and G92 do); the dialect setting coordinate_system (v3_dialect.h).
  CoordinateSystemStyle coordinateSystem = CoordinateSystemStyle::kUnset;
  // G154 P1-P99 selects a work offset (Haas software 12.02 and later); before that it is a
  // five-axis tapping cycle. The dialect setting g154_selects_work_offset (v3_dialect.h).
  YesNoSetting g154SelectsWorkOffset = YesNoSetting::kUnset;
  // Optional Stop switch as the shop runs (M01); the dialect setting optional_stop (v3_dialect.h). Recorded only.
  OnOffSetting optionalStop = OnOffSetting::kUnset;
  // Version 3, later keys (machine behaviour the program text does not show; all fail closed).
  // G28 cancels tool length compensation (G43) or keeps it; the dialect setting g28_cancels_length_offset (v3_dialect.h), and
  // the machine model (V4) follows the same rule.
  YesNoSetting g28CancelsLengthOffset = YesNoSetting::kUnset;
  // X/Y at M06; the machine model's tool-change move (V4 SimOptions::toolChangeXY when unset).
  ToolChangeXYSetting toolChangeXY = ToolChangeXYSetting::kUnset;
  // G12/G13 tool path (the lead-in is not documented); the dialect setting circular_pocket_path (v3_dialect.h).
  CircularPocketPath circularPocketPath = CircularPocketPath::kUnset;
  // G53 Z with G43 active ignores the tool length offset for that move (machine file key
  // "g53_ignores_length_offset", optional when reading: absent means "unset"; always written). Only kYes is modelled
  // (the dialect setting g53_ignores_length_offset); kNo and kUnset keep G53 Z with G43 refused.
  YesNoSetting g53IgnoresLengthOffset = YesNoSetting::kUnset;
  // G72 (bolt holes along a line): where the first hole is (machine file key "g72_first_hole",
  // optional when reading: absent means "unset"; always written). The dialect setting g72_first_hole (v3_dialect.h);
  // kUnset keeps G72 refused ("cannot verify").
  BoltLineFirstHole g72FirstHole = BoltLineFirstHole::kUnset;
};

// Machine timing for the cycle-time estimate (engine/sim/cycle_time CycleTimeModel). Never used
// by the safety checks. 0 means "not given" (the cycle-time model then uses its stub).
struct MachineTiming {
  Vec3 axisAcceleration;                     // mm/s^2 per axis X, Y, Z, >= 0
  double toolChangeSeconds = 0.0;            // M06, tool to tool, >= 0
  double spindleStartSeconds = 0.0;          // M03/M04 from stop to speed, >= 0
  double spindleStopSeconds = 0.0;           // M05 to stop, >= 0
};

// Shop rules: how the shop's programs are written (checked before and during a run).
struct ShopRules {
  bool hMustMatchT = false;                  // G43 H must equal the tool in the spindle
  bool dMustMatchT = false;                  // G41/G42 D must equal the tool in the spindle
  // Positioning feed (machine file "shop_rules.positioning_feed", mm/min, optional when
  // reading: absent or "unset" = nullopt; always written). The shop's CAM post writes rapids
  // that move more than one axis as G1 at a fixed high feed. A G1/G2/G3 move (not from a
  // canned cycle) at or above this feed is a positioning move, not a cut: the machine model
  // (V4) reports its flutes entering stock as a rapid into stock (machine_sim.h). nullopt: every
  // feed move is a cut (flutes in stock are not reported).
  std::optional<double> positioningFeed;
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

// The tool changer (machine file key "tool_changer", optional; absent = not modelled, as before).
// Only the umbrella (carousel) type: a disc of pockets fixed to the column (the machine's root
// link) that slides in over the spindle at M06 and turns to the pocket. The tools in the pockets
// hang down from it. All lengths in mm, in the machine frame at home, relative to the spindle
// gauge point at the tool-change position (machine X/Y as the head stands, Z =
// tool_change_position.z). The machine model (V4) checks at every M06 that nothing on the table
// side comes near the carousel, its slide path, or the tools hanging in it (machine_sim.h, "Tool
// changer"). A value listed in the machine file's placeholders is never used: the check falls
// back to a bound that needs no geometry.
enum class ToolChangerType { kUmbrella };

struct ToolChangerSpec {
  ToolChangerType type = ToolChangerType::kUmbrella;
  int pockets = 0;                           // must equal MachineDefinition::toolCapacity
  Vec2 centerIn;                             // carousel centre when slid in over the spindle (X, Y from the spindle axis)
  Vec2 centerParked;                         // carousel centre when parked (X, Y from the spindle axis)
  double diameter = 0.0;                     // outer diameter of the carousel with its pockets (not the tools), > 0
  // Lowest point of the carousel (disc, pockets, tool clips; not the tools) relative to the
  // spindle gauge line at the tool-change position: negative = below it.
  double undersideZ = 0.0;
};

// Version 4 "controller_profile": the profile file the machine runs. `path` is relative to the
// machine file; `id` must equal the loaded profile's id.
struct ControllerProfileRef {
  std::string path;
  std::string id;
};

struct MachineFile {
  // The file version read (3 or 4). A MachineFile built in code is version 3 unless it says
  // otherwise: its `profile` holds the settings of the Haas classic profile.
  int version = 3;
  std::string id;                            // referenced by job files
  std::string description;
  // Kinematics, limits, and bodies. x/y/z equal the joints addressed X/Y/Z. Box and cylinder
  // bodies carry their tessellated mesh (identity placement); STL bodies carry an empty mesh
  // and their placement until attachBodyMesh().
  MachineDefinition machine;
  // machine.controller (the /3 "controller" family) is not in a /4 file: the reader leaves the
  // default there and nothing reads it for /4 (the profile says what the control is).
  std::vector<BodySpec> bodies;              // same order as machine.bodies
  // Version 3: the file's controller_profile. Version 4: derived from controllerSettings (see
  // ControllerProfile above); writers and the dialect use controllerSettings.
  ControllerProfile profile;
  // Version 4 only. The setting values as written (true / false / a number / a string, or
  // "unset"); compiled against the profile by machineDialect() (v3_dialect.h).
  ControllerProfileRef controllerProfileRef;
  controller::SettingValues controllerSettings;
  // Version 4 only, set by attachControllerProfile(): the profile read from the file the caller
  // loaded, or why it did not load (reported by the pre-run check as "cannot verify").
  std::shared_ptr<const controller::ControllerProfile> loadedProfile;
  std::string profileLoadError;
  // RFC 0010 section 4 (version 4 only; a /3 file has none): per rotary joint address ("A", "B",
  // "C") how feed moves interpolate it and how absolute words move it, and the path of rapids that
  // move a rotary axis with another axis. Required in a /4 file exactly when a link has a rotary
  // joint (one entry per rotary address); every value may be "unset" (fail closed).
  std::map<std::string, RotaryAxisOptions> rotary;
  RapidPath rapidPath = RapidPath::kUnset;
  MachineTiming timing;
  ShopRules shopRules;
  std::vector<Placeholder> placeholders;
  // Optional "tool_changer" key (nullopt: absent; the writer then leaves it out). Requires
  // tool_change_position.
  std::optional<ToolChangerSpec> toolChanger;
};

// True when `field` (e.g. "tool_changer.diameter") or an enclosing object of it
// ("tool_changer") is listed in the machine file's placeholders: the value is not a measurement.
bool isPlaceholder(const MachineFile& file, std::string_view field);

// The file field of controller setting `name`: "controller_profile.<name>" in a version 3 file,
// "controller_settings.<name>" in a version 4 file (for isPlaceholder and messages).
std::string settingField(const MachineFile& file, std::string_view name);

Result<MachineFile> parseMachineFile(std::string_view json);
// Writes version 4. A version 3 file is written as toVersion4(file, kHaasClassicProfileFile) (the
// converter of card C5a passes the real relative path). A version 3 file whose controller is not
// "haas" means no profile hsim has: it is written naming the profile "unconverted-<family>"
// (path "unconverted-<family>.controller.json"), which no shipped profile is, so the written file
// stays "cannot verify" (controller_profile) until someone names its real profile.
std::string writeMachineFile(const MachineFile& file);

// The version 4 form of a version 3 file: the Haas classic profile at `profilePath` (relative to
// the machine file), its controller_profile values as controller_settings (coordinate_system
// "haas" becomes "persistent_through_reset", shop_rules.h_must_match_t becomes the setting
// h_must_match_t), "rotary" with every value unset for each rotary joint, and placeholder fields
// renamed to match ("controller" -> "controller_profile", "controller_profile.<key>" ->
// "controller_settings.<key>", "shop_rules.h_must_match_t" -> "controller_settings.h_must_match_t").
// A version 4 file comes back unchanged. The meaning is the same: v3Dialect(file) equals
// machineDialect() of the result once the Haas profile is attached (tested). kUnsupported for a
// version 3 file whose controller is not "haas" (RFC 0011 section 1: "hsim.machine/3 means the
// Haas classic dialect; this file says '<family>'; convert it to /4 with a controller profile").
Result<MachineFile> toVersion4(const MachineFile& file, const std::string& profilePath);

// Version 4: reads the controller profile text the caller loaded from controllerProfileRef.path,
// checks its id, and keeps it (loadedProfile). On failure keeps the reason (profileLoadError, for
// the pre-run check) and returns it. kUnsupported for a version 3 file (it is bound to the
// Haas classic profile).
Status attachControllerProfile(MachineFile& file, std::string_view profileText);

// The path of a file named `relative` (as written in a file) from the file at `fromFile`: joined to
// fromFile's directory, "." and ".." segments resolved ("fixtures/hsim/machines/a.json" +
// "../../../controllers/x.json" -> "controllers/x.json"). An absolute `relative` comes back as is;
// ".." above the start stays. For callers that load what a file names (controller profiles, STL
// bodies); no I/O.
std::string resolveRelativePath(std::string_view fromFile, std::string_view relative);

// Version 4: the ControllerProfile fields derived from controller settings (see ControllerProfile),
// and shop_rules.h_must_match_t from the setting h_must_match_t (false when absent or unset).
// The reader calls it; exposed for callers that change controllerSettings.
void applyClassicSettingsView(MachineFile& file);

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
  // /3: "G54".."G59", "G154 P1".."G154 P99". /4: any register name; the pre-run check holds it
  // against the controller profile's registers.work_offsets.
  std::string code;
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
// In every kind H = S + L, where L is the tool's real gauge length and S is offset() below.
//   kToolLength     H is the tool's gauge-line-to-tip length (S = 0).
//   kTableSetter    H is the machine Z reading with the tool tip on a tool setter mounted on the
//                   table: S = setterTopZ is the machine Z (spindle gauge-point frame) of the
//                   setter top. G54 Z is then measured from the setter top, so part zero sits at
//                   machine Z = G54.z + S.
//   kReferenceTool  A reference tool (the shop's Haimer 3D taster, its dial at zero-zero) has
//                   H = 0; every other tool is touched off on the table setter by a macro, so its
//                   H is its length minus the reference tool's: H = L - Lref, S = -Lref with
//                   Lref = referenceGaugeLength (gauge line to the Haimer ball, dial at zero-zero).
//                   G54 Z is the machine Z with the reference tool resting on the part surface at
//                   zero-zero, so part zero sits at machine Z = G54.z - Lref = G54.z + S. The
//                   setter's height cancels out and is not needed. referenceTool is the T number
//                   whose H register (H = T, Setting 15) must read 0.
enum class ToolLengthReferenceKind { kToolLength, kTableSetter, kReferenceTool };

struct ToolLengthReference {
  ToolLengthReferenceKind kind = ToolLengthReferenceKind::kToolLength;
  double setterTopZ = 0.0;                   // mm, S; kTableSetter only
  int referenceTool = 0;                     // T number; kReferenceTool only
  double referenceGaugeLength = 0.0;         // mm, Lref > 0; kReferenceTool only
  // S: the amount every H exceeds the real gauge length.
  double offset() const {
    switch (kind) {
      case ToolLengthReferenceKind::kTableSetter: return setterTopZ;
      case ToolLengthReferenceKind::kReferenceTool: return -referenceGaugeLength;
      case ToolLengthReferenceKind::kToolLength: break;
    }
    return 0.0;
  }
};

// A boring bar: a tool whose cutting edge is one insert on one side of the bar, not a solid of
// revolution (job key "boring_bars", optional; see docs/formats/hsim-setup.md). While the
// spindle turns, the insert sweeps the circle of radius insertReach and the machine model uses
// the tool's ordinary revolved flutes (cutter.diameter must be 2 x insertReach). With the
// spindle stopped at its oriented position (M19, the G76/G77 stop) the machine model uses the
// bar (a cylinder of barDiameter, tip to flute length) plus the insert as a box, pointing
// insertDirection. Lengths in mm, the direction in radians.
struct BoringBarSpec {
  int tool = 0;                              // T number; the tool must be in tool_library
  double barDiameter = 0.0;                  // round bar, concentric with the spindle, > 0, <= 2 x reach
  double insertReach = 0.0;                  // spindle axis to the cutting edge, > 0
  double insertWidth = 0.0;                  // insert size across the direction it points, > 0
  double insertHeight = 0.0;                 // insert size along the spindle axis, from the tip up, > 0
  // Direction from the spindle axis to the cutting edge with the spindle oriented, in the
  // program XY plane, from +X toward +Y (radians). It combines the control's orient position and
  // how the bar sits in its holder. nullopt ("unset" in the file): not known; a motion that needs
  // it is "cannot verify" (machine_sim.h).
  std::optional<double> insertDirection;
};

struct SubprogramRef {
  int number = 0;                            // O number called by M98 P
  std::string path;                          // file the caller loads, relative to the job file
};

struct JobFile {
  std::string description;
  std::string machineId;
  // Canonical order: G54..G59, then G154 P1..P99, then any other name (/4 files) by name.
  std::vector<WorkOffset> workOffsets;
  std::map<int, OffsetRegister> lengthOffsets;    // H register -> value
  std::map<int, OffsetRegister> diameterOffsets;  // D register -> value (Setting 40 measure)
  std::vector<Tool> tools;                   // sorted by T number; unique numbers
  // T numbers in the order of the file's tool_library.tools (set by the reader), which is the
  // order placeholder paths "tool_library.tools[i]" index. Empty (a JobFile built in code):
  // those paths index `tools`. writeJobFile writes the tools in its own order (by id) and
  // rewrites the paths to match.
  std::vector<int> toolFileNumbers;
  std::string setupWcs;                      // work offset the stock and fixtures are given in
  Box3 stock;                                // in setupWcs coordinates
  std::vector<FixtureSpec> fixtures;
  std::vector<SubprogramRef> subprograms;    // sorted by number
  ToolLengthReference toolLengthReference;
  // mm. For each H used with tool T, H.total() - S must equal T's gauge length within this.
  // 0 in memory (setups built in code) means exact agreement; the file requires > 0.
  double lengthCheckTolerance = 0.0;
  // G52 shift in force on the control when the program starts (mm, added to every work offset).
  // Under Setting 33 HAAS a G52 shift survives power-up, RESET and M30, so a program inherits
  // whatever the last one left. nullopt ("unset" in the file): not read off the control; every
  // run is "cannot verify" (machine_sim.h, fail closed).
  std::optional<Vec3> g52AtStart;
  std::vector<Placeholder> placeholders;     // paths into the job file
  // Optional "boring_bars" key: tools that are boring bars (sorted by T number, unique). Empty
  // when the file does not have the key; the writer then leaves it out.
  std::vector<BoringBarSpec> boringBars;
  // RFC 0010 section 4, version 4 only ("work_offset_pose_deg", optional): the rotary joint
  // positions (radians in memory, degrees in the file; by address "A" / "B" / "C") at which the
  // work offsets were measured. Empty: absent or "unset"; a rotary machine then cannot verify
  // (machine_sim.h). The writer leaves the key out when empty.
  std::map<std::string, double> workOffsetPose;
};

Result<JobFile> parseJobFile(std::string_view json);
std::string writeJobFile(const JobFile& file);

const WorkOffset* findWorkOffset(const JobFile& job, std::string_view code);
const Tool* findTool(const JobFile& job, int number);
const BoringBarSpec* findBoringBar(const JobFile& job, int number);

// --- Names used by the files -----------------------------------------------------------------

const char* fixtureKindName(FixtureKind kind);
const char* kinematicTypeName(KinematicType type);
const char* jointTypeName(JointType type);
const char* toolChangerTypeName(ToolChangerType type);   // "umbrella"
const char* controllerFamilyName(ControllerFamily family);  // machine file "controller": "haas", ...
const char* g72FirstHoleName(BoltLineFirstHole value);      // "unset", "at_start_point", ...
const char* rotaryInterpolationName(RotaryInterpolation v);  // "unset", "joint_linear"
const char* rotaryWrapName(RotaryWrap v);                   // "unset", "not_continuous", ...
const char* rapidPathName(RapidPath v);                     // "unset", "synchronized", ...

}  // namespace cam::sim::setup
