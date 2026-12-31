// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API implementation, version 3. Safety-critical: this file decides what the browser shows
// as "verified". Every rule below fails closed; read hsim_api.h for the contract.
//
// Pipeline:
//   1. read the V7 machine and job files (strict readers, engine/sim/setup)
//   2. match the loaded subprogram files to the job's list
//   3. V7 pre-run checks over the setup and the T/H/D/work offset words of every program text
//   4. V7 simulation inputs -> V1/V6 interpreter
//   5. V4 machine simulation (engine/sim/machine) with the FCL CollisionWorld: travel, feed,
//      contacts of tool / holder / shank / spindle / machine bodies / fixtures / stock, near
//      misses, V2 height-map second checks. Its verdict is the simulation verdict.
//   6. status: any input or pre-run problem -> "cannot verify"; otherwise the V4 verdict, and an
//      interpreter or input warning turns "verified" into "issues found". An interpreter NOTE (a
//      code the interpreter accepted on purpose without modelling it, such as G187 P1) is listed
//      with severity "info" and changes nothing: it can neither turn a result into "verified" nor
//      away from it.
//   7. V8 cycle-time estimate (hsim_cycle_time.h, estimate only) and display data (hsim_scene.h,
//      display only): machine timeline on the V8 times, meshes, stock snapshots. V4's swept paths
//      are streamed into the display as V4 makes them (SimOptions::sweptPathSink), not kept in its
//      result; the output is the same as building the display afterwards (test
//      StreamedSweptPathsGiveIdenticalOutput).
#include "app/core_api/web/hsim_api.h"
#include "app/core_api/web/hsim_api_testing.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "app/core_api/web/hsim_cycle_time.h"
#include "app/core_api/web/hsim_scene.h"
#include "app/core_api/web/json_write.h"
#include "app/core_api/web/shipped_profiles.h"
#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/setup/convert_v3.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/prerun_check.h"

namespace cam::hsim {
namespace {

namespace su = ::cam::sim::setup;
namespace sm = ::cam::sim::machine;

enum class Stage { kInput, kPrerun, kSimulation };

// One reported issue. Simulation issues keep the V4 issue (bodies, axes, offsets) and where the
// viewer shows it.
struct Issue {
  Stage stage = Stage::kSimulation;
  std::string kind;
  std::string severity = "cannot_verify";  // "error" | "cannot_verify" | "warning" | "info"
  std::string program;                     // "" = main program (or not tied to a program)
  int line = 0;
  std::string message;
  const sm::Issue* sim = nullptr;
  IssuePlace place;
  // Block delete "either" only: the switch position(s) the issue occurs in, "on" | "off" | "both"
  // (written as "blockDelete"; empty = not written).
  std::string blockDelete;
};

// Engine messages are "line 12: ..." (main program) or "O1000 line 12: ..." (subprogram).
struct Located {
  std::string program;
  int line = 0;
};
Located locate(const std::string& message) {
  std::string_view s(message);
  std::string program;
  if (s.rfind("line ", 0) != 0) {
    const std::size_t sp = s.find(' ');
    if (sp == std::string_view::npos || sp == 0 || s.substr(sp + 1).rfind("line ", 0) != 0) return {};
    program = std::string(s.substr(0, sp));
    s.remove_prefix(sp + 1);
  }
  s.remove_prefix(5);  // "line "
  int line = 0;
  auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), line);
  if (ec != std::errc() || p == s.data() + s.size() || *p != ':') return {};
  return {program, line};
}

std::string baseName(std::string_view path) {
  const std::size_t slash = path.find_last_of("/\\");
  return std::string(slash == std::string_view::npos ? path : path.substr(slash + 1));
}

// A version 4 machine file names its controller profile by path; the browser cannot read files
// next to it, so the profile is the shipped one of the same file name (shipped_profiles.h). When
// there is none, or it does not load, the reason stays in the machine file and the pre-run check
// reports "controller profile '<path>' did not load: ..." (cannot verify).
void attachShippedProfile(su::MachineFile& mf) {
  if (mf.version == 3) return;
  const std::string name = baseName(mf.controllerProfileRef.path);
  if (const ShippedProfile* p = findShippedProfile(name)) {
    (void)su::attachControllerProfile(mf, p->text);  // a failure is kept in mf.profileLoadError
    return;
  }
  std::string list;
  for (std::size_t i = 0; i < detail::kShippedProfileCount; ++i)
    list += (i ? ", " : "") + std::string(detail::kShippedProfiles[i].fileName);
  mf.profileLoadError = "hsim in the browser loads only the controller profiles shipped with it (" + list + "); \"" +
                        name + "\" is not one of them";
}

using json::num;
using json::str;
using json::vec;

// Progress callback (hsim_set_progress); UI only, never part of a result.
hsim_progress_fn& progressFn() {
  static hsim_progress_fn fn = nullptr;
  return fn;
}
void progress(int stage, double fraction) {
  if (hsim_progress_fn fn = progressFn()) fn(stage, fraction);
}
void stockProgress(double fraction) { progress(5, fraction); }

// Streaming of V4's swept paths into the display (hsim_api_testing.h).
bool& streamSweptPathsFlag() {
  static bool on = true;
  return on;
}
bool streamSweptPaths() { return streamSweptPathsFlag(); }

const char* stageName(Stage s) {
  switch (s) {
    case Stage::kInput: return "input";
    case Stage::kPrerun: return "prerun";
    case Stage::kSimulation: return "simulation";
  }
  return "input";
}

// Level of a verdict, ordered: the worst level of the runs is the result's.
enum class Level { kVerified, kIssues, kCannot };

const char* levelName(Level l) {
  return l == Level::kCannot ? "cannot verify" : l == Level::kIssues ? "issues found" : "verified";
}

// One block delete run as the result lists it ("blockDelete.runs").
struct RunSummary {
  std::string position;                       // "on" | "off" | "both"
  Level level = Level::kCannot;
  std::size_t interpretedMotions = 0;
  std::size_t simulatedMotions = 0;
  std::optional<double> cycleSeconds;         // V8 estimate at 100 %, when available
  bool shown = false;
};

struct RunContext {
  const su::Setup* setup = nullptr;           // both files read
  std::vector<std::string> programs{""};      // "" main, then "O<n>" in O-number order
  std::string programNumber;
  const sm::MachineSimResult* sim = nullptr;  // V4 ran
  std::size_t interpretedMotions = 0;
  const Scene* scene = nullptr;
  const CycleTimeRun* cycle = nullptr;        // the interpreter ran
  // Block delete (revision 4). Empty runs: the files were not read (nothing checked).
  std::string blockDeleteSetting;             // "on" | "off" | "either"
  std::size_t blockDeleteLines = 0;           // "/" lines in all texts that run
  std::vector<RunSummary> runs;               // in run order: ON first, then OFF
  std::vector<std::string> assumptions;       // hsim's own (block delete), listed before V4's
  std::vector<const sm::MachineSimResult*> otherSims;   // runs not shown: their V4 assumptions
};

struct Output {
  std::string json;
  BlobWriter blob;
};

void writeIssue(std::string& o, const Issue& i) {
  o += "{\"stage\":";
  str(o, stageName(i.stage));
  o += ",\"kind\":";
  str(o, i.kind);
  o += ",\"severity\":";
  str(o, i.severity);
  o += ",\"program\":";
  str(o, i.program);
  o += ",\"line\":" + std::to_string(i.line) + ",\"message\":";
  str(o, i.message);
  if (!i.blockDelete.empty()) {
    o += ",\"blockDelete\":";
    str(o, i.blockDelete);
  }
  if (const sm::Issue* s = i.sim) {
    o += ",\"motion\":" + std::to_string(s->motionIndex) + ",\"bodies\":[";
    for (std::size_t k = 0; k < s->bodies.size(); ++k) {
      if (k) o += ',';
      str(o, s->bodies[k]);
    }
    o += "],\"roles\":[";
    for (std::size_t k = 0; k < s->roles.size(); ++k) {
      if (k) o += ',';
      str(o, sm::bodyRoleName(s->roles[k]));
    }
    o += "],\"distance\":";
    num(o, s->distance);
    o += ",\"axes\":{";
    for (std::size_t k = 0; k < s->axes.size(); ++k) {
      if (k) o += ',';
      str(o, s->axes[k].address);
      o += ':';
      num(o, s->axes[k].value);
    }
    o += "},\"axis\":";
    str(o, s->axis);
    o += ",\"value\":";
    num(o, s->value);
    o += ",\"limit\":";
    num(o, s->limit);
    o += ",\"tool\":" + std::to_string(s->tool) + ",\"workOffset\":";
    str(o, s->workOffset);
    o += ",\"workOffsetValue\":";
    vec(o, s->workOffsetValue);
    o += ",\"lengthOffset\":" + std::to_string(s->lengthOffset) + ",\"lengthOffsetValue\":";
    num(o, s->lengthOffsetValue);
    o += ",\"stockSnapshot\":";
    str(o, s->stockSnapshot);
    // Revision 2: V4's contact point (closest point on the body hit, and on the moving body).
    o += ",\"contact\":";
    if (s->hasContactPoint) {
      o += "{\"machine\":";
      vec(o, s->contactMachine);
      o += ",\"work\":";
      vec(o, s->contactWork);
      o += ",\"movingMachine\":";
      vec(o, s->movingPointMachine);
      o += ",\"movingWork\":";
      vec(o, s->movingPointWork);
      o += '}';
    } else {
      o += "null";
    }
  }
  o += ",\"time\":";
  if (i.place.time) num(o, *i.place.time); else o += "null";
  o += ",\"position\":";
  if (i.place.point) vec(o, *i.place.point); else o += "null";
  o += ",\"positionWcs\":";
  if (i.place.pointWcs) vec(o, *i.place.pointWcs); else o += "null";
  if (i.place.point) {
    o += ",\"positionKind\":";
    str(o, i.place.atContact ? "contact" : "tool_tip");
  }
  if (i.place.movingPoint) {
    o += ",\"movingPosition\":";
    vec(o, *i.place.movingPoint);
  }
  o += '}';
}

// Only an interpreter note in the simulation stage is information. Any other "info" would be a
// programming error and is counted as cannot verify (fail closed).
bool isInfo(const Issue& i) {
  return i.severity == "info" && i.stage == Stage::kSimulation && i.kind == "interpreter_note" && !i.sim;
}

void writePlaceholders(std::string& o, const std::vector<su::Placeholder>& list) {
  o += '[';
  for (std::size_t k = 0; k < list.size(); ++k) {
    if (k) o += ',';
    o += "{\"field\":";
    str(o, list[k].field);
    o += ",\"note\":";
    str(o, list[k].note);
    o += '}';
  }
  o += ']';
}

void writeRegisters(std::string& o, const std::map<int, su::OffsetRegister>& regs) {
  o += '{';
  bool first = true;
  for (const auto& [reg, v] : regs) {
    if (!first) o += ',';
    first = false;
    o += "\"" + std::to_string(reg) + "\":{\"geometry\":";
    num(o, v.geometry);
    o += ",\"wear\":";
    num(o, v.wear);
    o += ",\"total\":";
    num(o, v.total());
    o += '}';
  }
  o += '}';
}

// Setup panel data (display): units, how H was measured, every placeholder, offsets, and the tool
// table with the length each H implies. The pre-run check tool_length_mismatch is the check; the
// "lengthMismatch" flag here repeats its rule for the table (H register of the tool entry, or
// H = T when the entry names none).
void writeSetupPanel(std::string& o, const su::Setup& setup) {
  const su::MachineFile& mf = setup.machine;
  const su::JobFile& job = setup.job;
  o += ",\"controlUnits\":";
  str(o, mf.profile.powerUpUnits == su::Units::kInch ? "inch" : "mm");
  const double s = job.toolLengthReference.offset();
  o += ",\"lengthReference\":{\"kind\":";
  if (job.toolLengthReference.kind == su::ToolLengthReferenceKind::kTableSetter) {
    str(o, "table_setter");
    o += ",\"setterTopZ\":";
    num(o, job.toolLengthReference.setterTopZ);
  } else if (job.toolLengthReference.kind == su::ToolLengthReferenceKind::kReferenceTool) {
    str(o, "reference_tool");
    o += ",\"referenceTool\":" + std::to_string(job.toolLengthReference.referenceTool);
    o += ",\"referenceGaugeLength\":";
    num(o, job.toolLengthReference.referenceGaugeLength);
  } else {
    str(o, "tool_length");
  }
  o += ",\"offset\":";
  num(o, s);
  o += "},\"lengthCheckTolerance\":";
  num(o, job.lengthCheckTolerance);
  o += ",\"machinePlaceholders\":";
  writePlaceholders(o, mf.placeholders);
  o += ",\"jobPlaceholders\":";
  writePlaceholders(o, job.placeholders);
  o += ",\"workOffsets\":[";
  for (std::size_t k = 0; k < job.workOffsets.size(); ++k) {
    if (k) o += ',';
    o += "{\"code\":";
    str(o, job.workOffsets[k].code);
    o += ",\"value\":";
    vec(o, job.workOffsets[k].value);
    o += '}';
  }
  o += "],\"lengthRegisters\":";
  writeRegisters(o, job.lengthOffsets);
  o += ",\"diameterRegisters\":";
  writeRegisters(o, job.diameterOffsets);
  o += ",\"toolTable\":[";
  for (std::size_t k = 0; k < job.tools.size(); ++k) {
    const Tool& t = job.tools[k];
    if (k) o += ',';
    const int h = t.lengthOffset > 0 ? t.lengthOffset : t.number;
    const int d = t.diameterOffset > 0 ? t.diameterOffset : t.number;
    o += "{\"number\":" + std::to_string(t.number) + ",\"description\":";
    str(o, t.description);
    o += ",\"hRegister\":" + std::to_string(h) + ",\"hFrom\":";
    str(o, t.lengthOffset > 0 ? "tool" : "number");
    o += ",\"hTotal\":";
    const auto hi = job.lengthOffsets.find(h);
    if (hi != job.lengthOffsets.end()) num(o, hi->second.total()); else o += "null";
    o += ",\"dRegister\":" + std::to_string(d) + ",\"dTotal\":";
    const auto di = job.diameterOffsets.find(d);
    if (di != job.diameterOffsets.end()) num(o, di->second.total()); else o += "null";
    o += ",\"diameter\":";
    num(o, t.assembly.cutter.diameter);
    o += ",\"stickOut\":";
    num(o, t.assembly.stickOut);
    o += ",\"gaugeLength\":";
    num(o, t.assembly.gaugeLength);
    o += ",\"impliedLength\":";
    if (hi != job.lengthOffsets.end()) {
      const double implied = hi->second.total() - s;
      const double diff = implied - t.assembly.gaugeLength;
      num(o, implied);
      o += ",\"lengthDifference\":";
      num(o, diff);
      o += ",\"lengthMismatch\":";
      o += std::fabs(diff) > job.lengthCheckTolerance ? "true" : "false";
    } else {
      o += "null,\"lengthDifference\":null,\"lengthMismatch\":null";
    }
    o += '}';
  }
  o += ']';
}

// The result's "setup" object (also hsim_validate_setup's): machine and job summary, fixtures, H
// totals, and the setup-panel data. Display only.
void writeSetup(std::string& o, const su::Setup& setup) {
  const su::MachineFile& mf = setup.machine;
  const su::JobFile& job = setup.job;
  o += "{\"machineId\":";
  str(o, mf.id);
  o += ",\"machineName\":";
  str(o, mf.machine.name);
  o += ",\"jobDescription\":";
  str(o, job.description);
  o += ",\"setupWcs\":";
  str(o, job.setupWcs);
  o += ",\"workOffset\":";
  if (const su::WorkOffset* w = su::findWorkOffset(job, job.setupWcs)) vec(o, w->value); else o += "null";
  o += ",\"placeholders\":[";
  for (std::size_t k = 0; k < mf.placeholders.size(); ++k) {
    if (k) o += ',';
    o += "{\"field\":";
    str(o, mf.placeholders[k].field);
    o += ",\"note\":";
    str(o, mf.placeholders[k].note);
    o += '}';
  }
  o += "],\"fixtures\":[";
  for (std::size_t k = 0; k < job.fixtures.size(); ++k) {
    const su::FixtureSpec& f = job.fixtures[k];
    if (k) o += ',';
    o += "{\"name\":";
    str(o, f.name);
    o += ",\"kind\":";
    str(o, su::fixtureKindName(f.kind));
    if (f.shape.kind == su::ShapeKind::kCylinder) {
      o += ",\"shape\":\"cylinder\",\"baseCenter\":";
      vec(o, f.shape.baseCenter);
      o += ",\"axis\":";
      vec(o, f.shape.axis);
      o += ",\"radius\":";
      num(o, f.shape.radius);
      o += ",\"length\":";
      num(o, f.shape.length);
    } else {
      o += ",\"shape\":\"box\",\"min\":";
      vec(o, f.shape.box.min);
      o += ",\"max\":";
      vec(o, f.shape.box.max);
    }
    o += '}';
  }
  o += "],\"lengthOffsets\":{";
  bool first = true;
  for (const auto& [reg, v] : job.lengthOffsets) {
    if (!first) o += ',';
    first = false;
    o += "\"" + std::to_string(reg) + "\":";
    num(o, v.total());
  }
  o += '}';
  writeSetupPanel(o, setup);
  o += '}';
}

// Counts and level of one list of issues with the V4 result they came with (fail closed).
struct Verdict {
  Level level = Level::kCannot;
  std::size_t nErr = 0, nCv = 0, nWarn = 0, nPre = 0, nNear = 0, nInfo = 0;
};

Verdict judge(const std::vector<Issue>& issues, const sm::MachineSimResult* sim) {
  Verdict v;
  // Status (fail closed). An input or pre-run problem means the files or the program's offsets are
  // wrong, so the simulation did not run on a trustworthy setup.
  bool setupProblem = false, apiWarning = false;
  for (const Issue& i : issues) {
    // An interpreter note is information only: it is skipped here, so it adds nothing to any
    // count that decides the status. "info" on anything else counts as cannot verify (below).
    if (isInfo(i)) {
      ++v.nInfo;
      continue;
    }
    if (i.stage == Stage::kPrerun) ++v.nPre;
    if (i.stage != Stage::kSimulation && i.severity != "warning") setupProblem = true;
    if (i.stage == Stage::kPrerun) setupProblem = true;
    if (!i.sim && i.severity == "warning") apiWarning = true;
    if (i.severity == "error") ++v.nErr;
    else if (i.severity == "warning") ++v.nWarn;
    else ++v.nCv;
    if (i.kind == "near_miss") ++v.nNear;
  }
  // Without a V4 result (the interpreter stopped, files unreadable) nothing was simulated.
  const bool simulated = sim != nullptr;
  bool cannot = setupProblem || !simulated;
  if (simulated && !setupProblem && sim->status == sm::RunStatus::kCannotVerify) cannot = true;
  bool problems = false;
  if (!cannot) problems = sim->status == sm::RunStatus::kIssuesFound || apiWarning;
  // Belt and braces: never "verified" with an error or a cannot-verify item in the list.
  if (!cannot && !problems && v.nCv) cannot = true;
  if (!cannot && !problems && v.nErr) problems = true;
  v.level = cannot ? Level::kCannot : problems ? Level::kIssues : Level::kVerified;
  return v;
}

std::string render(std::vector<Issue> issues, const RunContext& ctx, BlobWriter& blob) {
  std::stable_sort(issues.begin(), issues.end(), [](const Issue& a, const Issue& b) { return a.stage < b.stage; });
  // The listed issues with the shown run's V4 result, and every block delete run on its own: the
  // worst level is the status, so "verified" needs every run (and the merged list) to verify.
  const Verdict v = judge(issues, ctx.sim);
  Level level = v.level;
  for (const RunSummary& r : ctx.runs) level = std::max(level, r.level);
  const bool cannot = level == Level::kCannot;
  const bool problems = level == Level::kIssues;
  const std::size_t nErr = v.nErr, nCv = v.nCv, nWarn = v.nWarn, nPre = v.nPre, nNear = v.nNear, nInfo = v.nInfo;
  const char* status = levelName(level);

  std::string summary;
  if (ctx.runs.size() > 1) {
    summary = "Block delete either way: checked with the switch";
    for (const RunSummary& r : ctx.runs) summary += std::string(&r == &ctx.runs[0] ? " " : " and ") +
                                                   (r.position == "on" ? "ON" : "OFF") + " (" + levelName(r.level) + ")";
    summary += ". ";
  }
  const std::size_t placeholders = ctx.setup ? ctx.setup->machine.placeholders.size() : 0;
  if (placeholders)
    summary = "PLACEHOLDER machine file: " + std::to_string(placeholders) +
              " value(s) are not measurements, so no program can be verified with it. ";
  if (cannot) {
    summary += "NOT verified: ";
    if (nPre) summary += std::to_string(nPre) + " pre-run issue(s), ";
    summary += std::to_string(nErr) + " error(s), " + std::to_string(nCv) +
               " item(s) that could not be checked (see the list)";
  } else if (problems) {
    summary += std::to_string(nErr) + " error(s), " + std::to_string(nWarn) + " warning(s)";
  } else {
    summary += "every motion simulated on the machine model: no contact, travel or feed problem found";
    if (nWarn) summary += "; " + std::to_string(nWarn) + " warning(s)" + (nNear ? " (near misses)" : "");
    summary += " (see assumptions)";
  }
  if (nInfo) summary += "; " + std::to_string(nInfo) + " note(s)";

  std::string o;
  o.reserve(4096 + issues.size() * 400);
  o += "{\"apiVersion\":";
  o += std::to_string(HSIM_API_VERSION);
  o += ",\"apiRevision\":";
  o += std::to_string(HSIM_API_REVISION);
  o += ",\"status\":";
  str(o, status);
  o += ",\"summary\":";
  str(o, summary);
  o += ",\"programNumber\":";
  str(o, ctx.programNumber);
  o += ",\"programs\":[";
  for (std::size_t k = 0; k < ctx.programs.size(); ++k) {
    if (k) o += ',';
    str(o, ctx.programs[k]);
  }
  o += "],\"motionCount\":" + std::to_string(ctx.interpretedMotions);
  o += ",\"simulatedMotions\":" + std::to_string(ctx.sim ? ctx.sim->simulatedMotions : 0);
  o += ",\"engineStatus\":";
  str(o, ctx.sim ? sm::runStatusName(ctx.sim->status) : "not_run");
  // Revision 4: the block delete switch and the run(s) made for it.
  if (!ctx.runs.empty()) {
    o += ",\"blockDelete\":{\"setting\":";
    str(o, ctx.blockDeleteSetting);
    o += ",\"blockDeleteLines\":" + std::to_string(ctx.blockDeleteLines) + ",\"shown\":";
    for (const RunSummary& r : ctx.runs)
      if (r.shown) str(o, r.position);
    o += ",\"runs\":[";
    for (std::size_t k = 0; k < ctx.runs.size(); ++k) {
      const RunSummary& r = ctx.runs[k];
      if (k) o += ',';
      o += "{\"position\":";
      str(o, r.position);
      o += ",\"status\":";
      str(o, levelName(r.level));
      o += ",\"motionCount\":" + std::to_string(r.interpretedMotions) +
           ",\"simulatedMotions\":" + std::to_string(r.simulatedMotions) + ",\"cycleSeconds\":";
      if (r.cycleSeconds) num(o, *r.cycleSeconds); else o += "null";
      o += ",\"shown\":";
      o += r.shown ? "true" : "false";
      o += '}';
    }
    o += "]}";
  }
  o += ",\"issues\":[";
  for (std::size_t k = 0; k < issues.size(); ++k) {
    if (k) o += ',';
    writeIssue(o, issues[k]);
  }
  o += "],\"assumptions\":[";
  {
    // hsim's own, then the shown run's V4 assumptions, then those of a run not shown that differ.
    std::vector<std::string> list = ctx.assumptions;
    if (ctx.sim) list.insert(list.end(), ctx.sim->assumptions.begin(), ctx.sim->assumptions.end());
    for (const sm::MachineSimResult* other : ctx.otherSims)
      for (const std::string& a : other->assumptions)
        if (std::find(list.begin(), list.end(), a) == list.end()) list.push_back(a);
    for (std::size_t k = 0; k < list.size(); ++k) {
      if (k) o += ',';
      str(o, list[k]);
    }
  }
  o += ']';
  if (ctx.sim) {
    o += ",\"stockChecks\":[";
    for (std::size_t k = 0; k < ctx.sim->stockSnapshots.size(); ++k) {
      const sm::StockSnapshotInfo& s = ctx.sim->stockSnapshots[k];
      if (k) o += ',';
      o += "{\"index\":" + std::to_string(s.index) + ",\"throughMotion\":" + std::to_string(s.throughMotion) +
           ",\"reason\":";
      str(o, s.reason);
      o += ",\"volume\":";
      num(o, s.volume);
      o += '}';
    }
    o += "],\"toolChangeMoves\":" + std::to_string(ctx.sim->toolChangeMoves);
  }
  if (ctx.setup) {
    const su::JobFile& job = ctx.setup->job;
    o += ",\"setup\":";
    writeSetup(o, *ctx.setup);
    o += ",\"stock\":{\"min\":";
    vec(o, job.stock.min);
    o += ",\"max\":";
    vec(o, job.stock.max);
    o += '}';
  }
  if (ctx.cycle) o += writeCycleTime(*ctx.cycle);
  if (ctx.scene) o += ctx.scene->write(blob);
  o += ",\"binary\":";
  o += blob.json();
  o += '}';
  return o;
}

struct SubprogramFile {
  std::string name;
  std::string_view text;
};

// What hsim_retime needs from the last hsim_run: the motions and the V8 inputs.
struct RetimeState {
  bool valid = false;
  std::vector<sim::Motion> motions;
  CycleTimeSetup setup;
};

// The run the playback shows when both block delete positions are checked
// (hsim_set_block_delete_shown). Default OFF: every block of the file runs, so the playback holds
// every line, the "/" lines included.
su::BlockDeleteRun& shownPreference() {
  static su::BlockDeleteRun r = su::BlockDeleteRun::kOff;
  return r;
}

// One check of the program with the block delete switch in one position (su::blockDeleteRuns).
// Heap-allocated and alive until the result is written: issues, the scene and the cycle-time run
// point into it.
struct PositionRun {
  su::BlockDeleteRun position = su::BlockDeleteRun::kOn;
  su::Setup setup;                            // the files' setup with this switch position
  bool shown = false;                         // playback, scene, cycle time and issue places
  std::vector<Issue> issues;                  // this run's own (pre-run onwards)
  std::optional<su::SimulationInputs> inputs;
  sim::InterpOptions options;
  std::optional<sim::InterpResult> interp;
  std::optional<CycleTimeSetup> cycleSetup;
  std::optional<CycleTimeRun> cycle;
  std::optional<sm::MachineSimResult> sim;
};

std::string runImpl(std::string_view machineJson, std::string_view jobJson, std::string_view program,
                    const std::vector<SubprogramFile>& files, BlobWriter& blob, RetimeState& keep) {
  std::vector<Issue> issues;  // input issues common to every run
  RunContext ctx;
  auto addInput = [&](std::string kind, std::string severity, std::string message) {
    Issue i;
    i.stage = Stage::kInput;
    i.kind = std::move(kind);
    i.severity = std::move(severity);
    i.message = std::move(message);
    issues.push_back(std::move(i));
  };

  // 1. Setup files.
  progress(1, 0.0);
  auto machine = su::parseMachineFile(machineJson);
  auto job = su::parseJobFile(jobJson);
  if (!machine.ok()) addInput("machine_file", "cannot_verify", machine.error().message);
  if (!job.ok()) addInput("job_file", "cannot_verify", job.error().message);
  if (!machine.ok() || !job.ok()) return render(issues, ctx, blob);
  su::MachineFile machineFile = std::move(machine).value();
  attachShippedProfile(machineFile);
  const su::Setup setup{std::move(machineFile), std::move(job).value()};
  ctx.setup = &setup;
  for (const su::BodySpec& b : setup.machine.bodies)
    if (b.shape.kind == su::ShapeKind::kStl)
      addInput("stl_not_supported", "cannot_verify",
               "machine body \"" + b.name + "\" is an STL mesh (" + b.shape.stlPath +
                   "); this version of hsim cannot load STL files");

  // 2. Subprogram files.
  std::map<int, std::string> subTexts;
  std::set<std::size_t> usedFiles;
  bool subprogramsComplete = true;
  for (const su::SubprogramRef& ref : setup.job.subprograms) {
    const std::string want = baseName(ref.path);
    std::vector<std::size_t> hits;
    for (std::size_t k = 0; k < files.size(); ++k)
      if (baseName(files[k].name) == want) hits.push_back(k);
    const std::string label = "subprogram O" + std::to_string(ref.number) + " (" + ref.path + ")";
    if (hits.empty()) {
      addInput("subprogram_missing", "cannot_verify", label + " is listed in the job but its file was not opened");
      subprogramsComplete = false;
    } else if (hits.size() > 1) {
      addInput("subprogram_ambiguous", "cannot_verify",
               label + ": " + std::to_string(hits.size()) + " opened files are named " + want);
      subprogramsComplete = false;
    } else {
      subTexts[ref.number] = std::string(files[hits[0]].text);
      usedFiles.insert(hits[0]);
    }
  }
  for (std::size_t k = 0; k < files.size(); ++k)
    if (!usedFiles.count(k) &&
        std::none_of(setup.job.subprograms.begin(), setup.job.subprograms.end(),
                     [&](const su::SubprogramRef& r) { return baseName(r.path) == baseName(files[k].name); }))
      addInput("subprogram_not_in_job", "warning",
               "file " + baseName(files[k].name) + " was opened but the job does not list it; not used");
  for (const auto& [n, text] : subTexts) ctx.programs.push_back("O" + std::to_string(n));

  // 3. Block delete runs (su::blockDeleteRuns). A fixed switch is one run. "either" (the operator
  //    may run it on or off) is a run with the switch ON and one with it OFF when any text that
  //    runs has a block-delete line; without one both positions run the same blocks: one run.
  const su::ControllerProfile& profile = setup.machine.profile;
  su::ProgramUsage slashes = su::scanProgramUsage(program, "", true);
  for (const auto& [n, text] : subTexts) su::mergeUsage(slashes, su::scanProgramUsage(text, "O" + std::to_string(n), true));
  const std::vector<su::BlockDeleteRun> positions = su::blockDeleteRuns(profile, slashes);
  ctx.blockDeleteSetting = profile.blockDeleteEither ? "either" : profile.blockDelete ? "on" : "off";
  ctx.blockDeleteLines = slashes.blockDeleteLines.size();
  std::vector<std::unique_ptr<PositionRun>> runs;
  for (su::BlockDeleteRun p : positions) {
    auto r = std::make_unique<PositionRun>();
    r->position = p;
    r->setup = su::withBlockDelete(setup, p);
    r->shown = positions.size() == 1 || p == shownPreference();
    runs.push_back(std::move(r));
  }
  const std::string lines = std::to_string(ctx.blockDeleteLines) + " block-delete line(s) (\"/\")";
  if (runs.size() > 1) {
    const bool offShown = shownPreference() == su::BlockDeleteRun::kOff;
    ctx.assumptions.push_back(
        "Block delete: the machine file says the operator may run the switch on or off (\"either\"); the program has " +
        lines + ", so it was checked with the switch ON and with it OFF and is verified only if both verify. Each "
        "issue names the position it occurs in. The playback, stock, cycle time and issue places are those of the "
        "switch " + std::string(offShown ? "OFF" : "ON") + " run; issues found only with the switch " +
        (offShown ? "ON" : "OFF") + " are listed without a place.");
  } else if (profile.blockDeleteEither) {
    ctx.assumptions.push_back(
        "Block delete: the machine file says the operator may run the switch on or off (\"either\"); the program has "
        "no block-delete line (\"/\"), so both positions run the same blocks and it was checked once.");
  } else {
    ctx.assumptions.push_back(std::string("Block delete switch ") + (profile.blockDelete ? "ON" : "OFF") +
                              " as the machine file sets it: block-delete lines (\"/\") are " +
                              (profile.blockDelete ? "skipped" : "run") + "; the program has " + lines + ".");
  }
  if (!subprogramsComplete) addInput("not_simulated", "cannot_verify", "program not simulated: subprogram files are missing");

  // Display data (shown run only) is built from whatever that run got to (machine and fixtures
  // even when the interpreter stopped), just before rendering.
  SceneInput sceneIn;
  sceneIn.mainText = program;
  std::optional<Scene> scene;

  // 4.-7. One run per switch position.
  auto check = [&](PositionRun& r) {
    const su::Setup& s = r.setup;
    auto addSim = [&r](std::string kind, std::string severity, const std::string& prog, int line, std::string message) {
      Issue i;
      i.kind = std::move(kind);
      i.severity = std::move(severity);
      i.program = prog;
      i.line = line;
      i.message = std::move(message);
      r.issues.push_back(std::move(i));
    };
    // Pre-run checks over the setup and every program text that will run, in this position.
    const bool blockDelete = s.machine.profile.blockDelete;
    su::ProgramUsage usage = su::scanProgramUsage(program, "", blockDelete);
    for (const auto& [n, text] : subTexts) su::mergeUsage(usage, su::scanProgramUsage(text, "O" + std::to_string(n), blockDelete));
    for (const su::Issue& i : su::prerunCheck(s, usage)) {
      Issue x;
      x.stage = Stage::kPrerun;
      x.kind = su::issueKindName(i.kind);
      x.severity = su::severityName(i.severity);  // a pre-run warning still blocks "verified" (render)
      x.program = i.program;
      x.line = i.line;
      x.message = i.message;
      r.issues.push_back(std::move(x));
    }

    // Simulation inputs and the interpreter.
    if (!subprogramsComplete) return;
    auto inputs = su::buildSimulationInputs(s, subTexts);
    if (!inputs.ok()) {
      Issue i;
      i.stage = Stage::kInput;
      i.kind = "simulation_inputs";
      i.message = inputs.error().message;
      r.issues.push_back(std::move(i));
      return;
    }
    r.inputs = std::move(inputs).value();
    r.options = r.inputs->options;
    r.options.mainProgramName = "";  // main program motions and issues carry program ""
    if (r.shown) {
      sceneIn.assemblies = &r.inputs->assemblies;
      sceneIn.interpOptions = &r.options;
    }
    progress(2, 0.0);
    auto interp = sim::interpret(program, r.options);
    if (!interp.ok()) {
      const Located at = locate(interp.error().message);
      addSim("interpreter", "cannot_verify", at.program, at.line, interp.error().message);
      return;
    }
    r.interp = std::move(interp).value();
    const sim::InterpResult& ir = *r.interp;
    if (r.shown) sceneIn.interp = &ir;
    // Interpreter notes (InterpEvent kNote) are also in the warnings, as "<where>: <text>": list
    // those as info. Matched on program, line and text; anything else stays a warning.
    for (const std::string& w : ir.warnings) {
      const Located at = locate(w);
      const bool isNote = std::any_of(ir.events.begin(), ir.events.end(), [&](const sim::InterpEvent& e) {
        return e.kind == sim::EventKind::kNote && !e.text.empty() && e.program == at.program && e.line == at.line &&
               at.line > 0 && w.size() >= e.text.size() + 2 &&
               w.compare(w.size() - e.text.size() - 2, std::string::npos, ": " + e.text) == 0;
      });
      if (isNote) addSim("interpreter_note", "info", at.program, at.line, w);
      else addSim("interpreter_warning", "warning", at.program, at.line, w);
    }

    // V8 cycle-time estimate (estimate only; playback times).
    progress(3, 0.0);
    r.cycleSetup = prepareCycleTime(s, ir);
    r.cycle = runCycleTime(ir.motions, *r.cycleSetup);
    if (r.shown) {
      sceneIn.cycleSetup = &*r.cycleSetup;
      sceneIn.cycle = &*r.cycle;
    }

    // V4 machine simulation.
    sm::MachineSimInput in;
    in.setup = &s;
    in.assemblies = &r.inputs->assemblies;
    in.interp = &ir;
    in.interpOptions = &r.options;
    in.mainText = program;
    const sm::CollisionWorldFactory factory = [] { return adapters::makeFclCollisionWorld(); };
    sm::SimOptions simOptions;
    // Rotary axes: the same machine file's behaviour as the interpreter's (rotary, rapid_path of a
    // version 4 file; empty and unset otherwise). The simulator refuses a run where they differ.
    simOptions.rotaryAxes = r.options.rotaryAxes;
    simOptions.rapidPath = r.options.rapidPath;
    // Progress within V4 (UI only): V4 reports every motion; pass on at most ~1000 steps a run, so
    // the callback (a call out of WebAssembly) stays cheap on million-motion programs.
    std::size_t lastPermille = 0;
    simOptions.progress = [&lastPermille](std::size_t done, std::size_t total) {
      if (total == 0) return;
      const std::size_t permille = done >= total ? 1000 : done * 1000 / total;
      if (permille == lastPermille && done < total) return;
      lastPermille = permille;
      progress(4, static_cast<double>(std::min(done, total)) / static_cast<double>(total));
    };
    if (r.shown) {
      // The display (scene) takes V4's swept paths as they come instead of keeping them all in
      // the result (peak memory on long programs); hsim_scene.h, "Streaming". Same output either way.
      sceneIn.setup = &s;
      sceneIn.programs = ctx.programs;
      if (streamSweptPaths()) {
        scene.emplace(Scene::begin(sceneIn));
        simOptions.sweptPathSink = [&scene](sm::SweptPath&& p) { scene->addSweptPath(p); };
      }
    } else {
      // Not displayed: its swept paths are dropped as they come (they decide nothing).
      simOptions.sweptPathSink = [](sm::SweptPath&&) {};
    }
    progress(4, 0.0);
    auto simResult = sm::simulateOnMachine(in, factory, simOptions);
    if (!simResult.ok()) addSim("simulation", "cannot_verify", "", 0, "machine simulation failed: " + simResult.error().message);
    else r.sim = std::move(simResult).value();

    // Display data (shown run), then the issues placed in it.
    if (r.shown) {
      progress(5, 0.0);
      sceneIn.progress = &stockProgress;
      sceneIn.sim = r.sim ? &*r.sim : nullptr;   // the machine timeline is V4's swept paths
      if (scene) scene->finish();
      else scene.emplace(Scene::build(sceneIn));
    }
    if (r.sim) {
      for (const sm::Issue& x : r.sim->issues) {
        Issue i;
        i.stage = Stage::kSimulation;
        i.kind = sm::issueKindName(x.kind);
        i.severity = sm::severityName(x.severity);
        i.program = x.program;
        i.line = x.line;
        i.message = x.message;
        i.sim = &x;
        if (r.shown) i.place = scene->place(x);
        r.issues.push_back(std::move(i));
      }
    }
  };
  for (auto& r : runs) check(*r);

  PositionRun* shown = nullptr;
  for (auto& r : runs)
    if (r->shown) shown = r.get();
  if (!scene) {  // the shown run stopped before V4: machine, fixtures and what else it got to
    sceneIn.setup = &shown->setup;
    sceneIn.programs = ctx.programs;
    scene.emplace(Scene::build(sceneIn));
  }
  ctx.scene = &*scene;
  ctx.sim = shown->sim ? &*shown->sim : nullptr;
  ctx.cycle = shown->cycle ? &*shown->cycle : nullptr;
  if (shown->interp) {
    ctx.programNumber = shown->interp->programNumber;
    ctx.interpretedMotions = shown->interp->motions.size();
  }

  // Each run's verdict on its own (common input issues + its issues), and the merged list. With
  // two runs (ON first, then OFF) an issue of the second run that equals one of the first (stage,
  // kind, severity, program, line, message; each matched once) is listed once as "both", with the
  // shown run's details and place; any other issue is listed with its position, and one from the
  // run not shown has no place (its time and point belong to a playback that is not shown).
  const bool tag = profile.blockDeleteEither;
  std::vector<Issue> merged = issues;
  if (tag)
    for (Issue& i : merged) i.blockDelete = "both";  // input issues are the same for every run
  std::map<std::string, std::vector<std::size_t>> unmatched;  // key -> merged indexes from the first run
  auto key = [](const Issue& i) {
    return std::to_string(static_cast<int>(i.stage)) + '\x1f' + i.kind + '\x1f' + i.severity + '\x1f' + i.program +
           '\x1f' + std::to_string(i.line) + '\x1f' + i.message;
  };
  for (std::size_t k = 0; k < runs.size(); ++k) {
    PositionRun& r = *runs[k];
    std::vector<Issue> own = issues;
    own.insert(own.end(), r.issues.begin(), r.issues.end());
    const Verdict v = judge(own, r.sim ? &*r.sim : nullptr);
    RunSummary sum;
    sum.position = su::blockDeleteRunName(r.position);
    sum.level = v.level;
    sum.interpretedMotions = r.interp ? r.interp->motions.size() : 0;
    sum.simulatedMotions = r.sim ? r.sim->simulatedMotions : 0;
    if (r.cycle && r.cycle->available) sum.cycleSeconds = r.cycle->estimate.totalSeconds;
    sum.shown = r.shown;
    ctx.runs.push_back(sum);
    if (!r.shown && r.sim) ctx.otherSims.push_back(&*r.sim);
    for (Issue& i : r.issues) {
      if (k > 0) {
        auto it = unmatched.find(key(i));
        if (it != unmatched.end() && !it->second.empty()) {
          Issue& first = merged[it->second.front()];
          it->second.erase(it->second.begin());
          first.blockDelete = "both";
          if (r.shown) {  // details and place of the shown run
            first.sim = i.sim;
            first.place = i.place;
          }
          continue;
        }
      }
      if (tag) i.blockDelete = sum.position;
      if (!r.shown) i.place = IssuePlace();
      if (k == 0) unmatched[key(i)].push_back(merged.size());
      merged.push_back(std::move(i));
    }
  }

  progress(6, 0.0);
  std::string out = render(merged, ctx, blob);
  // Kept for hsim_retime (after render: the scene points into the interpreter result).
  if (shown->interp && shown->cycleSetup) {
    keep.motions = std::move(shown->interp->motions);
    keep.setup = std::move(*shown->cycleSetup);
    keep.valid = true;
  }
  return out;
}

std::string retimeImpl(const RetimeState& keep, double rapidPercent, double feedPercent, BlobWriter& blob) {
  std::string o = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
                  ",\"apiRevision\":" + std::to_string(HSIM_API_REVISION);
  auto fail = [&](const std::string& message) {
    o += ",\"ok\":false,\"error\":";
    str(o, message);
    o += ",\"binary\":{\"byteLength\":0,\"arrays\":[]}}";
    return o;
  };
  if (!keep.valid) return fail("no program has been simulated");
  // Haas: rapid override 5..100 %, feed override 10..200 % (V8 accepts (0, 100] and (0, 200]).
  if (!(rapidPercent > 0 && rapidPercent <= 100) || !(feedPercent > 0 && feedPercent <= 200))
    return fail("overrides out of range: rapid (0, 100] %, feed (0, 200] %");
  const CycleTimeRun run = runCycleTime(keep.motions, keep.setup, rapidPercent / 100.0, feedPercent / 100.0);
  o += ",\"ok\":";
  o += run.available ? "true" : "false";
  o += ",\"motionCount\":" + std::to_string(keep.motions.size());
  o += writeCycleTime(run);
  if (run.available) {
    const std::size_t n = run.estimate.motions.size();
    std::vector<double> t0(n), t1(n);
    for (std::size_t i = 0; i < n; ++i) {
      t0[i] = run.estimate.motions[i].start;
      t1[i] = run.estimate.motions[i].start + std::max(0.0, run.estimate.motions[i].duration);
    }
    blob.addF64("motion/t0", t0);
    blob.addF64("motion/t1", t1);
  }
  o += ",\"binary\":" + blob.json() + '}';
  return o;
}

struct Store {
  std::string json;
  BlobWriter blob;
  RetimeState retime;   // from the last hsim_run; kept across hsim_release
};

Store& resultStore() {
  static Store s;
  return s;
}

std::string failure(const char* kind, const char* message) {
  std::string o = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
                  ",\"status\":\"cannot verify\",\"summary\":";
  str(o, message);
  o += ",\"programs\":[\"\"],\"motionCount\":0,\"issues\":[{\"stage\":\"input\",\"kind\":";
  str(o, kind);
  o += ",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":0,\"message\":";
  str(o, message);
  o += ",\"time\":null,\"position\":null,\"positionWcs\":null}],\"assumptions\":[],"
       "\"binary\":{\"byteLength\":0,\"arrays\":[]}}";
  return o;
}

// hsim_validate_setup (revision 3): read both files with the engine readers and nothing else.
std::string validateImpl(std::string_view machineJson, std::string_view jobJson) {
  auto machine = su::parseMachineFile(machineJson);
  auto job = su::parseJobFile(jobJson);
  std::string o = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
                  ",\"apiRevision\":" + std::to_string(HSIM_API_REVISION);
  auto fileStatus = [&o](const char* name, bool ok, const std::string& error) {
    o += ",\"";
    o += name;
    o += "\":{\"ok\":";
    o += ok ? "true" : "false";
    if (!ok) {
      o += ",\"error\":";
      str(o, error);
    }
    o += '}';
  };
  fileStatus("machine", machine.ok(), machine.ok() ? std::string() : machine.error().message);
  fileStatus("job", job.ok(), job.ok() ? std::string() : job.error().message);
  o += ",\"setup\":";
  if (machine.ok() && job.ok()) {
    const su::Setup setup{std::move(machine).value(), std::move(job).value()};
    writeSetup(o, setup);
  } else {
    o += "null";
  }
  o += '}';
  return o;
}

// hsim_convert_setup (revision 4, card C5a): the engine's proved /3 -> /4 conversion.
std::string convertImpl(std::string_view text) {
  std::string o = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
                  ",\"apiRevision\":" + std::to_string(HSIM_API_REVISION);
  const bool machine = text.find("\"hsim.machine/") != std::string_view::npos;
  const bool job = !machine && text.find("\"hsim.job/") != std::string_view::npos;
  Result<std::string> out = makeError(ErrorCode::kInvalidArgument, "not an hsim machine or job file (no hsim schema)");
  if (machine) {
    const ShippedProfile* profile = findShippedProfile(su::kHaasClassicProfileFile);
    out = profile ? su::convertMachineText(text, su::kHaasClassicProfileFile, profile->text)
                  : Result<std::string>(makeError(ErrorCode::kInternal, "the Haas classic profile is not shipped"));
  } else if (job) {
    out = su::convertJobText(text);
  }
  o += ",\"ok\":";
  o += out.ok() ? "true" : "false";
  o += ",\"kind\":";
  str(o, machine ? "machine" : job ? "job" : "");
  if (out.ok()) {
    o += ",\"converted\":";
    o += out.value() != text ? "true" : "false";
    o += ",\"text\":";
    str(o, out.value());
  } else {
    o += ",\"converted\":false,\"error\":";
    str(o, out.error().message);
  }
  o += '}';
  return o;
}

std::string& convertStore() {
  static std::string s;
  return s;
}

std::string& validateStore() {
  static std::string s;
  return s;
}

}  // namespace

void setStreamSweptPathsForTesting(bool on) { streamSweptPathsFlag() = on; }

}  // namespace cam::hsim

extern "C" {

int32_t hsim_api_version(void) { return HSIM_API_VERSION; }

const char* hsim_run(const char* machine_json, const char* job_json, const char* program,
                     int32_t subprogram_count, const char* const* subprogram_names,
                     const char* const* subprogram_texts) {
  cam::hsim::Store& store = cam::hsim::resultStore();
  store.blob.clear();
  store.retime = cam::hsim::RetimeState();
  if (!machine_json || !job_json || !program) {
    store.json = cam::hsim::failure("input", "missing machine file, job file, or program");
    return store.json.c_str();
  }
  std::vector<cam::hsim::SubprogramFile> files;
  if (subprogram_count < 0 || (subprogram_count > 0 && (!subprogram_names || !subprogram_texts))) {
    store.json = cam::hsim::failure("input", "bad subprogram file list");
    return store.json.c_str();
  }
  for (int32_t k = 0; k < subprogram_count; ++k) {
    if (!subprogram_names[k] || !subprogram_texts[k]) {
      store.json = cam::hsim::failure("input", "bad subprogram file list");
      return store.json.c_str();
    }
    files.push_back({subprogram_names[k], subprogram_texts[k]});
  }
#if defined(__cpp_exceptions)
  try {
    store.json = cam::hsim::runImpl(machine_json, job_json, program, files, store.blob, store.retime);
  } catch (...) {
    store.blob.clear();
    store.retime = cam::hsim::RetimeState();
    store.json = cam::hsim::failure("internal", "internal error");
  }
#else
  // Built without exceptions (a WebAssembly build without the wasm_exceptions feature): a failure
  // such as out-of-memory aborts the module, and the worker reports the abort as "cannot verify".
  store.json = cam::hsim::runImpl(machine_json, job_json, program, files, store.blob, store.retime);
#endif
  return store.json.c_str();
}

int32_t hsim_api_revision(void) { return HSIM_API_REVISION; }

const char* hsim_validate_setup(const char* machine_json, const char* job_json) {
  std::string& out = cam::hsim::validateStore();
  const char* m = machine_json ? machine_json : "";
  const char* j = job_json ? job_json : "";
#if defined(__cpp_exceptions)
  try {
    out = cam::hsim::validateImpl(m, j);
  } catch (...) {
    out = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
          ",\"machine\":{\"ok\":false,\"error\":\"internal error\"},"
          "\"job\":{\"ok\":false,\"error\":\"internal error\"},\"setup\":null}";
  }
#else
  out = cam::hsim::validateImpl(m, j);
#endif
  return out.c_str();
}

const char* hsim_convert_setup(const char* file_json) {
  std::string& out = cam::hsim::convertStore();
  const char* f = file_json ? file_json : "";
#if defined(__cpp_exceptions)
  try {
    out = cam::hsim::convertImpl(f);
  } catch (...) {
    out = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
          ",\"ok\":false,\"kind\":\"\",\"converted\":false,\"error\":\"internal error\"}";
  }
#else
  out = cam::hsim::convertImpl(f);
#endif
  return out.c_str();
}

const char* hsim_retime(double rapid_override_percent, double feed_override_percent) {
  cam::hsim::Store& store = cam::hsim::resultStore();
  store.blob.clear();
#if defined(__cpp_exceptions)
  try {
    store.json = cam::hsim::retimeImpl(store.retime, rapid_override_percent, feed_override_percent, store.blob);
  } catch (...) {
    store.blob.clear();
    store.json = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
                 ",\"ok\":false,\"error\":\"internal error\",\"binary\":{\"byteLength\":0,\"arrays\":[]}}";
  }
#else
  store.json = cam::hsim::retimeImpl(store.retime, rapid_override_percent, feed_override_percent, store.blob);
#endif
  return store.json.c_str();
}

void hsim_set_progress(hsim_progress_fn fn) { cam::hsim::progressFn() = fn; }

void hsim_set_block_delete_shown(int32_t on) {
  cam::hsim::shownPreference() = on ? cam::sim::setup::BlockDeleteRun::kOn : cam::sim::setup::BlockDeleteRun::kOff;
}

void hsim_forget(void) {
  cam::hsim::resultStore().retime = cam::hsim::RetimeState();
}

const uint8_t* hsim_result_data(void) {
  const auto& b = cam::hsim::resultStore().blob.bytes();
  return b.empty() ? nullptr : b.data();
}

uint32_t hsim_result_data_size(void) {
  return static_cast<uint32_t>(cam::hsim::resultStore().blob.bytes().size());
}

void hsim_release(void) {
  std::string().swap(cam::hsim::resultStore().json);
  cam::hsim::resultStore().blob = cam::hsim::BlobWriter();
}

}  // extern "C"
