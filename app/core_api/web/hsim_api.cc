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
#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/machine/machine_sim.h"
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

struct RunContext {
  const su::Setup* setup = nullptr;           // both files read
  std::vector<std::string> programs{""};      // "" main, then "O<n>" in O-number order
  std::string programNumber;
  const sm::MachineSimResult* sim = nullptr;  // V4 ran
  std::size_t interpretedMotions = 0;
  const Scene* scene = nullptr;
  const CycleTimeRun* cycle = nullptr;        // the interpreter ran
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

std::string render(std::vector<Issue> issues, const RunContext& ctx, BlobWriter& blob) {
  std::stable_sort(issues.begin(), issues.end(), [](const Issue& a, const Issue& b) { return a.stage < b.stage; });
  // Status (fail closed). An input or pre-run problem means the files or the program's offsets are
  // wrong, so the simulation did not run on a trustworthy setup.
  bool setupProblem = false, apiWarning = false;
  std::size_t nErr = 0, nCv = 0, nWarn = 0, nPre = 0, nNear = 0, nInfo = 0;
  for (const Issue& i : issues) {
    // An interpreter note is information only: it is skipped here, so it adds nothing to any
    // count that decides the status. "info" on anything else counts as cannot verify (below).
    if (isInfo(i)) {
      ++nInfo;
      continue;
    }
    if (i.stage == Stage::kPrerun) ++nPre;
    if (i.stage != Stage::kSimulation && i.severity != "warning") setupProblem = true;
    if (i.stage == Stage::kPrerun) setupProblem = true;
    if (!i.sim && i.severity == "warning") apiWarning = true;
    if (i.severity == "error") ++nErr;
    else if (i.severity == "warning") ++nWarn;
    else ++nCv;
    if (i.kind == "near_miss") ++nNear;
  }
  // Without a V4 result (the interpreter stopped, files unreadable) nothing was simulated.
  const bool simulated = ctx.sim != nullptr;
  bool cannot = setupProblem || !simulated;
  if (simulated && !setupProblem && ctx.sim->status == sm::RunStatus::kCannotVerify) cannot = true;
  bool problems = false;
  if (!cannot) problems = ctx.sim->status == sm::RunStatus::kIssuesFound || apiWarning;
  // Belt and braces: never "verified" with an error or a cannot-verify item in the list.
  if (!cannot && !problems && nCv) cannot = true;
  if (!cannot && !problems && nErr) problems = true;
  const char* status = cannot ? "cannot verify" : problems ? "issues found" : "verified";

  std::string summary;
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
  o += ",\"issues\":[";
  for (std::size_t k = 0; k < issues.size(); ++k) {
    if (k) o += ',';
    writeIssue(o, issues[k]);
  }
  o += "],\"assumptions\":[";
  if (ctx.sim)
    for (std::size_t k = 0; k < ctx.sim->assumptions.size(); ++k) {
      if (k) o += ',';
      str(o, ctx.sim->assumptions[k]);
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

std::string runImpl(std::string_view machineJson, std::string_view jobJson, std::string_view program,
                    const std::vector<SubprogramFile>& files, BlobWriter& blob, RetimeState& keep) {
  std::vector<Issue> issues;
  RunContext ctx;
  // Display data is built from whatever the run got to (machine and fixtures even when the
  // interpreter stopped), just before rendering.
  SceneInput sceneIn;
  std::optional<Scene> scene;
  auto finish = [&]() {
    if (ctx.setup) {
      sceneIn.setup = ctx.setup;
      sceneIn.programs = ctx.programs;
      scene.emplace(Scene::build(sceneIn));
      ctx.scene = &*scene;
    }
    return render(issues, ctx, blob);
  };
  auto addInput = [&](std::string kind, std::string severity, std::string message) {
    Issue i;
    i.stage = Stage::kInput;
    i.kind = std::move(kind);
    i.severity = std::move(severity);
    i.message = std::move(message);
    issues.push_back(std::move(i));
  };
  auto addSim = [&](std::string kind, std::string severity, const std::string& prog, int line, std::string message) {
    Issue i;
    i.kind = std::move(kind);
    i.severity = std::move(severity);
    i.program = prog;
    i.line = line;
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
  const su::Setup setup{std::move(machine).value(), std::move(job).value()};
  ctx.setup = &setup;
  sceneIn.mainText = program;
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

  // 3. Pre-run checks over the setup and every program text that will run.
  const bool blockDelete = setup.machine.profile.blockDelete;
  su::ProgramUsage usage = su::scanProgramUsage(program, "", blockDelete);
  for (const auto& [n, text] : subTexts) su::mergeUsage(usage, su::scanProgramUsage(text, "O" + std::to_string(n), blockDelete));
  for (const su::Issue& i : su::prerunCheck(setup, usage)) {
    Issue x;
    x.stage = Stage::kPrerun;
    x.kind = su::issueKindName(i.kind);
    x.severity = su::severityName(i.severity);  // a pre-run warning still blocks "verified" (render)
    x.program = i.program;
    x.line = i.line;
    x.message = i.message;
    issues.push_back(std::move(x));
  }

  // 4. Simulation inputs and the interpreter.
  if (!subprogramsComplete) {
    addInput("not_simulated", "cannot_verify", "program not simulated: subprogram files are missing");
    return finish();
  }
  auto inputs = su::buildSimulationInputs(setup, subTexts);
  if (!inputs.ok()) {
    addInput("simulation_inputs", "cannot_verify", inputs.error().message);
    return finish();
  }
  sim::InterpOptions options = inputs.value().options;
  options.mainProgramName = "";  // main program motions and issues carry program ""
  const std::map<int, ToolAssembly>& assemblies = inputs.value().assemblies;
  sceneIn.assemblies = &assemblies;
  sceneIn.interpOptions = &options;
  progress(2, 0.0);
  auto interp = sim::interpret(program, options);
  if (!interp.ok()) {
    const Located at = locate(interp.error().message);
    addSim("interpreter", "cannot_verify", at.program, at.line, interp.error().message);
    return finish();
  }
  sceneIn.interp = &interp.value();
  ctx.programNumber = interp.value().programNumber;
  ctx.interpretedMotions = interp.value().motions.size();
  // Interpreter notes (InterpEvent kNote) are also in the warnings, as "<where>: <text>": list
  // those as info. Matched on program, line and text; anything else stays a warning.
  for (const std::string& w : interp.value().warnings) {
    const Located at = locate(w);
    const bool isNote = std::any_of(
        interp.value().events.begin(), interp.value().events.end(), [&](const sim::InterpEvent& e) {
          return e.kind == sim::EventKind::kNote && !e.text.empty() && e.program == at.program &&
                 e.line == at.line && at.line > 0 && w.size() >= e.text.size() + 2 &&
                 w.compare(w.size() - e.text.size() - 2, std::string::npos, ": " + e.text) == 0;
        });
    if (isNote) addSim("interpreter_note", "info", at.program, at.line, w);
    else addSim("interpreter_warning", "warning", at.program, at.line, w);
  }

  // V8 cycle-time estimate (estimate only; playback times).
  progress(3, 0.0);
  CycleTimeSetup cycleSetup = prepareCycleTime(setup, interp.value());
  const CycleTimeRun cycle = runCycleTime(interp.value().motions, cycleSetup);
  ctx.cycle = &cycle;
  sceneIn.cycleSetup = &cycleSetup;
  sceneIn.cycle = &cycle;

  // 5. V4 machine simulation.
  sm::MachineSimInput in;
  in.setup = &setup;
  in.assemblies = &assemblies;
  in.interp = &interp.value();
  in.interpOptions = &options;
  in.mainText = program;
  const sm::CollisionWorldFactory factory = [] { return adapters::makeFclCollisionWorld(); };
  sm::SimOptions simOptions;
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
  // The display (scene) takes V4's swept paths as they come instead of keeping them all in the
  // result (peak memory on long programs); hsim_scene.h, "Streaming". Same output either way.
  sceneIn.setup = &setup;
  sceneIn.programs = ctx.programs;
  if (streamSweptPaths()) {
    scene.emplace(Scene::begin(sceneIn));
    simOptions.sweptPathSink = [&scene](sm::SweptPath&& p) { scene->addSweptPath(p); };
  }
  progress(4, 0.0);
  auto simResult = sm::simulateOnMachine(in, factory, simOptions);
  std::optional<sm::MachineSimResult> simValue;
  if (!simResult.ok()) {
    addSim("simulation", "cannot_verify", "", 0, "machine simulation failed: " + simResult.error().message);
  } else {
    simValue = std::move(simResult).value();
    ctx.sim = &*simValue;
  }

  // 7. Display data, then the issues placed in it.
  progress(5, 0.0);
  sceneIn.progress = &stockProgress;
  sceneIn.sim = ctx.sim;   // the machine timeline is V4's swept paths
  if (scene) scene->finish();
  else scene.emplace(Scene::build(sceneIn));
  ctx.scene = &*scene;
  if (simValue) {
    for (const sm::Issue& s : simValue->issues) {
      Issue i;
      i.stage = Stage::kSimulation;
      i.kind = sm::issueKindName(s.kind);
      i.severity = sm::severityName(s.severity);
      i.program = s.program;
      i.line = s.line;
      i.message = s.message;
      i.sim = &s;
      i.place = scene->place(s);
      issues.push_back(std::move(i));
    }
  }
  progress(6, 0.0);
  std::string out = render(issues, ctx, blob);
  // Kept for hsim_retime (after render: the scene points into the interpreter result).
  keep.motions = std::move(interp.value().motions);
  keep.setup = std::move(cycleSetup);
  keep.valid = true;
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
