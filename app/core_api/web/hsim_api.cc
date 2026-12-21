// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API implementation. Safety-critical: this file decides what the browser shows as
// "verified". Every rule below fails closed; read hsim_api.h for the contract.
//
// Pipeline:
//   1. read the V7 machine and job files (strict readers, engine/sim/setup)
//   2. match the loaded subprogram files to the job's list
//   3. V7 pre-run checks over the setup and the T/H/D/work offset words of every program text
//   4. V7 simulation inputs -> V1/V6 interpreter (motions for the backplot)
//   5. fail-closed checks the engine does not do yet (setup work offset only, tool length
//      compensation, positions the program has not established, memory budget)
//   6. V3 checkPostedProgram on a V2 height map
//   7. status: any pre-run issue or anything not modelled -> "cannot verify"
#include "app/core_api/web/hsim_api.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/sim/verify/posted_program_check.h"
#include "engine/stock/heightmap/heightmap_stock.h"

namespace cam::hsim {
namespace {

namespace su = ::cam::sim::setup;

enum class Stage { kInput, kPrerun, kSimulation };
enum class Severity { kError, kCannotVerify, kWarning };

struct Issue {
  Stage stage = Stage::kSimulation;
  std::string kind;
  Severity severity = Severity::kCannotVerify;
  std::string program;  // "" = main program (or not tied to a program)
  int line = 0;
  std::string message;
};

// Machine and model rules the result depends on. Shown next to the status so the machinist
// knows what "verified" covers in this version.
constexpr const char* kAssumptions[] = {
    "M06 and G28 Z leave the spindle at machine Z home (tool-change height), above all stock.",
    "Z values are tool tips: every Z move must run under G43 with H equal to the tool in the spindle "
    "(checked); the H register value itself is checked only against machine Z travel at program Z0.",
    "Checked against the stock box only: fixtures in the job, machine travel during motion, the spindle "
    "nose and other machine bodies are not checked yet (V4).",
    "Holder modelled as a cylinder starting at the stickout; shank and flute length are not checked "
    "separately yet.",
    "Only the job's setup work offset is modelled; a program that uses another work offset cannot be "
    "verified.",
    "Programs that call subprograms (M97/M98) cannot be verified yet: tool length compensation is not "
    "tracked through the calls.",
    "Controller settings (block delete, G73/G83 clearances, arc tolerance, Setting 40, cutter comp "
    "start-up) come from the machine file's controller profile.",
    "Height-map stock with 0.5 mm cells.",
};

// Height-map cell size (mm). Fixed in this version; listed in kAssumptions.
constexpr double kResolution = 0.5;
// Maximum bytes of height-map snapshots the V2 stock may hold (it keeps one per motion).
constexpr double kStockBudgetBytes = 1.0e9;

bool known(double v) { return !std::isnan(v); }
bool known(Vec3 v) { return known(v.x) && known(v.y) && known(v.z); }
bool same(double a, double b) { return (std::isnan(a) && std::isnan(b)) || a == b; }
bool same(Vec3 a, Vec3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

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

// ---- Lexical modal scan (tool length compensation), mirroring the V1 parser's word rules ----

struct LineModal {
  bool lengthComp = false;  // G43 active after this line
  int h = -1;               // H register in effect (-1: none)
  bool hasZ = false;        // the line has a Z word
};

struct ModalScan {
  std::vector<LineModal> lines;  // index = 1-based line
  int firstCallLine = 0;         // first active line with M97 or M98 (0: none)
};

// Per-line state in file order. Only meaningful for a program V1 accepted (well-formed words) and
// only without M97/M98 calls (file order is then execution order up to the end of the program).
ModalScan scanModal(std::string_view program, bool blockDelete) {
  ModalScan out;
  out.lines.resize(1);
  LineModal state;
  std::size_t start = 0;
  int lineNo = 0;
  while (start <= program.size()) {
    std::size_t end = program.find('\n', start);
    if (end == std::string_view::npos) end = program.size();
    ++lineNo;
    std::string_view raw = program.substr(start, end - start);
    std::string s;
    int paren = 0;
    for (char c : raw) {
      if (c == '(') { ++paren; continue; }
      if (c == ')') { --paren; continue; }
      if (paren) continue;
      if (c == ';') break;
      s += c;
    }
    std::size_t i = s.find_first_not_of(" \t\r");
    LineModal line = state;
    line.hasZ = false;
    const bool deleted = i != std::string::npos && s[i] == '/' && blockDelete;
    const bool percent = i != std::string::npos && s[i] == '%';
    if (!deleted && !percent) {
      for (std::size_t k = 0; k < s.size(); ++k) {
        const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[k])));
        if (ch != 'G' && ch != 'H' && ch != 'Z' && ch != 'M') continue;
        std::size_t j = k + 1;
        while (j < s.size() && s[j] == ' ') ++j;
        std::size_t e = j;
        while (e < s.size() && (std::isdigit(static_cast<unsigned char>(s[e])) || s[e] == '.' || s[e] == '+' ||
                                s[e] == '-'))
          ++e;
        const double v = std::atof(std::string(s.substr(j, e - j)).c_str());
        if (ch == 'Z') line.hasZ = true;
        if (ch == 'H') line.h = static_cast<int>(std::lround(v));
        if (ch == 'M') {
          const long m = std::lround(v);
          if ((m == 97 || m == 98) && out.firstCallLine == 0) out.firstCallLine = lineNo;
        }
        if (ch == 'G') {
          const long g = std::lround(v * 10);
          if (g == 430) line.lengthComp = true;
          if (g == 490) { line.lengthComp = false; line.h = -1; }
        }
      }
    }
    state = line;
    out.lines.push_back(line);
    if (end == program.size()) break;
    start = end + 1;
  }
  return out;
}

const LineModal& modalAt(const ModalScan& scan, int line) {
  static const LineModal kNone;
  return line > 0 && static_cast<std::size_t>(line) < scan.lines.size() ? scan.lines[line] : kNone;
}

// ---- JSON writing (deterministic) ----

void num(std::string& o, double v) {
  if (!std::isfinite(v)) { o += "null"; return; }
  if (v == 0.0) v = 0.0;  // no "-0"
  char buf[32];
  auto [p, ec] = std::to_chars(buf, buf + sizeof buf, v);
  o.append(buf, ec == std::errc() ? p : buf);
}

void str(std::string& o, std::string_view s) {
  o += '"';
  for (char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof buf, "\\u%04x", c);
          o += buf;
        } else {
          o += c;
        }
    }
  }
  o += '"';
}

void vec(std::string& o, Vec3 v) {
  o += '[';
  num(o, v.x); o += ','; num(o, v.y); o += ','; num(o, v.z);
  o += ']';
}

const char* severityName(Severity s) {
  switch (s) {
    case Severity::kError: return "error";
    case Severity::kCannotVerify: return "cannot_verify";
    case Severity::kWarning: return "warning";
  }
  return "cannot_verify";
}

const char* stageName(Stage s) {
  switch (s) {
    case Stage::kInput: return "input";
    case Stage::kPrerun: return "prerun";
    case Stage::kSimulation: return "simulation";
  }
  return "input";
}

int kindCode(sim::MotionKind k) {
  switch (k) {
    case sim::MotionKind::kRapid: return 0;
    case sim::MotionKind::kLinear: return 1;
    case sim::MotionKind::kArc: return 2;
    case sim::MotionKind::kHome: return 3;
  }
  return 0;
}

int planeCode(Plane p) { return p == Plane::kXY ? 0 : p == Plane::kXZ ? 1 : 2; }

struct RunContext {
  const su::Setup* setup = nullptr;           // both files read
  std::vector<std::string> programs{""};      // "" main, then "O<n>" in O-number order
  std::string programNumber;
};

std::string render(const std::vector<sim::Motion>& motions, std::vector<Issue> issues, const RunContext& ctx,
                   std::size_t simulated) {
  std::stable_sort(issues.begin(), issues.end(), [](const Issue& a, const Issue& b) {
    return std::tie(a.stage, a.program, a.line) < std::tie(b.stage, b.program, b.line);
  });
  bool cannot = false, problems = false;
  std::size_t nErr = 0, nCv = 0, nWarn = 0, nPre = 0;
  for (const Issue& i : issues) {
    if (i.stage == Stage::kPrerun) ++nPre;
    // Fail closed: a pre-run issue means the setup or the program's offsets are wrong, so the
    // simulation below did not run on a trustworthy setup. An input error is not a check at all.
    if (i.severity == Severity::kCannotVerify || i.stage == Stage::kPrerun ||
        (i.stage == Stage::kInput && i.severity == Severity::kError))
      cannot = true;
    if (i.severity == Severity::kCannotVerify) ++nCv;
    else { problems = true; (i.severity == Severity::kError ? nErr : nWarn)++; }
  }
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
    summary += "pre-run checks passed; every motion modelled; no stock or holder contact found (see assumptions)";
  }

  std::map<std::string, int> programIndex;
  for (std::size_t k = 0; k < ctx.programs.size(); ++k) programIndex[ctx.programs[k]] = static_cast<int>(k);

  std::string o;
  o.reserve(512 + motions.size() * 100);
  o += "{\"apiVersion\":";
  o += std::to_string(HSIM_API_VERSION);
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
  o += "],\"motionCount\":" + std::to_string(motions.size());
  o += ",\"simulatedMotions\":" + std::to_string(simulated);
  o += ",\"motionFields\":[\"kind\",\"line\",\"tool\",\"feed\",\"x0\",\"y0\",\"z0\",\"x1\",\"y1\",\"z1\","
       "\"cx\",\"cy\",\"cz\",\"plane\",\"ccw\",\"cycle\",\"program\"],\"motions\":[";
  for (std::size_t k = 0; k < motions.size(); ++k) {
    const sim::Motion& m = motions[k];
    if (k) o += ',';
    o += '[';
    o += std::to_string(kindCode(m.kind)) + ',' + std::to_string(m.line) + ',' + std::to_string(m.tool) + ',';
    num(o, m.feed);
    for (Vec3 v : {m.from, m.to}) {
      o += ','; num(o, v.x); o += ','; num(o, v.y); o += ','; num(o, v.z);
    }
    const bool arc = m.kind == sim::MotionKind::kArc;
    for (double c : {m.center.x, m.center.y, m.center.z}) {
      o += ',';
      if (arc) num(o, c); else o += "null";
    }
    o += ',' + std::to_string(planeCode(m.plane)) + ',' + (m.ccw ? "1" : "0") + ',' + (m.fromCycle ? "1" : "0");
    auto pi = programIndex.find(m.program);
    o += ',';
    if (pi != programIndex.end()) o += std::to_string(pi->second); else o += "null";
    o += ']';
  }
  o += "],\"issues\":[";
  for (std::size_t k = 0; k < issues.size(); ++k) {
    const Issue& i = issues[k];
    if (k) o += ',';
    o += "{\"stage\":";
    str(o, stageName(i.stage));
    o += ",\"kind\":";
    str(o, i.kind);
    o += ",\"severity\":";
    str(o, severityName(i.severity));
    o += ",\"program\":";
    str(o, i.program);
    o += ",\"line\":" + std::to_string(i.line) + ",\"message\":";
    str(o, i.message);
    o += '}';
  }
  o += "],\"assumptions\":[";
  for (std::size_t k = 0; k < std::size(kAssumptions); ++k) {
    if (k) o += ',';
    str(o, kAssumptions[k]);
  }
  o += ']';
  if (ctx.setup) {
    const su::MachineFile& mf = ctx.setup->machine;
    const su::JobFile& job = ctx.setup->job;
    o += ",\"setup\":{\"machineId\":";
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
    o += "]},\"stock\":{\"min\":";
    vec(o, job.stock.min);
    o += ",\"max\":";
    vec(o, job.stock.max);
    o += '}';
  }
  o += '}';
  return o;
}

struct SubprogramFile {
  std::string name;
  std::string_view text;
};

std::string runImpl(std::string_view machineJson, std::string_view jobJson, std::string_view program,
                    const std::vector<SubprogramFile>& files) {
  std::vector<Issue> issues;
  RunContext ctx;
  auto addInput = [&](std::string kind, Severity s, std::string message) {
    issues.push_back({Stage::kInput, std::move(kind), s, "", 0, std::move(message)});
  };

  // 1. Setup files.
  auto machine = su::parseMachineFile(machineJson);
  auto job = su::parseJobFile(jobJson);
  if (!machine.ok()) addInput("machine_file", Severity::kCannotVerify, machine.error().message);
  if (!job.ok()) addInput("job_file", Severity::kCannotVerify, job.error().message);
  if (!machine.ok() || !job.ok()) return render({}, issues, ctx, 0);
  const su::Setup setup{std::move(machine).value(), std::move(job).value()};
  ctx.setup = &setup;
  for (const su::BodySpec& b : setup.machine.bodies)
    if (b.shape.kind == su::ShapeKind::kStl)
      addInput("stl_not_supported", Severity::kCannotVerify,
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
      addInput("subprogram_missing", Severity::kCannotVerify, label + " is listed in the job but its file was not opened");
      subprogramsComplete = false;
    } else if (hits.size() > 1) {
      addInput("subprogram_ambiguous", Severity::kCannotVerify,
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
      addInput("subprogram_not_in_job", Severity::kWarning,
               "file " + baseName(files[k].name) + " was opened but the job does not list it; not used");
  for (const auto& [n, text] : subTexts) ctx.programs.push_back("O" + std::to_string(n));

  // 3. Pre-run checks over the setup and every program text that will run.
  const bool blockDelete = setup.machine.profile.blockDelete;
  su::ProgramUsage usage = su::scanProgramUsage(program, "", blockDelete);
  for (const auto& [n, text] : subTexts) su::mergeUsage(usage, su::scanProgramUsage(text, "O" + std::to_string(n), blockDelete));
  for (const su::Issue& i : su::prerunCheck(setup, usage))
    issues.push_back({Stage::kPrerun, su::issueKindName(i.kind),
                      i.severity == su::Severity::kError ? Severity::kError : Severity::kCannotVerify, i.program, i.line,
                      i.message});

  // 4. Simulation inputs and the interpreter.
  if (!subprogramsComplete) {
    addInput("not_simulated", Severity::kCannotVerify, "program not simulated: subprogram files are missing");
    return render({}, issues, ctx, 0);
  }
  auto inputs = su::buildSimulationInputs(setup, subTexts);
  if (!inputs.ok()) {
    addInput("simulation_inputs", Severity::kCannotVerify, inputs.error().message);
    return render({}, issues, ctx, 0);
  }
  const sim::InterpOptions& options = inputs.value().options;
  const std::map<int, ToolAssembly>& assemblies = inputs.value().assemblies;
  auto interp = sim::interpret(program, options);
  if (!interp.ok()) {
    const Located at = locate(interp.error().message);
    issues.push_back({Stage::kSimulation, "interpreter", Severity::kCannotVerify, at.program, at.line,
                      interp.error().message});
    return render({}, issues, ctx, 0);
  }
  ctx.programNumber = interp.value().programNumber;
  const auto& motions = interp.value().motions;
  auto addSim = [&](std::string kind, Severity s, const std::string& prog, int line, std::string message) {
    issues.push_back({Stage::kSimulation, std::move(kind), s, prog, line, std::move(message)});
  };
  for (const std::string& w : interp.value().warnings) addSim("interpreter_warning", Severity::kWarning, "", 0, w);
  if (motions.empty()) addSim("empty", Severity::kCannotVerify, "", 0, "program has no motion");

  // 5. Fail-closed checks. `modelled` counts motions this layer accounts for itself (returns home,
  // zero-length G28 intermediate points, rapids proven clear above the stock); V3 counts the rest.
  const ModalScan mainScan = scanModal(program, blockDelete);
  std::map<std::string, ModalScan> subScans;
  for (const auto& [n, text] : subTexts) subScans["O" + std::to_string(n)] = scanModal(text, blockDelete);
  const bool callsSubprograms =
      mainScan.firstCallLine > 0 ||
      std::any_of(motions.begin(), motions.end(), [](const sim::Motion& m) { return !m.program.empty(); });
  if (callsSubprograms)
    addSim("length_comp", Severity::kCannotVerify, "", mainScan.firstCallLine,
           "M97/M98 call: tool length compensation (G43 H) is not tracked through subprogram calls in this "
           "version, so tool tip heights after the call cannot be checked");

  const std::string& setupWcs = setup.job.setupWcs;
  const Box3& stockBox = setup.job.stock;
  std::size_t modelled = 0;
  bool wcsMismatch = false;
  bool homeZ = false;  // Z is at machine home (after M06 or G28 Z) and not yet re-established
  int prevTool = 0;
  std::pair<std::string, int> lastWcs{"", -1}, lastComp{"", -1}, lastPos{"", -1};
  for (std::size_t k = 0; k < motions.size(); ++k) {
    const sim::Motion& m = motions[k];
    const std::pair<std::string, int> at{m.program, m.line};
    const ModalScan* scan = m.program.empty() ? &mainScan : nullptr;
    if (!scan) {
      auto it = subScans.find(m.program);
      if (it != subScans.end()) scan = &it->second;
    }
    const LineModal lm = scan ? modalAt(*scan, m.line) : LineModal{};
    if (m.tool != prevTool) {
      if (!known(m.from.z)) homeZ = true;  // M06 sent Z to tool-change height
      prevTool = m.tool;
    }
    if (m.wcs != setupWcs) {
      wcsMismatch = true;
      if (at != lastWcs)
        addSim("work_offset", Severity::kCannotVerify, m.program, m.line,
               "program uses " + m.wcs + " but the stock and fixtures are given in the setup work offset " + setupWcs +
                   "; other work offsets are not modelled yet");
      lastWcs = at;
    }
    if (m.kind == sim::MotionKind::kHome) {
      if (!known(m.to.z)) homeZ = true;
      ++modelled;
      continue;
    }
    // Any motion with an established Z must run under G43 with the H of the active tool. Checked
    // lexically on the main program only when it calls no subprogram (see above otherwise).
    const bool zKnown = known(m.from.z) || known(m.to.z);
    if (!callsSubprograms && zKnown && at != lastComp) {
      if (!lm.lengthComp) {
        addSim("length_comp", Severity::kCannotVerify, m.program, m.line,
               "Z motion without tool length compensation (G43 H..): tip position unknown");
        lastComp = at;
      } else if (lm.h != m.tool) {
        addSim("length_comp", Severity::kCannotVerify, m.program, m.line,
               "length offset H" + std::to_string(lm.h) + " used with tool T" + std::to_string(m.tool));
        lastComp = at;
      }
    }
    if (known(m.from) && known(m.to)) continue;  // V3 checks it
    if (m.kind != sim::MotionKind::kRapid) continue;  // V3 reports feed moves at unknown positions
    // G28 intermediate point that is the current position (G28 G91 Z0): no motion.
    const bool g28Via = k + 1 < motions.size() && motions[k + 1].kind == sim::MotionKind::kHome &&
                        motions[k + 1].line == m.line && motions[k + 1].program == m.program && same(m.from, m.to);
    bool clear = g28Via;
    if (!g28Via) {
      clear = true;
      for (double z : {m.from.z, m.to.z}) {
        if (known(z)) clear = clear && z >= stockBox.max.z;  // tip above the stock box: tool clear of it
        else clear = clear && homeZ;
      }
      if (!known(m.to.z) && lm.hasZ) clear = false;  // incremental Z from an unknown height
      if (!scan) clear = false;
    }
    if (clear) {
      ++modelled;
    } else if (at != lastPos) {
      addSim("unknown_position", Severity::kCannotVerify, m.program, m.line,
             "rapid from or to a position the program has not established (add a tool change or G28 G91 Z0 "
             "first, and a G43 Z move above the stock)");
      lastPos = at;
    }
    if (known(m.to.z)) homeZ = false;
  }

  // V2 keeps one height-map snapshot per motion; refuse rather than run out of memory mid-check.
  const double cells = std::ceil((stockBox.max.x - stockBox.min.x) / kResolution) *
                       std::ceil((stockBox.max.y - stockBox.min.y) / kResolution);
  const double bytes = cells * sizeof(double) * (static_cast<double>(motions.size()) + 2.0);
  const bool overBudget = bytes > kStockBudgetBytes;
  if (overBudget)
    addSim("too_large", Severity::kCannotVerify, "", 0,
           "program and stock too large for the height-map model in this version (" +
               std::to_string(static_cast<long long>(bytes / 1e6)) + " MB needed)");

  // 6. V3 over the V2 height map.
  std::size_t simulated = 0;
  if (!wcsMismatch && !overBudget && !motions.empty()) {
    stock::HeightMapStock stockModel(kResolution);
    auto base = stockModel.createBox(stockBox);
    if (!base.ok()) {
      addSim("stock", Severity::kCannotVerify, "", 0, base.error().message);
    } else {
      auto lookup = [&assemblies](int t) -> std::optional<ToolAssembly> {
        auto it = assemblies.find(t);
        if (it == assemblies.end()) return std::nullopt;
        return it->second;
      };
      // V3 reports lines without the program they belong to; recover it from the motions when
      // only one program has motions on that line.
      auto programOfLine = [&motions](int line) {
        std::set<std::string> progs;
        for (const sim::Motion& m : motions)
          if (m.line == line) progs.insert(m.program);
        return progs.size() == 1 ? *progs.begin() : std::string(progs.empty() ? "" : "?");
      };
      auto check = sim::checkPostedProgram(program, stockModel, base.value(), lookup, options);
      if (!check.ok()) {
        const Located at = locate(check.error().message);
        addSim("simulation", Severity::kCannotVerify, at.line ? programOfLine(at.line) : "", at.line,
               check.error().message);
      } else {
        simulated = check.value().simulatedMotions;
        for (const auto& i : check.value().issues) {
          const std::string prog = programOfLine(i.line);
          switch (i.kind) {
            case sim::ProgramIssue::Kind::kRapidIntoStock:
              addSim("rapid_into_stock", Severity::kError, prog, i.line, i.message); break;
            case sim::ProgramIssue::Kind::kHolderCollision:
              addSim("holder_contact", Severity::kError, prog, i.line, i.message); break;
            case sim::ProgramIssue::Kind::kUnknownTool:
              addSim("unknown_tool", Severity::kCannotVerify, prog, i.line, i.message); break;
            case sim::ProgramIssue::Kind::kUnsimulated:
              addSim("unsimulated", Severity::kCannotVerify, prog, i.line, i.message); break;
          }
        }
        // Invariant: every motion was modelled by V3 or above. Anything else is a bug: fail closed.
        const bool anyCannot = std::any_of(issues.begin(), issues.end(),
                                           [](const Issue& i) { return i.severity == Severity::kCannotVerify; });
        if (!anyCannot && simulated + modelled != motions.size())
          addSim("internal", Severity::kCannotVerify, "", 0,
                 "internal: " + std::to_string(motions.size() - std::min(motions.size(), simulated + modelled)) +
                     " motion(s) not accounted for");
      }
    }
  }
  return render(motions, issues, ctx, simulated);
}

std::string& resultStore() {
  static std::string s;
  return s;
}

std::string failure(const char* kind, const char* message) {
  std::string o = "{\"apiVersion\":" + std::to_string(HSIM_API_VERSION) +
                  ",\"status\":\"cannot verify\",\"summary\":";
  str(o, message);
  o += ",\"programs\":[\"\"],\"motions\":[],\"issues\":[{\"stage\":\"input\",\"kind\":";
  str(o, kind);
  o += ",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":0,\"message\":";
  str(o, message);
  o += "}],\"assumptions\":[]}";
  return o;
}

}  // namespace
}  // namespace cam::hsim

extern "C" {

int32_t hsim_api_version(void) { return HSIM_API_VERSION; }

const char* hsim_run(const char* machine_json, const char* job_json, const char* program,
                     int32_t subprogram_count, const char* const* subprogram_names,
                     const char* const* subprogram_texts) {
  std::string& out = cam::hsim::resultStore();
  if (!machine_json || !job_json || !program) {
    out = cam::hsim::failure("input", "missing machine file, job file, or program");
    return out.c_str();
  }
  std::vector<cam::hsim::SubprogramFile> files;
  if (subprogram_count < 0 || (subprogram_count > 0 && (!subprogram_names || !subprogram_texts))) {
    out = cam::hsim::failure("input", "bad subprogram file list");
    return out.c_str();
  }
  for (int32_t k = 0; k < subprogram_count; ++k) {
    if (!subprogram_names[k] || !subprogram_texts[k]) {
      out = cam::hsim::failure("input", "bad subprogram file list");
      return out.c_str();
    }
    files.push_back({subprogram_names[k], subprogram_texts[k]});
  }
#if defined(__cpp_exceptions)
  try {
    out = cam::hsim::runImpl(machine_json, job_json, program, files);
  } catch (...) {
    out = cam::hsim::failure("internal", "internal error");
  }
#else
  // Built without exceptions (a WebAssembly build without the wasm_exceptions feature): a failure
  // such as out-of-memory aborts the module, and the worker reports the abort as "cannot verify".
  out = cam::hsim::runImpl(machine_json, job_json, program, files);
#endif
  return out.c_str();
}

void hsim_release(void) {
  std::string().swap(cam::hsim::resultStore());
}

}  // extern "C"
