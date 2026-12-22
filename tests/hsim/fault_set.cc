// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "tests/hsim/fault_set.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdlib>
#include <set>
#include <tuple>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/verify/posted_program_check.h"
#include "engine/stock/heightmap/heightmap_stock.h"

namespace cam::hsim {
namespace {

namespace su = ::cam::sim::setup;

constexpr const char* kBase = "tests/hsim/";
constexpr double kStockResolution = 0.5;  // mm, height-map cell size for every case

Error bad(const std::string& where, const std::string& what) {
  return makeError(ErrorCode::kParse, where + ": " + what);
}

bool contains(const std::vector<std::string>& v, const std::string& s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

// Rejects members not in `allowed` so a misspelt key is an error, not an ignored field.
Status onlyKeys(const Json& o, const std::vector<std::string>& allowed, const std::string& where) {
  if (!o.isObject()) return bad(where, "expected an object");
  for (const auto& [k, v] : o.members)
    if (!contains(allowed, k)) return bad(where, "unknown key '" + k + "'");
  return Status::Ok();
}

Result<std::string> str(const Json& o, const char* key, const std::string& where, bool required = true) {
  const Json* v = o.find(key);
  if (!v) {
    if (required) return bad(where, std::string("missing '") + key + "'");
    return std::string();
  }
  if (!v->isString()) return bad(where, std::string("'") + key + "' must be a string");
  return v->string;
}

Result<double> num(const Json& o, const char* key, const std::string& where) {
  const Json* v = o.find(key);
  if (!v || !v->isNumber()) return bad(where, std::string("missing number '") + key + "'");
  return v->number;
}

Result<std::array<double, 3>> vec3(const Json& v, const std::string& where) {
  if (!v.isArray() || v.elements.size() != 3) return bad(where, "expected [x, y, z]");
  std::array<double, 3> out{};
  for (int i = 0; i < 3; ++i) {
    if (!v.elements[i].isNumber()) return bad(where, "expected numbers");
    out[i] = v.elements[i].number;
  }
  return out;
}

Result<int> intKey(const std::string& key, const std::string& where) {
  int v = 0;
  auto [p, ec] = std::from_chars(key.data(), key.data() + key.size(), v);
  if (ec != std::errc() || p != key.data() + key.size() || v < 0) return bad(where, "register '" + key + "' is not a number");
  return v;
}

Result<Expectation> expectation(const Json& o, const std::string& where, const std::string& programText,
                                bool allowSetupLine) {
  if (auto st = onlyKeys(o, {"kind", "line", "lineText", "messageContains", "bodies", "axis"}, where); !st.ok())
    return st.error();
  Expectation e;
  auto kind = str(o, "kind", where);
  if (!kind.ok()) return kind.error();
  e.kind = kind.value();
  if (!contains(kTodayKinds, e.kind) && !contains(kFutureKinds, e.kind))
    return bad(where, "unknown issue kind '" + e.kind + "'");
  auto line = num(o, "line", where);
  if (!line.ok()) return line.error();
  e.line = static_cast<int>(line.value());
  auto lt = str(o, "lineText", where, false), mc = str(o, "messageContains", where, false), ax = str(o, "axis", where, false);
  if (!lt.ok()) return lt.error();
  if (!mc.ok()) return mc.error();
  if (!ax.ok()) return ax.error();
  e.lineText = lt.value();
  e.messageContains = mc.value();
  e.axis = ax.value();
  if (const Json* b = o.find("bodies")) {
    if (!b->isArray()) return bad(where, "'bodies' must be an array");
    for (const Json& s : b->elements) {
      if (!s.isString()) return bad(where, "'bodies' must hold strings");
      e.bodies.push_back(s.string);
    }
  }
  // Line 0: a setup issue, allowed only where the caller says so (in `today`), without lineText.
  if (e.line == 0 && allowSetupLine) {
    if (!e.lineText.empty()) return bad(where, "line 0 (a setup issue) cannot have 'lineText'");
    return e;
  }
  // The stated line must exist and hold lineText, so edits that shift lines are caught.
  int n = 1;
  std::size_t start = 0;
  while (n < e.line && start != std::string::npos) {
    start = programText.find('\n', start);
    if (start != std::string::npos) ++start;
    ++n;
  }
  if (e.line < 1 || start == std::string::npos || start >= programText.size())
    return bad(where, "line " + std::to_string(e.line) + " is past the end of the program");
  const std::size_t end = programText.find('\n', start);
  const std::string text = programText.substr(start, end == std::string::npos ? std::string::npos : end - start);
  if (!e.lineText.empty() && text.find(e.lineText) == std::string::npos)
    return bad(where, "line " + std::to_string(e.line) + " is '" + text + "', expected it to contain '" + e.lineText + "'");
  return e;
}

Status cards(const Json& o, FaultCase& c, const std::string& where) {
  auto by = str(o, "detectedBy", where);
  if (!by.ok()) return by.error();
  c.detectedBy = by.value();
  const Json* needs = o.find("needs");
  if (!needs || !needs->isArray() || needs->elements.empty()) return bad(where, "missing 'needs'");
  for (const Json& n : needs->elements) {
    if (!n.isString() || !(contains(kKnownCards, n.string) || contains(kKnownCardParts, n.string)))
      return bad(where, "unknown card in 'needs'");
    c.needs.push_back(n.string);
  }
  if (!contains(kKnownCards, c.detectedBy)) return bad(where, "unknown card '" + c.detectedBy + "'");
  // detectedBy must be needed, as the whole card or as one of its parts ("V6" for "V6.subprograms").
  const bool needed = std::any_of(c.needs.begin(), c.needs.end(), [&](const std::string& n) {
    return n == c.detectedBy || n.rfind(c.detectedBy + ".", 0) == 0;
  });
  if (!needed) return bad(where, "'needs' must include 'detectedBy' (or a part of it)");
  return Status::Ok();
}

Result<std::vector<std::string>> needsList(const Json& o, const std::string& where, bool required) {
  std::vector<std::string> out;
  const Json* needs = o.find("needs");
  if (!needs) {
    if (required) return bad(where, "missing 'needs'");
    return out;
  }
  if (!needs->isArray() || needs->elements.empty()) return bad(where, "'needs' must be a non-empty array");
  for (const Json& n : needs->elements) {
    if (!n.isString() || !(contains(kKnownCards, n.string) || contains(kKnownCardParts, n.string)))
      return bad(where, "unknown card in 'needs'");
    out.push_back(n.string);
  }
  return out;
}

std::vector<std::string> missing(const std::vector<std::string>& needs) {
  std::vector<std::string> out;
  for (const auto& n : needs)
    if (!contains(kAvailableCards, n)) out.push_back(n);
  return out;
}

}  // namespace

bool FaultCase::available() const { return missingCards().empty(); }
std::vector<std::string> FaultCase::missingCards() const { return missing(needs); }
bool CleanCase::available() const { return missingCards().empty(); }
std::vector<std::string> CleanCase::missingCards() const { return missing(needs); }

Result<Manifest> loadManifest(const FileReader& readFile) {
  const std::string text = readFile(std::string(kBase) + "manifest.json");
  if (text.empty()) return makeError(ErrorCode::kNotFound, "cannot read tests/hsim/manifest.json");
  auto doc = parseJson(text);
  if (!doc.ok()) return doc.error();
  const Json& root = doc.value();
  if (auto st = onlyKeys(root, {"schema", "note", "machine", "faults", "clean"}, "manifest"); !st.ok()) return st.error();
  auto schema = str(root, "schema", "manifest");
  if (!schema.ok()) return schema.error();
  if (schema.value() != "hsim.faults/1") return bad("manifest", "unknown schema '" + schema.value() + "'");

  Manifest m;
  auto machine = str(root, "machine", "manifest");
  if (!machine.ok()) return machine.error();
  m.machine = machine.value();
  std::set<std::string> ids;
  const Json* faults = root.find("faults");
  if (!faults || !faults->isArray()) return bad("manifest", "missing 'faults'");
  for (const Json& f : faults->elements) {
    FaultCase c;
    auto id = str(f, "id", "manifest.faults");
    if (!id.ok()) return id.error();
    c.id = id.value();
    const std::string where = "manifest " + c.id;
    if (!ids.insert(c.id).second) return bad(where, "duplicate id");
    if (auto st = onlyKeys(f, {"id", "fault", "title", "program", "job", "machine", "overrides", "expect", "detectedBy",
                               "needs", "today", "notes"}, where);
        !st.ok())
      return st.error();
    auto fault = str(f, "fault", where), title = str(f, "title", where), prog = str(f, "program", where),
         job = str(f, "job", where), notes = str(f, "notes", where, false), mach = str(f, "machine", where, false);
    for (auto* r : {&fault, &title, &prog, &job, &notes, &mach})
      if (!r->ok()) return r->error();
    c.machine = mach.value();
    c.fault = fault.value();
    c.title = title.value();
    c.program = prog.value();
    c.job = job.value();
    c.notes = notes.value();
    c.programText = readFile(kBase + c.program);
    if (c.programText.empty()) return bad(where, "cannot read program " + c.program);
    if (auto st = cards(f, c, where); !st.ok()) return st.error();
    const Json* ex = f.find("expect");
    if (!ex) return bad(where, "missing 'expect'");
    auto e = expectation(*ex, where + ".expect", c.programText, false);
    if (!e.ok()) return e.error();
    c.expect = e.value();
    if (c.available() && !contains(kTodayKinds, c.expect.kind) && !kKindAliases.count(c.expect.kind))
      return bad(where, "available case expects '" + c.expect.kind + "', which today's pipeline cannot report");
    if (const Json* t = f.find("today")) {
      if (c.available()) return bad(where, "'today' is only for pending cases");
      auto te = expectation(*t, where + ".today", c.programText, true);
      if (!te.ok()) return te.error();
      if (!contains(kTodayKinds, te.value().kind)) return bad(where, "'today' must use a kind today's pipeline reports");
      c.today = te.value();
    }
    if (const Json* o = f.find("overrides")) {
      if (auto st = onlyKeys(*o, {"workOffsets", "lengthOffsets", "diameterOffsets"}, where + ".overrides"); !st.ok())
        return st.error();
      c.overrides = *o;
    }
    m.faults.push_back(std::move(c));
  }

  std::vector<std::pair<bool, std::size_t>> order;  // manifest order: (in m.clean, index)
  const Json* clean = root.find("clean");
  if (!clean || !clean->isArray()) return bad("manifest", "missing 'clean'");
  for (const Json& f : clean->elements) {
    CleanCase c;
    auto id = str(f, "id", "manifest.clean");
    if (!id.ok()) return id.error();
    c.id = id.value();
    const std::string where = "manifest " + c.id;
    if (!ids.insert(c.id).second) return bad(where, "duplicate id");
    if (auto st = onlyKeys(f, {"id", "title", "program", "job", "machine", "needs", "today", "notes"}, where); !st.ok())
      return st.error();
    auto title = str(f, "title", where), prog = str(f, "program", where), job = str(f, "job", where),
         mach = str(f, "machine", where, false), notes = str(f, "notes", where, false);
    for (auto* r : {&title, &prog, &job, &mach, &notes})
      if (!r->ok()) return r->error();
    c.title = title.value();
    c.program = prog.value();
    c.job = job.value();
    c.machine = mach.value();
    c.notes = notes.value();
    c.programText = readFile(kBase + c.program);
    if (c.programText.empty()) return bad(where, "cannot read program " + c.program);
    auto needs = needsList(f, where, false);
    if (!needs.ok()) return needs.error();
    c.needs = needs.value();
    if (const Json* t = f.find("today")) {
      if (c.available()) return bad(where, "'today' is only for pending clean cases (with 'needs' not yet available)");
      auto te = expectation(*t, where + ".today", c.programText, true);
      if (!te.ok()) return te.error();
      if (!contains(kTodayKinds, te.value().kind)) return bad(where, "'today' must use a kind today's pipeline reports");
      c.today = te.value();
    }
    if (!c.available() && c.notes.empty()) return bad(where, "a pending clean case must say why in 'notes'");
    // Verifiable today on the manifest's machine -> m.clean (the contract existing consumers use).
    const bool main = c.machine.empty() && c.available();
    std::vector<CleanCase>& into = main ? m.clean : m.cleanOther;
    order.push_back({main, into.size()});
    into.push_back(std::move(c));
  }
  m.cleanOrder_ = std::move(order);
  return m;
}

std::vector<const CleanCase*> Manifest::allClean() const {
  std::vector<const CleanCase*> out;
  for (const auto& [main, i] : cleanOrder_) out.push_back(main ? &clean[i] : &cleanOther[i]);
  return out;
}

Result<su::Setup> loadSetup(const FileReader& readFile, const std::string& machinePath, const std::string& jobPath) {
  const std::string machineText = readFile(machinePath);
  if (machineText.empty()) return makeError(ErrorCode::kNotFound, "cannot read machine file " + machinePath);
  const std::string jobText = readFile(jobPath);
  if (jobText.empty()) return makeError(ErrorCode::kNotFound, "cannot read job file " + jobPath);
  auto machine = su::parseMachineFile(machineText);
  if (!machine.ok()) return makeError(machine.error().code, machinePath + ": " + machine.error().message);
  auto job = su::parseJobFile(jobText);
  if (!job.ok()) return makeError(job.error().code, jobPath + ": " + job.error().message);
  return su::Setup{std::move(machine).value(), std::move(job).value()};
}

Result<su::Setup> loadSetupForCase(const FileReader& readFile, const Manifest& m, const CleanCase& c) {
  return loadSetup(readFile, c.machine.empty() ? m.machine : c.machine, c.job);
}

Result<su::Setup> loadSetupForCase(const FileReader& readFile, const Manifest& m, const FaultCase& c) {
  auto s = loadSetup(readFile, c.machine.empty() ? m.machine : c.machine, c.job);
  if (!s.ok()) return s.error();
  su::Setup out = std::move(s).value();
  const std::string where = "manifest " + c.id + ".overrides";
  if (const Json* w = c.overrides.find("workOffsets")) {
    if (!w->isObject()) return bad(where, "workOffsets must be an object of code -> [x, y, z]");
    for (const auto& [code, v] : w->members) {
      auto it = std::find_if(out.job.workOffsets.begin(), out.job.workOffsets.end(),
                             [&](const su::WorkOffset& o) { return o.code == code; });
      if (it == out.job.workOffsets.end()) return bad(where, "override of " + code + ", which the job does not define");
      auto p = vec3(v, where + "." + code);
      if (!p.ok()) return p.error();
      it->value = {p.value()[0], p.value()[1], p.value()[2]};
    }
  }
  for (const char* key : {"lengthOffsets", "diameterOffsets"}) {
    const Json* r = c.overrides.find(key);
    if (!r) continue;
    if (!r->isObject()) return bad(where, std::string(key) + " must be an object of register -> value");
    auto& table = std::string(key) == "lengthOffsets" ? out.job.lengthOffsets : out.job.diameterOffsets;
    for (const auto& [k, v] : r->members) {
      auto n = intKey(k, where);
      if (!n.ok()) return n.error();
      if (!v.isNumber()) return bad(where, "register " + k + " must be a number");
      auto it = table.find(n.value());
      if (it == table.end()) return bad(where, "override of register " + k + ", which the job does not define");
      it->second.geometry = v.number;  // as typed on the offset page; wear kept
    }
  }
  return out;
}

std::vector<Finding> runToday(std::string_view program, const su::Setup& setup) {
  std::vector<Finding> out;
  auto lineOf = [](const std::string& msg) {
    // Interpreter and check errors in the main program start with "line N: ".
    if (msg.rfind("line ", 0) != 0) return 0;
    return std::atoi(msg.c_str() + 5);
  };
  auto finish = [&out]() {
    std::stable_sort(out.begin(), out.end(), [](const Finding& a, const Finding& b) {
      return std::tie(a.line, a.kind) < std::tie(b.line, b.kind);
    });
    return out;
  };

  // V7 pre-run checks. The fault and clean programs call no subprograms from the job.
  const su::ProgramUsage usage = su::scanProgramUsage(program, "", setup.machine.profile.blockDelete);
  for (const su::Issue& i : su::prerunCheck(setup, usage)) out.push_back({su::issueKindName(i.kind), i.line, i.message});

  // V1/V6 interpreter with the V7 simulation inputs.
  auto inputs = su::buildSimulationInputs(setup, {});
  if (!inputs.ok()) {
    out.push_back({"cannot_verify", 0, "simulation inputs: " + inputs.error().message});
    return finish();
  }
  const sim::InterpOptions& options = inputs.value().options;
  sim::InterpFailure failure;
  auto interp = sim::interpret(program, options, &failure);
  if (!interp.ok()) {
    const std::string& msg = interp.error().message;
    out.push_back({interpRefusalKind(failure.kind, msg), lineOf(msg), msg});
    return finish();
  }
  stock::HeightMapStock stockModel(kStockResolution);
  auto base = stockModel.createBox(setup.job.stock);
  if (!base.ok()) {
    out.push_back({"cannot_verify", 0, "stock: " + base.error().message});
    return finish();
  }
  const std::map<int, ToolAssembly>& assemblies = inputs.value().assemblies;
  const sim::ToolLookup lookup = [&assemblies](int t) -> std::optional<ToolAssembly> {
    auto it = assemblies.find(t);
    if (it == assemblies.end()) return std::nullopt;
    return it->second;
  };
  auto check = sim::checkPostedProgram(program, stockModel, base.value(), lookup, options);
  if (!check.ok()) {
    out.push_back({"cannot_verify", lineOf(check.error().message), check.error().message});
    return finish();
  }
  for (const sim::ProgramIssue& i : check.value().issues) {
    std::string kind;
    switch (i.kind) {
      case sim::ProgramIssue::Kind::kRapidIntoStock: kind = "rapid_into_stock"; break;
      case sim::ProgramIssue::Kind::kHolderCollision: kind = "holder_contact"; break;
      case sim::ProgramIssue::Kind::kUnknownTool: kind = "unknown_tool"; break;
      case sim::ProgramIssue::Kind::kUnsimulated: kind = "cannot_verify"; break;
    }
    out.push_back({kind, i.line, i.message});
  }
  return finish();
}

std::string interpRefusalKind(sim::RefusalKind kind, const std::string& message) {
  using K = sim::RefusalKind;
  switch (kind) {
    case K::kSubprogramNotFound: return "subprogram_not_found";
    case K::kArcPlaneWords: return "arc_plane_words";
    case K::kUnitsMismatch: return "units_mismatch";
    case K::kCannotVerify:
      // The only text match left (no RefusalKind for it yet): G43 with no H word is the
      // missing_length_offset fault (F09).
      if (message.find("G43 without an H word") != std::string::npos) return "missing_length_offset";
      return "cannot_verify";
    case K::kNeedsMachineSetting:
    case K::kNotEnabled:
    case K::kUnknownPosition: return "cannot_verify";
    case K::kNone:
    case K::kSyntax:
    case K::kUnsupportedWord:
    case K::kUnsupportedCode:
    case K::kUnusedWord:
    case K::kControlAlarm:
    case K::kArcGeometry:
    case K::kCutterComp:
    case K::kSubprogramFlow:
    case K::kRunawayProgram: return "program_error";
  }
  return "program_error";
}

bool matches(const std::vector<Finding>& findings, const Expectation& e) {
  auto alias = kKindAliases.find(e.kind);
  for (const Finding& f : findings)
    if ((f.kind == e.kind || (alias != kKindAliases.end() && f.kind == alias->second)) && f.line == e.line &&
        (e.messageContains.empty() || f.message.find(e.messageContains) != std::string::npos))
      return true;
  return false;
}

std::string describe(const std::vector<Finding>& findings) {
  if (findings.empty()) return "no issues";
  std::string s;
  for (std::size_t i = 0; i < findings.size(); ++i) {
    if (i == 3) {
      s += "; ... " + std::to_string(findings.size() - 3) + " more";
      break;
    }
    if (i) s += "; ";
    s += findings[i].kind + " at line " + std::to_string(findings[i].line) + " (" + findings[i].message + ")";
  }
  return s;
}

}  // namespace cam::hsim
