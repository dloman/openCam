// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "tests/hsim/fault_set.h"

#include <algorithm>
#include <charconv>
#include <cstdlib>
#include <set>
#include <tuple>

#include "engine/sim/verify/posted_program_check.h"
#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/types/units.h"

namespace cam::hsim {
namespace {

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

Result<Box3> box(const Json& o, const std::string& where) {
  const Json* lo = o.find("min");
  const Json* hi = o.find("max");
  if (!lo || !hi) return bad(where, "box needs 'min' and 'max'");
  auto a = vec3(*lo, where + ".min");
  if (!a.ok()) return a.error();
  auto b = vec3(*hi, where + ".max");
  if (!b.ok()) return b.error();
  Box3 out{{a.value()[0], a.value()[1], a.value()[2]}, {b.value()[0], b.value()[1], b.value()[2]}};
  if (!(out.min.x < out.max.x && out.min.y < out.max.y && out.min.z < out.max.z))
    return bad(where, "box min must be below max on every axis");
  return out;
}

Result<int> intKey(const std::string& key, const std::string& where) {
  int v = 0;
  auto [p, ec] = std::from_chars(key.data(), key.data() + key.size(), v);
  if (ec != std::errc() || p != key.data() + key.size() || v < 0) return bad(where, "register '" + key + "' is not a number");
  return v;
}

Status registers(const Json& o, std::map<int, double>& out, const std::string& where) {
  if (!o.isObject()) return bad(where, "expected an object of register -> value");
  for (const auto& [k, v] : o.members) {
    auto n = intKey(k, where);
    if (!n.ok()) return n.error();
    if (!v.isNumber()) return bad(where, "register " + k + " must be a number");
    out[n.value()] = v.number;
  }
  return Status::Ok();
}

Status workOffsets(const Json& o, std::map<std::string, std::array<double, 3>>& out, const std::string& where) {
  if (!o.isObject()) return bad(where, "expected an object of offset -> [x, y, z]");
  for (const auto& [k, v] : o.members) {
    auto p = vec3(v, where + "." + k);
    if (!p.ok()) return p.error();
    out[k] = p.value();
  }
  return Status::Ok();
}

Result<CutterShape> shapeOf(const std::string& s, const std::string& where) {
  static const std::map<std::string, CutterShape> kShapes = {
      {"flat", CutterShape::kFlat},        {"ball", CutterShape::kBall},
      {"bull", CutterShape::kBull},        {"chamfer", CutterShape::kChamfer},
      {"spot_drill", CutterShape::kSpotDrill}, {"drill", CutterShape::kDrill},
      {"tap", CutterShape::kTap},          {"thread_mill", CutterShape::kThreadMill},
      {"face_mill", CutterShape::kFaceMill}};
  auto it = kShapes.find(s);
  if (it == kShapes.end()) return bad(where, "unknown cutter shape '" + s + "'");
  return it->second;
}

Result<SetupTool> tool(const Json& o, const std::string& where) {
  if (auto st = onlyKeys(o, {"t", "h", "d", "description", "cutter", "stickOut", "gaugeLength", "holder"}, where); !st.ok())
    return st.error();
  SetupTool out;
  auto t = num(o, "t", where), h = num(o, "h", where), d = num(o, "d", where);
  if (!t.ok()) return t.error();
  if (!h.ok()) return h.error();
  if (!d.ok()) return d.error();
  out.t = static_cast<int>(t.value());
  out.h = static_cast<int>(h.value());
  out.d = static_cast<int>(d.value());
  auto desc = str(o, "description", where, false);
  if (!desc.ok()) return desc.error();
  out.description = desc.value();

  const Json* c = o.find("cutter");
  if (!c) return bad(where, "missing 'cutter'");
  const std::string cw = where + ".cutter";
  if (auto st = onlyKeys(*c, {"shape", "diameter", "fluteLength", "shankDiameter", "overallLength", "cornerRadius",
                              "tipAngleDeg", "tipDiameter"}, cw);
      !st.ok())
    return st.error();
  auto shape = str(*c, "shape", cw);
  if (!shape.ok()) return shape.error();
  auto sh = shapeOf(shape.value(), cw);
  if (!sh.ok()) return sh.error();
  Cutter& cut = out.assembly.cutter;
  cut.shape = sh.value();
  auto dia = num(*c, "diameter", cw), flute = num(*c, "fluteLength", cw), shank = num(*c, "shankDiameter", cw),
       overall = num(*c, "overallLength", cw);
  if (!dia.ok()) return dia.error();
  if (!flute.ok()) return bad(cw, "fluteLength is required: non-flute contact depends on it");
  if (!shank.ok()) return shank.error();
  if (!overall.ok()) return overall.error();
  cut.diameter = dia.value();
  cut.fluteLength = flute.value();
  cut.shankDiameter = shank.value();
  cut.overallLength = overall.value();
  if (const Json* v = c->find("cornerRadius"); v && v->isNumber()) cut.cornerRadius = v->number;
  if (const Json* v = c->find("tipDiameter"); v && v->isNumber()) cut.tipDiameter = v->number;
  if (const Json* v = c->find("tipAngleDeg"); v && v->isNumber()) cut.tipAngle = degToRad(v->number);
  if (cut.diameter <= 0.0 || cut.fluteLength <= 0.0) return bad(cw, "diameter and fluteLength must be > 0");

  auto stick = num(o, "stickOut", where), gauge = num(o, "gaugeLength", where);
  if (!stick.ok()) return stick.error();
  if (!gauge.ok()) return gauge.error();
  out.assembly.stickOut = stick.value();
  out.assembly.gaugeLength = gauge.value();
  if (out.assembly.stickOut <= 0.0 || out.assembly.gaugeLength <= out.assembly.stickOut)
    return bad(where, "need 0 < stickOut < gaugeLength");

  const Json* hold = o.find("holder");
  if (!hold) return bad(where, "missing 'holder'");
  const std::string hw = where + ".holder";
  if (auto st = onlyKeys(*hold, {"name", "profile"}, hw); !st.ok()) return st.error();
  auto hn = str(*hold, "name", hw);
  if (!hn.ok()) return hn.error();
  out.assembly.holder.name = hn.value();
  const Json* prof = hold->find("profile");
  if (!prof || !prof->isArray() || prof->elements.empty()) return bad(hw, "missing 'profile'");
  for (const Json& p : prof->elements) {
    if (!p.isArray() || p.elements.size() != 2 || !p.elements[0].isNumber() || !p.elements[1].isNumber())
      return bad(hw, "profile points are [radius, distance below gauge line]");
    out.assembly.holder.profile.push_back({p.elements[0].number, p.elements[1].number});
  }
  return out;
}

Result<Expectation> expectation(const Json& o, const std::string& where, const std::string& programText) {
  if (auto st = onlyKeys(o, {"kind", "line", "lineText", "messageContains", "bodies", "axis"}, where); !st.ok())
    return st.error();
  Expectation e;
  auto kind = str(o, "kind", where);
  if (!kind.ok()) return kind.error();
  e.kind = kind.value();
  if (!contains(kAllKinds, e.kind)) return bad(where, "unknown issue kind '" + e.kind + "'");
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
    if (!n.isString() || !contains(kKnownCards, n.string)) return bad(where, "unknown card in 'needs'");
    c.needs.push_back(n.string);
  }
  if (!contains(kKnownCards, c.detectedBy)) return bad(where, "unknown card '" + c.detectedBy + "'");
  if (!contains(c.needs, c.detectedBy)) return bad(where, "'needs' must include 'detectedBy'");
  return Status::Ok();
}

}  // namespace

bool FaultCase::available() const { return missingCards().empty(); }

std::vector<std::string> FaultCase::missingCards() const {
  std::vector<std::string> out;
  for (const auto& n : needs)
    if (!contains(kAvailableCards, n)) out.push_back(n);
  return out;
}

Result<Manifest> loadManifest(const FileReader& readFile) {
  const std::string text = readFile(std::string(kBase) + "manifest.json");
  if (text.empty()) return makeError(ErrorCode::kNotFound, "cannot read tests/hsim/manifest.json");
  auto doc = parseJson(text);
  if (!doc.ok()) return doc.error();
  const Json& root = doc.value();
  if (auto st = onlyKeys(root, {"schema", "note", "faults", "clean"}, "manifest"); !st.ok()) return st.error();
  auto schema = str(root, "schema", "manifest");
  if (!schema.ok()) return schema.error();
  if (schema.value() != "hsim.faults/0-provisional") return bad("manifest", "unknown schema '" + schema.value() + "'");

  Manifest m;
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
    if (auto st = onlyKeys(f, {"id", "fault", "title", "program", "setup", "overrides", "expect", "detectedBy", "needs",
                               "today", "notes"}, where);
        !st.ok())
      return st.error();
    auto fault = str(f, "fault", where), title = str(f, "title", where), prog = str(f, "program", where),
         setup = str(f, "setup", where), notes = str(f, "notes", where, false);
    for (auto* r : {&fault, &title, &prog, &setup, &notes})
      if (!r->ok()) return r->error();
    c.fault = fault.value();
    c.title = title.value();
    c.program = prog.value();
    c.setup = setup.value();
    c.notes = notes.value();
    c.programText = readFile(kBase + c.program);
    if (c.programText.empty()) return bad(where, "cannot read program " + c.program);
    if (auto st = cards(f, c, where); !st.ok()) return st.error();
    const Json* ex = f.find("expect");
    if (!ex) return bad(where, "missing 'expect'");
    auto e = expectation(*ex, where + ".expect", c.programText);
    if (!e.ok()) return e.error();
    c.expect = e.value();
    if (c.available() && !contains(kTodayKinds, c.expect.kind))
      return bad(where, "available case expects '" + c.expect.kind + "', which today's pipeline cannot report");
    if (const Json* t = f.find("today")) {
      if (c.available()) return bad(where, "'today' is only for pending cases");
      auto te = expectation(*t, where + ".today", c.programText);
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

  const Json* clean = root.find("clean");
  if (!clean || !clean->isArray()) return bad("manifest", "missing 'clean'");
  for (const Json& f : clean->elements) {
    CleanCase c;
    auto id = str(f, "id", "manifest.clean");
    if (!id.ok()) return id.error();
    c.id = id.value();
    const std::string where = "manifest " + c.id;
    if (!ids.insert(c.id).second) return bad(where, "duplicate id");
    if (auto st = onlyKeys(f, {"id", "title", "program", "setup"}, where); !st.ok()) return st.error();
    auto title = str(f, "title", where), prog = str(f, "program", where), setup = str(f, "setup", where);
    for (auto* r : {&title, &prog, &setup})
      if (!r->ok()) return r->error();
    c.title = title.value();
    c.program = prog.value();
    c.setup = setup.value();
    c.programText = readFile(kBase + c.program);
    if (c.programText.empty()) return bad(where, "cannot read program " + c.program);
    m.clean.push_back(std::move(c));
  }
  return m;
}

Result<Setup> loadSetup(const FileReader& readFile, const std::string& relativePath) {
  const std::string where = relativePath;
  const std::string text = readFile(kBase + relativePath);
  if (text.empty()) return makeError(ErrorCode::kNotFound, "cannot read setup " + relativePath);
  auto doc = parseJson(text);
  if (!doc.ok()) return makeError(ErrorCode::kParse, where + ": " + doc.error().message);
  const Json& r = doc.value();
  if (auto st = onlyKeys(r, {"schema", "description", "units", "machine", "workOffsets", "lengthOffsets",
                             "diameterOffsets", "stock", "fixtures", "tools"}, where);
      !st.ok())
    return st.error();
  Setup s;
  s.path = relativePath;
  auto schema = str(r, "schema", where), desc = str(r, "description", where, false), units = str(r, "units", where);
  for (auto* v : {&schema, &desc, &units})
    if (!v->ok()) return v->error();
  if (schema.value() != "hsim.setup/0-provisional") return bad(where, "unknown schema '" + schema.value() + "'");
  if (units.value() != "mm") return bad(where, "setup units must be \"mm\"");
  s.description = desc.value();
  s.units = units.value();

  const Json* mach = r.find("machine");
  if (!mach) return bad(where, "missing 'machine'");
  if (auto st = onlyKeys(*mach, {"name", "travel", "spindleNose", "control"}, where + ".machine"); !st.ok())
    return st.error();
  const Json* travel = mach->find("travel");
  if (!travel) return bad(where, "missing machine.travel");
  auto tb = box(*travel, where + ".machine.travel");
  if (!tb.ok()) return tb.error();
  s.travel = tb.value();
  const Json* nose = mach->find("spindleNose");
  if (!nose) return bad(where, "missing machine.spindleNose");
  auto nd = num(*nose, "diameter", where + ".machine.spindleNose"), nl = num(*nose, "length", where + ".machine.spindleNose");
  if (!nd.ok()) return nd.error();
  if (!nl.ok()) return nl.error();
  s.spindleNoseDiameter = nd.value();
  s.spindleNoseLength = nl.value();
  const Json* ctl = mach->find("control");
  if (!ctl) return bad(where, "missing machine.control");
  const std::string cw = where + ".machine.control";
  if (auto st = onlyKeys(*ctl, {"units", "diameterOffsets", "peckClearance", "chipBreakRetract"}, cw); !st.ok())
    return st.error();
  auto cu = str(*ctl, "units", cw), dm = str(*ctl, "diameterOffsets", cw);
  auto pc = num(*ctl, "peckClearance", cw), cb = num(*ctl, "chipBreakRetract", cw);
  if (!cu.ok()) return cu.error();
  if (!dm.ok()) return dm.error();
  if (!pc.ok()) return pc.error();
  if (!cb.ok()) return cb.error();
  if (cu.value() != "mm" && cu.value() != "inch") return bad(cw, "units must be \"mm\" or \"inch\"");
  if (dm.value() != "diameter" && dm.value() != "radius") return bad(cw, "diameterOffsets must be \"diameter\" or \"radius\"");
  s.diameterOffsetMode = dm.value();
  s.control.peckClearance = pc.value();
  s.control.chipBreakRetract = cb.value();

  if (const Json* w = r.find("workOffsets"); !w) return bad(where, "missing 'workOffsets'");
  else if (auto st = workOffsets(*w, s.workOffsets, where + ".workOffsets"); !st.ok()) return st.error();
  if (const Json* l = r.find("lengthOffsets"); !l) return bad(where, "missing 'lengthOffsets'");
  else if (auto st = registers(*l, s.lengthOffsets, where + ".lengthOffsets"); !st.ok()) return st.error();
  if (const Json* d = r.find("diameterOffsets"); !d) return bad(where, "missing 'diameterOffsets'");
  else if (auto st = registers(*d, s.diameterOffsets, where + ".diameterOffsets"); !st.ok()) return st.error();

  const Json* stock = r.find("stock");
  if (!stock) return bad(where, "missing 'stock'");
  if (auto st = onlyKeys(*stock, {"min", "max"}, where + ".stock"); !st.ok()) return st.error();
  auto sb = box(*stock, where + ".stock");
  if (!sb.ok()) return sb.error();
  s.stock = sb.value();

  const Json* fixtures = r.find("fixtures");
  if (!fixtures || !fixtures->isArray()) return bad(where, "missing 'fixtures'");
  static const std::vector<std::string> kFixtureKinds = {"vise_jaw", "vise_body", "parallel", "clamp", "plate", "table"};
  for (const Json& f : fixtures->elements) {
    const std::string fw = where + ".fixtures";
    if (auto st = onlyKeys(f, {"name", "kind", "min", "max"}, fw); !st.ok()) return st.error();
    SetupFixture fx;
    auto n = str(f, "name", fw), k = str(f, "kind", fw);
    if (!n.ok()) return n.error();
    if (!k.ok()) return k.error();
    if (!contains(kFixtureKinds, k.value())) return bad(fw, "unknown fixture kind '" + k.value() + "'");
    auto b = box(f, fw + "." + n.value());
    if (!b.ok()) return b.error();
    fx.name = n.value();
    fx.kind = k.value();
    fx.box = b.value();
    s.fixtures.push_back(fx);
  }

  const Json* tools = r.find("tools");
  if (!tools || !tools->isArray()) return bad(where, "missing 'tools'");
  std::set<int> numbers;
  for (const Json& t : tools->elements) {
    auto st = tool(t, where + ".tools");
    if (!st.ok()) return st.error();
    if (!numbers.insert(st.value().t).second) return bad(where, "tool T" + std::to_string(st.value().t) + " listed twice");
    s.tools.push_back(st.value());
  }
  return s;
}

Result<Setup> loadSetupForCase(const FileReader& readFile, const FaultCase& c) {
  auto s = loadSetup(readFile, c.setup);
  if (!s.ok()) return s.error();
  Setup out = s.value();
  const std::string where = "manifest " + c.id + ".overrides";
  if (const Json* w = c.overrides.find("workOffsets")) {
    for (const auto& [k, v] : w->members)
      if (!out.workOffsets.count(k)) return bad(where, "override of " + k + ", which the setup does not define");
    if (auto st = workOffsets(*w, out.workOffsets, where); !st.ok()) return st.error();
  }
  for (const char* key : {"lengthOffsets", "diameterOffsets"}) {
    if (const Json* r = c.overrides.find(key)) {
      std::map<int, double> extra;
      if (auto st = registers(*r, extra, where); !st.ok()) return st.error();
      auto& target = std::string(key) == "lengthOffsets" ? out.lengthOffsets : out.diameterOffsets;
      for (const auto& [reg, value] : extra) {
        if (!target.count(reg)) return bad(where, "override of register " + std::to_string(reg) + ", which the setup does not define");
        target[reg] = value;
      }
    }
  }
  return out;
}

std::vector<Finding> runToday(std::string_view program, const Setup& setup) {
  std::vector<Finding> out;
  auto lineOf = [](const std::string& msg) {
    // Interpreter and check errors start with "line N: ".
    if (msg.rfind("line ", 0) != 0) return 0;
    return std::atoi(msg.c_str() + 5);
  };
  auto interp = sim::interpret(program, setup.control);
  if (!interp.ok()) {
    out.push_back({"program_error", lineOf(interp.error().message), interp.error().message});
    return out;
  }
  stock::HeightMapStock stockModel(kStockResolution);
  auto base = stockModel.createBox(setup.stock);
  if (!base.ok()) {
    out.push_back({"cannot_verify", 0, "stock: " + base.error().message});
    return out;
  }
  const sim::ToolLookup lookup = [&setup](int t) -> std::optional<ToolAssembly> {
    for (const SetupTool& st : setup.tools)
      if (st.t == t) return st.assembly;
    return std::nullopt;
  };
  auto check = sim::checkPostedProgram(program, stockModel, base.value(), lookup, setup.control);
  if (!check.ok()) {
    out.push_back({"cannot_verify", lineOf(check.error().message), check.error().message});
    return out;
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
  std::stable_sort(out.begin(), out.end(), [](const Finding& a, const Finding& b) {
    return std::tie(a.line, a.kind) < std::tie(b.line, b.kind);
  });
  return out;
}

bool matches(const std::vector<Finding>& findings, const Expectation& e) {
  for (const Finding& f : findings)
    if (f.kind == e.kind && f.line == e.line &&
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
