// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API implementation. Safety-critical: this file decides what the browser shows as
// "verified". Every rule below fails closed; read hsim_api.h for the contract.
//
// Pipeline: parse setup -> V1 interpret (motions for the backplot) -> fail-closed pre-checks the
// engine does not do yet (work offset, tool length compensation, positions the program has not
// established, memory budget) -> V3 checkPostedProgram on a V2 height map -> status.
#include "app/core_api/web/hsim_api.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

#include "app/core_api/web/setup_json.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/verify/posted_program_check.h"
#include "engine/stock/heightmap/heightmap_stock.h"

namespace cam::hsim {
namespace {

enum class Severity { kError, kCannotVerify, kWarning };

struct Issue {
  std::string kind;
  Severity severity = Severity::kCannotVerify;
  int line = 0;
  std::string message;
};

// Machine and model rules the result depends on. Shown next to the status so the machinist
// knows what "verified" covers in this version.
constexpr const char* kAssumptions[] = {
    "M06 and G28 Z leave the spindle at machine Z home (tool-change height), above all stock.",
    "Tool length offset H matches the tool table entry for the same T number; Z values are tool tips.",
    "Checked against the stock box only: vise, clamps, fixtures, machine travel and spindle body are "
    "not modelled yet.",
    "Holder modelled as a cylinder starting at the stickout; shank and flute length are not checked "
    "separately yet.",
    "Block delete ('/') is ON; G83 peck clearance 1.0 mm and G73 retract 0.5 mm (control settings).",
};

// Maximum bytes of height-map snapshots the V2 stock may hold (it keeps one per motion).
constexpr double kStockBudgetBytes = 1.0e9;

bool known(double v) { return !std::isnan(v); }
bool known(Vec3 v) { return known(v.x) && known(v.y) && known(v.z); }
bool same(double a, double b) { return (std::isnan(a) && std::isnan(b)) || a == b; }
bool same(Vec3 a, Vec3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

// "line 12: message" -> 12 (0 if absent).
int lineOf(const std::string& message) {
  constexpr std::string_view kPrefix = "line ";
  if (message.rfind(kPrefix, 0) != 0) return 0;
  int line = 0;
  const char* b = message.data() + kPrefix.size();
  auto [p, ec] = std::from_chars(b, message.data() + message.size(), line);
  return ec == std::errc() ? line : 0;
}

// ---- Lexical modal scan (tool length compensation), mirroring the V1 parser's word rules ----

struct LineModal {
  bool lengthComp = false;  // G43 active after this line
  int h = -1;               // H register in effect (-1: none)
  bool hasZ = false;        // the line has a Z word
};

// Per-line (1-based) state. Only called on a program V1 accepted, so the words are well formed.
std::vector<LineModal> scanModal(std::string_view program, bool blockDelete) {
  std::vector<LineModal> out(1);
  LineModal state;
  std::size_t start = 0;
  while (start <= program.size()) {
    std::size_t end = program.find('\n', start);
    if (end == std::string_view::npos) end = program.size();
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
        if (ch != 'G' && ch != 'H' && ch != 'Z') continue;
        std::size_t j = k + 1;
        while (j < s.size() && s[j] == ' ') ++j;
        std::size_t e = j;
        while (e < s.size() && (std::isdigit(static_cast<unsigned char>(s[e])) || s[e] == '.' || s[e] == '+' ||
                                s[e] == '-'))
          ++e;
        const double v = std::atof(std::string(s.substr(j, e - j)).c_str());
        if (ch == 'Z') line.hasZ = true;
        if (ch == 'H') line.h = static_cast<int>(std::lround(v));
        if (ch == 'G') {
          const long g = std::lround(v * 10);
          if (g == 430) line.lengthComp = true;
          if (g == 490) { line.lengthComp = false; line.h = -1; }
        }
      }
    }
    state = line;
    out.push_back(line);
    if (end == program.size()) break;
    start = end + 1;
  }
  return out;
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

std::string render(const std::vector<sim::Motion>& motions, std::vector<Issue> issues, const Setup* setup,
                   const std::string& programNumber, std::size_t simulated) {
  std::stable_sort(issues.begin(), issues.end(), [](const Issue& a, const Issue& b) { return a.line < b.line; });
  bool cannot = false, problems = false;
  std::size_t nErr = 0, nCv = 0, nWarn = 0;
  for (const Issue& i : issues) {
    if (i.severity == Severity::kCannotVerify) { cannot = true; ++nCv; }
    else { problems = true; (i.severity == Severity::kError ? nErr : nWarn)++; }
  }
  const char* status = cannot ? "cannot verify" : problems ? "issues found" : "verified";
  std::string summary;
  if (cannot)
    summary = "NOT verified: " + std::to_string(nCv) + " item(s) could not be modelled (see the list)";
  else if (problems)
    summary = std::to_string(nErr) + " error(s), " + std::to_string(nWarn) + " warning(s)";
  else
    summary = "every motion modelled; no stock or holder contact found (see assumptions)";

  std::string o;
  o.reserve(256 + motions.size() * 96);
  o += "{\"apiVersion\":";
  o += std::to_string(HSIM_API_VERSION);
  o += ",\"status\":";
  str(o, status);
  o += ",\"summary\":";
  str(o, summary);
  o += ",\"programNumber\":";
  str(o, programNumber);
  o += ",\"motionCount\":" + std::to_string(motions.size());
  o += ",\"simulatedMotions\":" + std::to_string(simulated);
  o += ",\"motionFields\":[\"kind\",\"line\",\"tool\",\"feed\",\"x0\",\"y0\",\"z0\",\"x1\",\"y1\",\"z1\","
       "\"cx\",\"cy\",\"cz\",\"plane\",\"ccw\",\"cycle\"],\"motions\":[";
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
    o += ']';
  }
  o += "],\"issues\":[";
  for (std::size_t k = 0; k < issues.size(); ++k) {
    const Issue& i = issues[k];
    if (k) o += ',';
    o += "{\"kind\":";
    str(o, i.kind);
    o += ",\"severity\":";
    str(o, severityName(i.severity));
    o += ",\"line\":" + std::to_string(i.line) + ",\"message\":";
    str(o, i.message);
    if (setup) {
      o += ",\"wcs\":";
      str(o, setup->wcs);
      o += ",\"workOffset\":";
      vec(o, setup->workOffset);
    }
    o += '}';
  }
  o += "],\"assumptions\":[";
  for (std::size_t k = 0; k < std::size(kAssumptions); ++k) {
    if (k) o += ',';
    str(o, kAssumptions[k]);
  }
  o += ']';
  if (setup) {
    o += ",\"stock\":{\"min\":";
    vec(o, setup->stock.min);
    o += ",\"max\":";
    vec(o, setup->stock.max);
    o += '}';
  }
  o += '}';
  return o;
}

std::string runImpl(std::string_view program, std::string_view setupJson) {
  std::vector<Issue> issues;
  auto setup = parseSetup(setupJson);
  if (!setup.ok()) {
    issues.push_back({"setup", Severity::kCannotVerify, 0, setup.error().message});
    return render({}, issues, nullptr, "", 0);
  }
  const Setup& su = setup.value();
  const sim::InterpOptions options;  // defaults listed in kAssumptions
  auto interp = sim::interpret(program, options);
  if (!interp.ok()) {
    issues.push_back({"interpreter", Severity::kCannotVerify, lineOf(interp.error().message), interp.error().message});
    return render({}, issues, &su, "", 0);
  }
  const auto& motions = interp.value().motions;
  for (const std::string& w : interp.value().warnings) issues.push_back({"interpreter_warning", Severity::kWarning, 0, w});
  if (motions.empty()) issues.push_back({"empty", Severity::kCannotVerify, 0, "program has no motion"});

  // Pre-checks. `modelled` counts motions this layer accounts for itself (returns home, zero-length
  // G28 intermediate points, rapids proven clear above the stock); V3 counts the rest.
  const auto modal = scanModal(program, options.blockDelete);
  std::size_t modelled = 0;
  bool wcsMismatch = false;
  bool homeZ = false;  // Z is at machine home (after M06 or G28 Z) and not yet re-established
  int prevTool = 0, lastWcsLine = -1, lastCompLine = -1, lastPosLine = -1;
  for (std::size_t k = 0; k < motions.size(); ++k) {
    const sim::Motion& m = motions[k];
    const LineModal lm = m.line > 0 && static_cast<std::size_t>(m.line) < modal.size() ? modal[m.line] : LineModal{};
    if (m.tool != prevTool) {
      if (!known(m.from.z)) homeZ = true;  // M06 sent Z to tool-change height
      prevTool = m.tool;
    }
    if (m.wcs != su.wcs) {
      wcsMismatch = true;
      if (m.line != lastWcsLine)
        issues.push_back({"work_offset", Severity::kCannotVerify, m.line,
                          "program uses " + m.wcs + " but the setup defines only " + su.wcs});
      lastWcsLine = m.line;
    }
    if (m.kind == sim::MotionKind::kHome) {
      if (!known(m.to.z)) homeZ = true;
      ++modelled;
      continue;
    }
    // Any motion with an established Z must run under G43 with the H of the active tool.
    const bool zKnown = known(m.from.z) || known(m.to.z);
    if (zKnown && m.line != lastCompLine) {
      if (!lm.lengthComp) {
        issues.push_back({"length_comp", Severity::kCannotVerify, m.line,
                          "Z motion without tool length compensation (G43 H..): tip position unknown"});
        lastCompLine = m.line;
      } else if (lm.h != m.tool) {
        issues.push_back({"length_comp", Severity::kCannotVerify, m.line,
                          "length offset H" + std::to_string(lm.h) + " used with tool T" + std::to_string(m.tool)});
        lastCompLine = m.line;
      }
    }
    if (known(m.from) && known(m.to)) continue;  // V3 checks it
    if (m.kind != sim::MotionKind::kRapid) continue;  // V3 reports feed moves at unknown positions
    // G28 intermediate point that is the current position (G28 G91 Z0): no motion.
    const bool g28Via = k + 1 < motions.size() && motions[k + 1].kind == sim::MotionKind::kHome &&
                        motions[k + 1].line == m.line && same(m.from, m.to);
    bool clear = g28Via;
    if (!g28Via) {
      clear = true;
      for (double z : {m.from.z, m.to.z}) {
        if (known(z)) clear = clear && z >= su.stock.max.z;  // tip above the stock box: tool clear of it
        else clear = clear && homeZ;
      }
      if (!known(m.to.z) && lm.hasZ) clear = false;  // incremental Z from an unknown height
    }
    if (clear) {
      ++modelled;
    } else if (m.line != lastPosLine) {
      issues.push_back({"unknown_position", Severity::kCannotVerify, m.line,
                        "rapid from or to a position the program has not established (add a tool change "
                        "or G28 G91 Z0 first, and a G43 Z move above the stock)"});
      lastPosLine = m.line;
    }
    if (known(m.to.z)) homeZ = false;
  }

  // V2 keeps one height-map snapshot per motion; refuse rather than run out of memory mid-check.
  const double cells = std::ceil((su.stock.max.x - su.stock.min.x) / su.resolution) *
                       std::ceil((su.stock.max.y - su.stock.min.y) / su.resolution);
  const double bytes = cells * sizeof(double) * (static_cast<double>(motions.size()) + 2.0);
  const bool overBudget = bytes > kStockBudgetBytes;
  if (overBudget)
    issues.push_back({"too_large", Severity::kCannotVerify, 0,
                      "program and stock too large for the height-map model in this version (" +
                          std::to_string(static_cast<long long>(bytes / 1e6)) +
                          " MB needed); use a coarser resolution"});

  std::size_t simulated = 0;
  if (!wcsMismatch && !overBudget && !motions.empty()) {
    stock::HeightMapStock stockModel(su.resolution);
    auto base = stockModel.createBox(su.stock);
    if (!base.ok()) {
      issues.push_back({"stock", Severity::kCannotVerify, 0, base.error().message});
    } else {
      auto lookup = [&su](int t) -> std::optional<ToolAssembly> {
        auto it = su.tools.find(t);
        if (it == su.tools.end()) return std::nullopt;
        return it->second;
      };
      auto check = sim::checkPostedProgram(program, stockModel, base.value(), lookup, options);
      if (!check.ok()) {
        issues.push_back({"simulation", Severity::kCannotVerify, lineOf(check.error().message), check.error().message});
      } else {
        simulated = check.value().simulatedMotions;
        for (const auto& i : check.value().issues) {
          switch (i.kind) {
            case sim::ProgramIssue::Kind::kRapidIntoStock:
              issues.push_back({"rapid_into_stock", Severity::kError, i.line, i.message}); break;
            case sim::ProgramIssue::Kind::kHolderCollision:
              issues.push_back({"holder_contact", Severity::kError, i.line, i.message}); break;
            case sim::ProgramIssue::Kind::kUnknownTool:
              issues.push_back({"unknown_tool", Severity::kCannotVerify, i.line, i.message}); break;
            case sim::ProgramIssue::Kind::kUnsimulated:
              issues.push_back({"unsimulated", Severity::kCannotVerify, i.line, i.message}); break;
          }
        }
        // Invariant: every motion was modelled by V3 or above. Anything else is a bug: fail closed.
        const bool anyCannot = std::any_of(issues.begin(), issues.end(),
                                           [](const Issue& i) { return i.severity == Severity::kCannotVerify; });
        if (!anyCannot && simulated + modelled != motions.size())
          issues.push_back({"internal", Severity::kCannotVerify, 0,
                            "internal: " + std::to_string(motions.size() - std::min(motions.size(), simulated + modelled)) +
                                " motion(s) not accounted for"});
      }
    }
  }
  return render(motions, issues, &su, interp.value().programNumber, simulated);
}

std::string& resultStore() {
  static std::string s;
  return s;
}

}  // namespace
}  // namespace cam::hsim

extern "C" {

int32_t hsim_api_version(void) { return HSIM_API_VERSION; }

const char* hsim_run(const char* program, const char* setup_json) {
  std::string& out = cam::hsim::resultStore();
  if (!program || !setup_json) {
    out = "{\"apiVersion\":1,\"status\":\"cannot verify\",\"summary\":\"no program or setup\",\"motions\":[],"
          "\"issues\":[{\"kind\":\"input\",\"severity\":\"cannot_verify\",\"line\":0,\"message\":\"null input\"}]}";
    return out.c_str();
  }
#if defined(__cpp_exceptions)
  try {
    out = cam::hsim::runImpl(program, setup_json);
  } catch (...) {
    out = "{\"apiVersion\":1,\"status\":\"cannot verify\",\"summary\":\"internal error\",\"motions\":[],"
          "\"issues\":[{\"kind\":\"internal\",\"severity\":\"cannot_verify\",\"line\":0,\"message\":\"internal error\"}]}";
  }
#else
  // WebAssembly build (-fno-exceptions): a failure such as out-of-memory aborts the module, and
  // the worker reports the abort as "cannot verify".
  out = cam::hsim::runImpl(program, setup_json);
#endif
  return out.c_str();
}

void hsim_release(void) {
  std::string().swap(cam::hsim::resultStore());
}

}  // extern "C"
