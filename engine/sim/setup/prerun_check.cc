// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/setup/prerun_check.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <memory>
#include <cmath>
#include <optional>
#include <set>
#include <tuple>
#include <utility>

#include "engine/sim/setup/json_text.h"
#include "engine/sim/setup/v3_dialect.h"

namespace cam::sim::setup {
namespace {

// --- scan ---------------------------------------------------------------------------------

struct Word {
  char letter;
  double value;
};

bool isInteger(double v) { return std::fabs(v - std::round(v)) < 1e-9 && std::fabs(v) < 1e9; }

// Words of one line, comments removed. nullopt and `reason` set when the line cannot be read.
// `slash` (when not null) is set when the line is a block-delete line ('/' first), whatever the
// switch.
std::optional<std::vector<Word>> words(std::string_view raw, bool blockDelete, std::string& reason,
                                       bool* slash = nullptr) {
  std::string s;
  int paren = 0;
  for (char c : raw) {
    if (c == '(') { ++paren; continue; }
    if (c == ')') {
      if (paren == 0) { reason = "unbalanced ')'"; return std::nullopt; }
      --paren;
      continue;
    }
    if (paren) continue;
    if (c == ';') break;
    s += c;
  }
  if (paren) { reason = "unterminated comment"; return std::nullopt; }
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  std::vector<Word> out;
  if (i < s.size() && s[i] == '%') return out;
  if (i < s.size() && s[i] == '/') {
    if (slash) *slash = true;
    if (blockDelete) return out;
    ++i;
  }
  // DPRNT[text] (serial output, no words of its own): read only what comes before it. A DPRNT
  // with macro variables is a problem, as other macro syntax (the interpreter refuses it too).
  if (auto dp = findDprnt(std::string_view(s).substr(i))) {
    if (!dp->plainText) {
      reason = "macro variables or expressions";
      return std::nullopt;
    }
    s.resize(i + dp->start);
  }
  while (i < s.size()) {
    const unsigned char raw_c = static_cast<unsigned char>(s[i]);
    if (std::isspace(raw_c)) { ++i; continue; }
    if (s[i] == '#' || s[i] == '[' || s[i] == ']') {
      reason = "macro variables or expressions";
      return std::nullopt;
    }
    if (!std::isalpha(raw_c)) {
      reason = std::string("unexpected character '") + s[i] + "'";
      return std::nullopt;
    }
    const char letter = static_cast<char>(std::toupper(raw_c));
    ++i;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '+' || s[j] == '-')) ++j;
    while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) ++j;
    std::string num(s.substr(i, j - i));
    if (!num.empty() && num[0] == '+') num.erase(0, 1);
    if (!num.empty() && num.back() == '.') num += '0';
    if (!num.empty() && (num[0] == '.' || (num[0] == '-' && num.size() > 1 && num[1] == '.')))
      num.insert(num[0] == '-' ? 1 : 0, "0");
    double v = 0.0;
    const auto [p, ec] = std::from_chars(num.data(), num.data() + num.size(), v);
    if (num.empty() || ec != std::errc() || p != num.data() + num.size()) {
      reason = std::string("cannot read the number after '") + letter + "'";
      return std::nullopt;
    }
    out.push_back({letter, v});
    i = j;
  }
  return out;
}

// --- check helpers ------------------------------------------------------------------------

Issue setupIssue(Severity s, IssueKind k, std::string message) { return Issue{s, k, "", 0, std::move(message)}; }

std::string reg(char letter, int n) { return std::string(1, letter) + std::to_string(n); }

std::string fmt(double v) { return detail::number(v); }

bool within(double v, const LinearAxisLimits& a) { return v >= a.min && v <= a.max; }

std::string travel(const LinearAxisLimits& a) { return "[" + fmt(a.min) + ", " + fmt(a.max) + "]"; }

}  // namespace

namespace {

// A code as programs write it, for messages: "M03", "G84".
std::string codeLabel(char letter, double value) {
  const long long n = std::llround(value);
  return std::string(1, letter) + (letter == 'M' && n >= 0 && n < 10 ? "0" : "") + std::to_string(n);
}

// Behaviours that turn the spindle (SpindleStart).
bool startsSpindle(const std::string& b) {
  return b == "spindle.cw" || b == "spindle.ccw" || b == "cycle.tap_rigid" || b == "cycle.fine_bore" ||
         b == "cycle.back_bore";
}

const controller::Resolved* param(const controller::DialectCode& c, const char* name) {
  auto it = c.params.find(name);
  return it == c.params.end() ? nullptr : &it->second;
}

// "G154 P{n}" with n.
std::string withN(std::string pattern, long long n) {
  const std::size_t at = pattern.find("{n}");
  if (at != std::string::npos) pattern.replace(at, 3, std::to_string(n));
  return pattern;
}

}  // namespace

ProgramUsage scanProgramUsage(std::string_view text, const std::string& program, bool blockDelete,
                              const controller::Dialect* dialect) {
  ProgramUsage u;
  int line = 0;
  int pendingTool = 0;
  int activeTool = 0;  // the tool left in the spindle by the last program is not known
  int toolChangeLine = 0;  // line of the M06 that loaded activeTool
  std::size_t pos = 0;
  while (pos <= text.size()) {
    std::size_t end = text.find('\n', pos);
    if (end == std::string_view::npos) end = text.size();
    std::string_view raw = text.substr(pos, end - pos);
    if (!raw.empty() && raw.back() == '\r') raw.remove_suffix(1);
    ++line;
    pos = end + 1;
    if (end == text.size() && raw.empty()) break;

    std::string reason;
    bool slash = false;
    auto ws = words(raw, blockDelete, reason, &slash);
    if (slash) u.blockDeleteLines.push_back({program, line, 0});
    if (!ws) {
      u.problems.push_back({program, line, reason});
      continue;
    }
    // The block's codes with what the dialect says they do, G codes first (as written).
    struct BlockCode {
      char letter;
      double value;
      const controller::DialectCode* entry;
    };
    std::vector<BlockCode> codes;
    std::map<char, double> wordValue;  // first value of each other letter
    std::optional<int> t, h, d;
    for (char letter : {'G', 'M'})
      for (const Word& w : *ws) {
        if (w.letter != letter || !dialect) continue;
        if (const controller::DialectCode* c = dialect->find(letter, w.value)) {
          codes.push_back({letter, w.value, c});
        } else if (!isInteger(w.value)) {
          // A decimal variant the dialect does not list of a work offset code it does (G55.5):
          // which offset it selects is not known.
          const controller::DialectCode* whole = dialect->find(letter, std::trunc(w.value));
          if (whole && whole->family == "wcs")
            u.problems.push_back({program, line, "work offset code " + std::string(1, letter) + fmt(w.value) +
                                                     " is not in the controller profile: which offset it selects is not known"});
        }
      }
    for (const Word& w : *ws) {
      if (w.letter != 'G' && w.letter != 'M') wordValue.emplace(w.letter, w.value);
      switch (w.letter) {
        case 'T': t = static_cast<int>(w.value); if (!isInteger(w.value) || w.value < 0) t = -1; break;
        case 'H': h = isInteger(w.value) && w.value >= 0 ? static_cast<int>(w.value) : -1; break;
        case 'D': d = isInteger(w.value) && w.value >= 0 ? static_cast<int>(w.value) : -1; break;
        case 'S': u.spindleSpeeds.push_back({program, line, w.value}); break;
        default: break;
      }
    }
    auto any = [&codes](const char* behaviour) {
      return std::any_of(codes.begin(), codes.end(), [behaviour](const BlockCode& c) { return c.entry->behaviour == behaviour; });
    };
    if (t) {
      if (*t < 0) u.problems.push_back({program, line, "T word is not a whole number"});
      else {
        u.toolCalls.push_back({program, line, *t, activeTool});
        pendingTool = *t;
      }
    }
    for (const BlockCode& c : codes)
      if (c.entry->behaviour == "tool.change") {
        activeTool = pendingTool;
        toolChangeLine = line;
        u.toolChanges.push_back({program, line, activeTool, activeTool});
      }
    // Spindle starts after the block's tool change: M codes first, then cycles (as written before).
    for (char letter : {'M', 'G'})
      for (const BlockCode& c : codes)
        if (c.letter == letter && startsSpindle(c.entry->behaviour))
          u.spindleStarts.push_back({program, line, codeLabel(c.letter, c.value), activeTool,
                                     activeTool ? toolChangeLine : 0});
    if (h && *h != 0) {
      if (*h < 0) u.problems.push_back({program, line, "H word is not a whole number"});
      else u.lengthOffsets.push_back({program, line, *h, activeTool});
    }
    if (d && *d != 0) {
      if (*d < 0) u.problems.push_back({program, line, "D word is not a whole number"});
      else u.diameterOffsets.push_back({program, line, *d, activeTool});
    }
    for (const BlockCode& c : codes) {
      // Offset changes (G10) are modelled: the interpreter records each change and the machine
      // model applies it (machine_sim.h). Offsets the program selects must still be in the job.
      const std::string& b = c.entry->behaviour;
      if (b == "wcs.select") {
        if (const controller::Resolved* r = param(*c.entry, "register"); r && r->value.kind == controller::ParamValue::Kind::kText)
          u.workOffsets.push_back({program, line, r->value.text});
      } else if (b == "wcs.select_indexed") {
        const controller::Resolved* word = param(*c.entry, "word");
        const controller::Resolved* range = param(*c.entry, "range");
        const controller::Resolved* reg = param(*c.entry, "register");
        if (!word || !range || !reg || word->value.text.size() != 1 ||
            range->value.kind != controller::ParamValue::Kind::kIntRange)
          continue;  // an incomplete entry: the interpreter refuses the code
        const char letter = word->value.text[0];
        auto v = wordValue.find(letter);
        const bool ok = v != wordValue.end() && isInteger(v->second) && v->second >= static_cast<double>(range->value.lo) &&
                        v->second <= static_cast<double>(range->value.hi);
        if (ok) u.workOffsets.push_back({program, line, withN(reg->value.text, std::llround(v->second))});
        else
          u.problems.push_back({program, line, c.entry->code + " needs " + letter + std::to_string(range->value.lo) + ".." +
                                                   letter + std::to_string(range->value.hi)});
      } else if (b == "wcs.alias_range" && !c.entry->aliasRegister.empty()) {
        u.workOffsets.push_back({program, line, c.entry->aliasRegister});
      }
    }
    // What follows runs from calls: tool unknown.
    if (any("program.end") || any("call.return")) activeTool = toolChangeLine = 0;
    // A subprogram or local subroutine call may hold a tool change (or end with a T word and a
    // tool change after it): the spindle tool after the call is not known by file order.
    if (any("call.program") || any("call.local_label")) activeTool = toolChangeLine = 0;
  }
  return u;
}

ProgramUsage scanRun(const Setup& setup, std::string_view mainText, const std::string& mainName,
                     const std::map<int, std::string>& subprograms) {
  auto dialect = machineDialect(setup.machine);
  const controller::Dialect* d = dialect.ok() ? dialect.value().get() : nullptr;
  const bool blockDelete = setup.machine.profile.blockDelete;
  ProgramUsage usage = scanProgramUsage(mainText, mainName, blockDelete, d);
  for (const auto& [n, text] : subprograms)
    mergeUsage(usage, scanProgramUsage(text, "O" + std::to_string(n), blockDelete, d));
  return usage;
}

void mergeUsage(ProgramUsage& into, const ProgramUsage& more) {
  into.toolCalls.insert(into.toolCalls.end(), more.toolCalls.begin(), more.toolCalls.end());
  into.toolChanges.insert(into.toolChanges.end(), more.toolChanges.begin(), more.toolChanges.end());
  into.spindleStarts.insert(into.spindleStarts.end(), more.spindleStarts.begin(), more.spindleStarts.end());
  into.spindleSpeeds.insert(into.spindleSpeeds.end(), more.spindleSpeeds.begin(), more.spindleSpeeds.end());
  into.lengthOffsets.insert(into.lengthOffsets.end(), more.lengthOffsets.begin(), more.lengthOffsets.end());
  into.diameterOffsets.insert(into.diameterOffsets.end(), more.diameterOffsets.begin(), more.diameterOffsets.end());
  into.workOffsets.insert(into.workOffsets.end(), more.workOffsets.begin(), more.workOffsets.end());
  into.problems.insert(into.problems.end(), more.problems.begin(), more.problems.end());
  into.blockDeleteLines.insert(into.blockDeleteLines.end(), more.blockDeleteLines.begin(), more.blockDeleteLines.end());
}

std::vector<BlockDeleteRun> blockDeleteRuns(const ControllerProfile& profile, const ProgramUsage& usage) {
  if (!profile.blockDeleteEither) return {profile.blockDelete ? BlockDeleteRun::kOn : BlockDeleteRun::kOff};
  if (usage.blockDeleteLines.empty()) return {BlockDeleteRun::kBoth};
  return {BlockDeleteRun::kOn, BlockDeleteRun::kOff};
}

Setup withBlockDelete(const Setup& setup, BlockDeleteRun run) {
  Setup s = setup;
  s.machine.profile.blockDelete = run != BlockDeleteRun::kOff;
  s.machine.profile.blockDeleteEither = false;
  // Version 4: the setting itself (the dialect is compiled from controller_settings).
  if (s.machine.version != 3) {
    auto it = s.machine.controllerSettings.find("block_delete");
    if (it != s.machine.controllerSettings.end())
      it->second = controller::SettingValue::of(run != BlockDeleteRun::kOff);
  }
  return s;
}

const char* blockDeleteRunName(BlockDeleteRun run) {
  switch (run) {
    case BlockDeleteRun::kOn: return "on";
    case BlockDeleteRun::kOff: return "off";
    case BlockDeleteRun::kBoth: return "both";
  }
  return "?";
}

const std::vector<ImplementedDialect>& implementedDialects() {
  // One row per dialect hsim implements (see prerun_check.h). The cycle list is the
  // interpreter's canned-cycle set (GcodeInterpreter isCycle).
  static const std::vector<ImplementedDialect> kDialects = {
      {ControllerFamily::kHaas,
       "Haas classic (Fanuc-style) dialect",
       {"G73", "G74", "G76", "G77", "G81", "G82", "G83", "G84", "G85", "G86", "G89"}},
  };
  return kDialects;
}

const ImplementedDialect* findImplementedDialect(ControllerFamily controller) {
  for (const ImplementedDialect& d : implementedDialects())
    if (d.controller == controller) return &d;
  return nullptr;
}

const char* issueKindName(IssueKind kind) {
  switch (kind) {
    case IssueKind::kMachineInvalid: return "machine_invalid";
    case IssueKind::kMachineMismatch: return "machine_mismatch";
    case IssueKind::kPlaceholderData: return "placeholder_data";
    case IssueKind::kUnsupportedProfile: return "unsupported_profile";
    case IssueKind::kUnsupportedController: return "unsupported_controller";
    case IssueKind::kControllerProfile: return "controller_profile";
    case IssueKind::kFormatVersion: return "format_version";
    case IssueKind::kCycleNotInDialect: return "cycle_not_in_dialect";
    case IssueKind::kRegisterNotInProfile: return "register_not_in_profile";
    case IssueKind::kUnknownTool: return "unknown_tool";
    case IssueKind::kToolNumberOutOfRange: return "tool_number_out_of_range";
    case IssueKind::kFluteLengthMissing: return "flute_length_missing";
    case IssueKind::kToolGeometryMissing: return "tool_geometry_missing";
    case IssueKind::kMissingLengthOffset: return "missing_length_offset";
    case IssueKind::kMissingDiameterOffset: return "missing_diameter_offset";
    case IssueKind::kLengthOffsetNotTool: return "length_offset_not_tool";
    case IssueKind::kDiameterOffsetNotTool: return "diameter_offset_not_tool";
    case IssueKind::kToolLengthMismatch: return "tool_length_mismatch";
    case IssueKind::kMissingWorkOffset: return "missing_work_offset";
    case IssueKind::kWorkOffsetOutsideTravel: return "work_offset_outside_travel";
    case IssueKind::kProgramScan: return "program_scan";
    case IssueKind::kG52AtStartUnset: return "g52_at_start_unset";
    case IssueKind::kReferenceToolInSpindle: return "reference_tool_in_spindle";
    case IssueKind::kSpindleSpeedAboveMax: return "spindle_speed_above_max";
  }
  return "?";
}

const char* severityName(Severity s) {
  switch (s) {
    case Severity::kError: return "error";
    case Severity::kCannotVerify: return "cannot_verify";
    case Severity::kWarning: return "warning";
  }
  return "?";
}

std::vector<Issue> prerunCheck(const Setup& setup, const ProgramUsage& usage) {
  const MachineFile& mf = setup.machine;
  const MachineDefinition& m = mf.machine;
  const JobFile& job = setup.job;
  std::vector<Issue> setupIssues;
  std::vector<Issue> programIssues;
  auto add = [&](Severity s, IssueKind k, std::string msg) { setupIssues.push_back(setupIssue(s, k, std::move(msg))); };
  auto addAt = [&](Severity s, IssueKind k, const std::string& program, int line, std::string msg) {
    programIssues.push_back(Issue{s, k, program, line, std::move(msg)});
  };

  // Machine.
  if (Status s = validate(m); !s.ok()) add(Severity::kError, IssueKind::kMachineInvalid, s.error().message);
  if (!hasKinematics(m)) add(Severity::kError, IssueKind::kMachineInvalid, "machine has no kinematics to simulate");
  for (std::size_t i = 0; i < m.bodies.size(); ++i)
    if (m.bodies[i].mesh.triangleCount() == 0)
      add(Severity::kError, IssueKind::kMachineInvalid,
          "machine body \"" + m.bodies[i].name + "\" has no mesh (STL not loaded?)");
  // Controller. The dialect the machine file means (machineDialect): version 3 is the Haas classic
  // profile, version 4 the profile the file names. nullptr when it does not compile, or for a /3
  // file whose controller is not Haas (it means no dialect hsim has).
  std::shared_ptr<const controller::Dialect> dialect;
  if (mf.version == 3) {
    // Version 3: hsim simulates only a dialect it implements (implementedDialects(), the one place
    // that lists them). Any other controller may read the program differently from what the
    // interpreter models, so nothing it says can be checked.
    const ImplementedDialect* implemented = findImplementedDialect(m.controller);
    if (!implemented) {
      std::string known;
      for (const ImplementedDialect& d : implementedDialects())
        known += (known.empty() ? "" : ", ") + std::string("\"") + controllerFamilyName(d.controller) + "\" (" + d.name + ")";
      add(Severity::kCannotVerify, IssueKind::kUnsupportedController,
          std::string("machine controller \"") + controllerFamilyName(m.controller) +
              "\": hsim implements no G-code dialect for this controller, so it cannot tell what the control will do "
              "with the program (implemented: " + known + ")");
    } else {
      // capabilities.cycles is a post setting (which cycles the post writes); it never changes what
      // hsim simulates, but it must be a subset of the cycles the control's dialect implements
      // (RFC 0011 decision 3).
      for (const std::string& c : m.capabilities.cycles)
        if (std::find(implemented->cycles.begin(), implemented->cycles.end(), c) == implemented->cycles.end()) {
          std::string list;
          for (const std::string& k : implemented->cycles) list += (list.empty() ? "" : " ") + k;
          add(Severity::kCannotVerify, IssueKind::kCycleNotInDialect,
              "capabilities.cycles names \"" + c + "\", which the " + implemented->name +
                  " does not implement (it implements: " + list +
                  "); the post could write a cycle the control would refuse");
        }
      // RFC 0010 section 4: the rotary keys (wrap, interpolation, rapid path) exist only in /4, so
      // a /3 file cannot say how its rotary axes move.
      if (std::any_of(m.links.begin(), m.links.end(), [](const Link& l) { return l.joint.type == JointType::kRotary; }))
        add(Severity::kCannotVerify, IssueKind::kFormatVersion,
            "rotary machine needs hsim.machine/4: a version 3 file cannot say how its rotary axes move (rotary, "
            "rapid_path)");
      auto d = machineDialect(mf);
      if (d.ok()) dialect = d.value();
      else add(Severity::kCannotVerify, IssueKind::kControllerProfile, d.error().message);
    }
  } else {
    // Version 4: the named profile must load and compile with the file's settings (RFC 0011
    // section 1; replaces RFC 0010 card V19's "refuse every controller but haas").
    auto d = machineDialect(mf);
    if (!d.ok()) {
      add(Severity::kCannotVerify, IssueKind::kControllerProfile, d.error().message);
    } else {
      dialect = d.value();
      if (Status c = controller::checkPostCycles(*dialect, m.capabilities.cycles); !c.ok())
        add(Severity::kCannotVerify, IssueKind::kCycleNotInDialect,
            c.error().message + "; the post could write a cycle the control would refuse");
    }
  }
  // The job's registers against the control's (RFC 0011 section 1): work offset names and H / D
  // numbers. A /3 job read with the Haas names and ranges always passes on a Haas profile.
  if (dialect) {
    const std::string profileName = "the controller profile \"" + dialect->id + "\"";
    if (dialect->workOffsetsUnset) {
      if (!job.workOffsets.empty())
        add(Severity::kCannotVerify, IssueKind::kRegisterNotInProfile,
            profileName + " does not say which work offsets the control has (registers.work_offsets unset), so the "
            "job's work offsets cannot be checked");
    } else {
      for (const WorkOffset& w : job.workOffsets)
        if (std::find(dialect->workOffsets.begin(), dialect->workOffsets.end(), w.code) == dialect->workOffsets.end())
          add(Severity::kError, IssueKind::kRegisterNotInProfile,
              "work_offsets \"" + w.code + "\" is not a work offset of " + profileName + " (registers.work_offsets)");
    }
    auto checkRange = [&](const controller::Resolved& range, char letter, const std::map<int, OffsetRegister>& regs,
                          const char* key) {
      if (regs.empty()) return;
      const std::string what = std::string(1, static_cast<char>(std::tolower(letter)));
      if (range.unset() || range.value.kind != controller::ParamValue::Kind::kIntRange) {
        add(Severity::kCannotVerify, IssueKind::kRegisterNotInProfile,
            profileName + " does not give the control's " + std::string(1, letter) + " register range (registers." + what +
                " unset), so " + key + " cannot be checked");
        return;
      }
      for (const auto& [n, r] : regs)
        if (n < range.value.lo || n > range.value.hi)
          add(Severity::kError, IssueKind::kRegisterNotInProfile,
              std::string(key) + " " + reg(letter, n) + " is outside the control's " + std::string(1, letter) +
                  " registers " + std::to_string(range.value.lo) + ".." + std::to_string(range.value.hi) + " (" +
                  profileName + ", registers." + what + ")");
    };
    checkRange(dialect->hRegisters, 'H', job.lengthOffsets, "length_offsets");
    checkRange(dialect->dRegisters, 'D', job.diameterOffsets, "diameter_offsets");
  }
  if (job.machineId != mf.id)
    add(Severity::kError, IssueKind::kMachineMismatch,
        "job is for machine \"" + job.machineId + "\", machine file is \"" + mf.id + "\"");
  for (const Placeholder& p : mf.placeholders)
    add(Severity::kCannotVerify, IssueKind::kPlaceholderData,
        "machine value " + p.field + " is a PLACEHOLDER, not a measurement" + (p.note.empty() ? "" : ": " + p.note));
  for (const Placeholder& p : job.placeholders)
    add(Severity::kCannotVerify, IssueKind::kPlaceholderData,
        "job value " + p.field + " is a PLACEHOLDER, not a value read off the control" +
            (p.note.empty() ? "" : ": " + p.note));

  // G52 left on the control (Setting 33 HAAS keeps it through power-up, RESET and M30).
  if (!job.g52AtStart)
    add(Severity::kCannotVerify, IssueKind::kG52AtStartUnset,
        "g52_at_start is \"unset\": the control keeps a G52 shift through power-up, RESET and M30 (Setting 33 "
        "HAAS), so every position depends on it; read G52 off the work offset page and enter it (usually [0, 0, 0])");

  // Tools in the job.
  for (const Tool& t : job.tools) {
    const std::string name = "T" + std::to_string(t.number) + " (" + t.id.value + ")";
    if (t.number < 1 || t.number > m.toolCapacity)
      add(Severity::kError, IssueKind::kToolNumberOutOfRange,
          name + ": tool number outside the machine's 1.." + std::to_string(m.toolCapacity));
    const Cutter& c = t.assembly.cutter;
    if (!(c.fluteLength > 0.0))
      add(Severity::kError, IssueKind::kFluteLengthMissing, name + ": flute length missing (non-flute contact depends on it)");
    if (!(c.shankDiameter > 0.0) || !(c.overallLength > 0.0) || !(t.assembly.stickOut > 0.0) ||
        !(t.assembly.gaugeLength > 0.0) || t.assembly.holder.profile.empty())
      add(Severity::kError, IssueKind::kToolGeometryMissing,
          name + ": shank diameter, overall length, stick-out, gauge length, and holder profile are all required");
  }

  // Where the program first selects each work offset (file order of the scan: main program
  // first, then subprograms). An offset issue is reported on that line, so the operator sees
  // which block will use the bad offset; an offset the program never names stays a setup issue
  // (line 0).
  std::map<std::string, const WorkOffsetUse*> firstUse;
  for (const WorkOffsetUse& w : usage.workOffsets) firstUse.emplace(w.code, &w);
  // `hUse`: for the Z check, the first use of the H involved. The Z problem exists only once both
  // the offset and the H are in effect, so it goes on the later of the two lines when both are in
  // one program (the G43 line in the usual "G54 ... G43 H1 Z25." order), else on the H line.
  auto addOffsetIssue = [&](const std::string& code, std::string msg, const WordUse* hUse = nullptr) {
    auto it = firstUse.find(code);
    const WorkOffsetUse* w = it == firstUse.end() ? nullptr : it->second;
    if (hUse && (!w || w->program != hUse->program || w->line < hUse->line))
      addAt(Severity::kError, IssueKind::kWorkOffsetOutsideTravel, hUse->program, hUse->line, std::move(msg));
    else if (w)
      addAt(Severity::kError, IssueKind::kWorkOffsetOutsideTravel, w->program, w->line, std::move(msg));
    else
      add(Severity::kError, IssueKind::kWorkOffsetOutsideTravel, std::move(msg));
  };

  // Work offsets inside X/Y travel.
  for (const WorkOffset& w : job.workOffsets) {
    if (!within(w.value.x, m.x))
      addOffsetIssue(w.code, w.code + " X" + fmt(w.value.x) + " is outside X travel " + travel(m.x));
    if (!within(w.value.y, m.y))
      addOffsetIssue(w.code, w.code + " Y" + fmt(w.value.y) + " is outside Y travel " + travel(m.y));
  }

  // Program: tools called.
  for (const WordUse& t : usage.toolCalls)
    if (t.value != 0 && !findTool(job, t.value))
      addAt(Severity::kError, IssueKind::kUnknownTool, t.program, t.line,
            "T" + std::to_string(t.value) + " is called but the job has no such tool");

  // Program: H and D registers.
  const ShopRules& rules = mf.shopRules;
  for (const WordUse& h : usage.lengthOffsets) {
    auto it = job.lengthOffsets.find(h.value);
    if (it == job.lengthOffsets.end() || it->second.total() == 0.0)
      addAt(Severity::kError, IssueKind::kMissingLengthOffset, h.program, h.line,
            reg('H', h.value) + (it == job.lengthOffsets.end() ? " is not set in the job" : " is zero (not set)"));
    if (rules.hMustMatchT) {
      if (h.activeTool == 0)
        addAt(Severity::kCannotVerify, IssueKind::kLengthOffsetNotTool, h.program, h.line,
              reg('H', h.value) + ": the tool in the spindle is not known here, so the H = T rule cannot be checked");
      else if (h.activeTool != h.value)
        addAt(Severity::kError, IssueKind::kLengthOffsetNotTool, h.program, h.line,
              reg('H', h.value) + " with T" + std::to_string(h.activeTool) + " in the spindle (shop rule: H must equal T)");
    }
  }
  for (const WordUse& d : usage.diameterOffsets) {
    auto it = job.diameterOffsets.find(d.value);
    if (it == job.diameterOffsets.end() || it->second.total() == 0.0)
      addAt(Severity::kError, IssueKind::kMissingDiameterOffset, d.program, d.line,
            reg('D', d.value) + (it == job.diameterOffsets.end() ? " is not set in the job" : " is zero (not set)"));
    if (rules.dMustMatchT) {
      if (d.activeTool == 0)
        addAt(Severity::kCannotVerify, IssueKind::kDiameterOffsetNotTool, d.program, d.line,
              reg('D', d.value) + ": the tool in the spindle is not known here, so the D = T rule cannot be checked");
      else if (d.activeTool != d.value)
        addAt(Severity::kError, IssueKind::kDiameterOffsetNotTool, d.program, d.line,
              reg('D', d.value) + " with T" + std::to_string(d.activeTool) + " in the spindle (shop rule: D must equal T)");
    }
  }

  // Program: work offsets defined, and Z0 reachable with every H the program uses.
  std::set<std::string> usedCodes;
  for (const WorkOffsetUse& w : usage.workOffsets) {
    if (!findWorkOffset(job, w.code))
      addAt(Severity::kError, IssueKind::kMissingWorkOffset, w.program, w.line, w.code + " is used but not set in the job");
    usedCodes.insert(w.code);
  }
  // A program that never states a work offset runs in the control's power-up offset (the dialect's
  // power_up.work_offset; G54 on the Haas classic control). Not known (no dialect, or unset): it
  // could be any of them, so every work offset is checked.
  if (usedCodes.empty()) {
    const controller::Resolved* pu = nullptr;
    if (dialect) {
      auto it = dialect->powerUp.find("work_offset");
      if (it != dialect->powerUp.end() && it->second.value.kind == controller::ParamValue::Kind::kText) pu = &it->second;
    }
    if (pu) usedCodes.insert(pu->value.text);
    else if (mf.version == 3) usedCodes.insert("G54");  // a /3 file means the Haas classic control
    else
      for (const WorkOffset& w : job.workOffsets) usedCodes.insert(w.code);
  }
  std::map<int, const WordUse*> usedH;  // H register -> first use
  for (const WordUse& h : usage.lengthOffsets) usedH.emplace(h.value, &h);
  for (const WorkOffset& w : job.workOffsets) {
    if (!usedCodes.count(w.code)) continue;
    for (const auto& [hn, hUse] : usedH) {
      auto it = job.lengthOffsets.find(hn);
      if (it == job.lengthOffsets.end()) continue;
      const double gaugeZ = w.value.z + it->second.total();  // gauge line at program Z0
      if (!within(gaugeZ, m.z))
        addOffsetIssue(w.code, w.code + " Z" + fmt(w.value.z) + " with " + reg('H', hn) + " " + fmt(it->second.total()) +
                                   " puts the gauge line at machine Z" + fmt(gaugeZ) + " for program Z0, outside Z travel " +
                                   travel(m.z),
                       hUse);
    }
  }

  // Program: tool length check. The control puts the gauge line at Z + work.z + H; the real tool
  // hangs L = gauge length below it. With H measured as the tool reference says (H = S + L, S = 0
  // for "tool_length"), H - S must equal L. A difference is exactly how far the real tip is off
  // from where the program expects it (a wrong H, a wrong tool in the pocket, or a wrong S).
  // Reported once per (H, spindle tool) pair, on its first line.
  const ToolLengthReference& lref = job.toolLengthReference;
  const double s0 = lref.offset();
  // "minus setter top Z -305" / "plus reference length 150": how H becomes a tool length.
  const std::string sTerm =
      lref.kind == ToolLengthReferenceKind::kTableSetter     ? " minus setter top Z " + fmt(s0)
      : lref.kind == ToolLengthReferenceKind::kReferenceTool ? " plus reference tool T" + std::to_string(lref.referenceTool) +
                                                                   " length " + fmt(-s0)
                                                             : std::string();
  // Reference tool: every H is measured from it, so its own H must read 0 (geometry + wear), and
  // if the job describes it as a tool its gauge length must be the reference length. Either
  // mismatch moves every tool by the same amount.
  if (lref.kind == ToolLengthReferenceKind::kReferenceTool) {
    const int rt = lref.referenceTool;
    auto it = job.lengthOffsets.find(rt);
    if (it != job.lengthOffsets.end() && !(std::fabs(it->second.total()) <= job.lengthCheckTolerance))
      add(Severity::kError, IssueKind::kToolLengthMismatch,
          reg('H', rt) + " " + fmt(it->second.total()) + ": T" + std::to_string(rt) +
              " is the reference tool, so its H must be 0 (tolerance " + fmt(job.lengthCheckTolerance) +
              " mm); every other H is measured from it, so every tool would be off by this much");
    const Tool* t = findTool(job, rt);
    if (t && t->assembly.gaugeLength > 0.0 &&
        !(std::fabs(t->assembly.gaugeLength - lref.referenceGaugeLength) <= job.lengthCheckTolerance))
      add(Severity::kError, IssueKind::kToolLengthMismatch,
          "T" + std::to_string(rt) + " (" + t->id.value + ") has gauge length " + fmt(t->assembly.gaugeLength) +
              " mm, but tool_length_reference gives the reference tool length " + fmt(lref.referenceGaugeLength) +
              " mm");
  }
  std::set<std::pair<int, int>> lengthChecked;
  for (const WordUse& h : usage.lengthOffsets) {
    if (!lengthChecked.insert({h.value, h.activeTool}).second) continue;
    auto it = job.lengthOffsets.find(h.value);
    if (it == job.lengthOffsets.end() || it->second.total() == 0.0) continue;  // missing_length_offset
    if (h.activeTool == 0) {
      addAt(Severity::kCannotVerify, IssueKind::kToolLengthMismatch, h.program, h.line,
            reg('H', h.value) + ": the tool in the spindle is not known here, so its length cannot be checked against H");
      continue;
    }
    const Tool* t = findTool(job, h.activeTool);
    if (!t || !(t->assembly.gaugeLength > 0.0)) continue;  // unknown_tool / tool_geometry_missing
    const double implied = it->second.total() - s0;
    const double real = t->assembly.gaugeLength;
    if (!(std::fabs(implied - real) <= job.lengthCheckTolerance))
      addAt(Severity::kError, IssueKind::kToolLengthMismatch, h.program, h.line,
            reg('H', h.value) + " " + fmt(it->second.total()) +
                sTerm + " gives tool length " + fmt(implied) + " mm, but T" + std::to_string(t->number) + " (" + t->id.value + ") has gauge length " + fmt(real) +
                " mm (difference " + fmt(implied - real) + " mm, tolerance " + fmt(job.lengthCheckTolerance) +
                " mm): the real tool tip would be " + fmt(std::fabs(implied - real)) + " mm " +
                (implied > real ? "above" : "below") + " where the program expects it");
  }

  // Program: the reference tool (a probe or indicator such as a Haimer) must never turn. A
  // spindle start where the scan does not know the spindle tool (no M06 before it in its text,
  // after an M97/M98 call, in a subprogram) is "cannot verify": the tool may be the reference
  // tool (left in by the last program, or loaded in a call). The machine model (V4) checks the
  // tool it follows on every motion with the spindle on.
  if (lref.kind == ToolLengthReferenceKind::kReferenceTool && lref.referenceTool > 0) {
    const int rt = lref.referenceTool;
    const std::string name = "T" + std::to_string(rt);
    for (const SpindleStart& st : usage.spindleStarts) {
      if (st.activeTool == rt)
        addAt(Severity::kError, IssueKind::kReferenceToolInSpindle, st.program, st.line,
              st.code + " turns the spindle with " + name +
                  " in it, but " + name + " is the reference tool (tool_length_reference): a probe or indicator "
                  "must not spin; load a cutting tool first");
      else if (st.activeTool == 0)
        addAt(Severity::kCannotVerify, IssueKind::kReferenceToolInSpindle, st.program, st.line,
              st.code + " turns the spindle, but the tool in it is not known here (no M06 before this block in "
                  "file order, or a subprogram call since): it may be " + name +
                  ", the reference tool (tool_length_reference), which must not spin");
    }
    for (const WordUse& c : usage.toolChanges) {
      if (c.value != rt) continue;
      const bool spun = std::any_of(usage.spindleStarts.begin(), usage.spindleStarts.end(), [&](const SpindleStart& st) {
        return st.activeTool == rt && st.program == c.program && st.toolChangeLine == c.line;
      });
      if (!spun)
        addAt(Severity::kWarning, IssueKind::kReferenceToolInSpindle, c.program, c.line,
              "M06 loads " + name + ", the reference tool (tool_length_reference), and the spindle is not started "
                  "with it in: fine for probing or indicating, but hsim does not model probe or indicator moves, "
                  "so check them yourself");
    }
  }

  // Program: spindle speed above the machine's maximum (founder decision: an error; the control
  // would not run the commanded speed, so the program is not what was meant).
  for (const SpeedUse& sp : usage.spindleSpeeds)
    if (sp.rpm > m.maxSpindleRpm)
      addAt(Severity::kError, IssueKind::kSpindleSpeedAboveMax, sp.program, sp.line,
            "S" + fmt(sp.rpm) + " is above the machine's maximum spindle speed " + fmt(m.maxSpindleRpm) +
                " rpm (max_spindle_rpm)");

  for (const ScanProblem& p : usage.problems)
    addAt(Severity::kCannotVerify, IssueKind::kProgramScan, p.program, p.line,
          "pre-run checks cannot read this line: " + p.reason);

  std::stable_sort(setupIssues.begin(), setupIssues.end(),
                   [](const Issue& a, const Issue& b) { return a.kind < b.kind; });
  std::stable_sort(programIssues.begin(), programIssues.end(), [](const Issue& a, const Issue& b) {
    return std::tie(a.program, a.line, a.kind) < std::tie(b.program, b.line, b.kind);
  });
  setupIssues.insert(setupIssues.end(), programIssues.begin(), programIssues.end());
  return setupIssues;
}

Result<SimulationInputs> buildSimulationInputs(const Setup& setup, const std::map<int, std::string>& subprogramTexts) {
  const ControllerProfile& p = setup.machine.profile;
  // Fail closed: "either" is two runs, never one. The caller picks each position (withBlockDelete).
  if (p.blockDeleteEither)
    return makeError(ErrorCode::kInvalidArgument,
                     "block_delete is \"either\": the program must be checked with the switch on and off "
                     "(choose a position per run with withBlockDelete)");
  SimulationInputs in;
  InterpOptions& o = in.options;
  // The controller (v3_dialect.h): a /3 file means the Haas classic profile with its
  // controller_profile values, a /4 file the profile it names (attached by the caller) with its
  // controller_settings. Every setting the interpreter reads (units, cycle clearances, comp, dwell
  // units, G28 / G53 tool length, block delete switch of this run...) comes from it; values in the
  // files are in mm.
  auto dialect = setup.machine.version == 3 ? v3Dialect(setup.machine) : machineDialect(setup.machine);
  if (!dialect.ok()) return dialect.error();
  o.dialect = dialect.value();
  // Rotary axes (/4 files, RFC 0010 section 4): how each moves, and the rapid path. A /3 file has
  // none (its rotary machine is "cannot verify" before the run).
  o.rotaryAxes = setup.machine.rotary;
  o.rapidPath = setup.machine.rapidPath;
  // Machine home in program coordinates after G28 (so G91 words after G28 can be placed): the
  // job's work offsets, G52 at start (unset: home stays unknown) and H values (geometry + wear).
  for (const WorkOffset& w : setup.job.workOffsets) o.homeWorkOffsets[w.code] = w.value;
  o.homeG52AtStart = setup.job.g52AtStart;
  for (const auto& [n, r] : setup.job.lengthOffsets) o.homeLengthOffsets[n] = r.total();
  // V4 places G53 moves (machine coordinates) and applies G10 / G52 / G92 offset changes.
  o.allowMachineCoordinateMoves = true;
  o.allowOffsetChanges = true;
  for (const auto& [n, r] : setup.job.diameterOffsets) o.dOffsets[n] = r.total();

  for (const auto& [n, text] : subprogramTexts) {
    bool listed = false;
    for (const SubprogramRef& s : setup.job.subprograms) listed = listed || s.number == n;
    if (!listed)
      return makeError(ErrorCode::kInvalidArgument, "subprogram O" + std::to_string(n) + " is not listed in the job");
    o.subprograms[n] = text;
  }
  for (const SubprogramRef& s : setup.job.subprograms)
    if (!subprogramTexts.count(s.number))
      return makeError(ErrorCode::kNotFound,
                       "subprogram O" + std::to_string(s.number) + " (" + s.path + ") was not provided");

  for (const Tool& t : setup.job.tools) in.assemblies[t.number] = t.assembly;
  return in;
}

}  // namespace cam::sim::setup
