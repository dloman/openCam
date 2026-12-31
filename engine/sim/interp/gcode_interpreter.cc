// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Haas dialect interpreter (V1 / V6). Safety-critical: every behaviour below either follows the
// Haas mill documentation or is marked ASSUMPTION (for the machinist to confirm on the shop's
// control) or refused with "(cannot verify)".
//
// Source used for the Haas behaviour: the Haas Automation "Mill Programming Workbook", January 2005
// (classic control), referred to below as [WB p.N]. Facts taken from it:
//   - Only one M code per block; M codes run after everything else in the block [WB p.19-20].
//   - M00 stops the spindle and turns off the coolant [WB p.19]; M01 acts as M00 when OPT STOP is
//     on [WB p.19]. M06 stops the spindle and turns off the coolant [WB p.19].
//   - G04 P: no fraction part = milliseconds, with a fraction = seconds [WB p.46] (still a setting,
//     dwell p_without_decimal, because the shop's software may differ).
//   - G28 without axis words sends all axes straight to machine zero; G28 ignores the tool length
//     offset [WB p.47]. G28 G91 Z0 goes straight home [WB p.47].
//   - G53 is non-modal; cancel the tool length offset (G49) with it [WB p.44, p.48].
//   - G52 (Setting 33 HAAS) acts as the Fanuc local shift but is not cleared at power-up, RESET or
//     M30; cleared by "G52 X0 and/or Y0 and/or Z0" or by G92 [WB p.44].
//   - G110-G129 are the same offsets as G154 P1-P20; before software 12.02 G154 was a five-axis
//     tapping cycle [WB p.43].
//   - G12/G13: words X Y Z I K Q L D F; G12 implies G42, G13 implies G41; D0 = no compensation;
//     "the cuts are performed entirely with circular motions"; Z (or the G91 Z increment, L times)
//     at the F feed; the tool stays in the pocket at the end [WB p.49-52].
//   - Canned cycles: L0 on the cycle block = no cycle until the next position; L repeats only make
//     sense in G91 [WB p.70]. G00/G01 cancel a canned cycle [WB p.17]. Setting 28 ON: the defining
//     block without X/Y runs one cycle [WB p.71]. ASSUMPTION, checked for the shop: Setting 28 is
//     ON on the shop's control (settings page photos, docs/hsim/shop-haas-settings.md), and the
//     interpreter always models ON (see doCycle). G98 returns to the Z where the cycle was first
//     defined [WB p.72].
//   - G73/G83: Q, or I (first peck) J (reduction) K (minimum); P dwell at depth [WB p.75, p.88].
//     Setting 22 is the G83 re-approach clearance above the last peck [WB p.75].
//   - G76: P dwell, shift Q in the Setting 27 direction, or I/J shift [WB p.93]. G77: stop, shift,
//     rapid in, shift, spindle on, bore up, stop, shift, rapid out [WB p.94].
//   - G70/G71/G72: angles from 3 o'clock CCW, a canned cycle must be active, the cycle and the
//     pattern may share a block (then no hole at the start position) [WB p.95-98].
//
// RFC 0011 card C3: the codes, modal groups, letters, lexical rules and power-up modes come from the
// controller profile (InterpOptions::dialect); the switches below dispatch on catalogue behaviours
// (Op), and each case body is that behaviour's implementation. The workbook facts above are what
// the Haas profile's behaviours were written from. Message text is unchanged by C3 (parity gate):
// codes the message names as fixed text stay as they were until card C8 rewords messages; codes and
// ranges the code used to compute come from the dialect.
//
// RFC 0011 card C4: every setting value comes from the dialect too, read from the parameter of the
// code that needs it (param() below; G83's reapproach_clearance, G41's d_measure...). There is no
// built-in dialect and no default value. Messages name a setting by the profile's label ("Setting
// 40"), which reproduces the earlier text exactly for the Haas profile; a message that named no
// Haas setting keeps its text until card C8.
#include "engine/sim/interp/gcode_interpreter.h"

#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/cutter_comp.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include "engine/types/units.h"

namespace cam::sim {

const char* refusalKindName(RefusalKind kind) {
  switch (kind) {
    case RefusalKind::kNone: return "none";
    case RefusalKind::kSyntax: return "syntax";
    case RefusalKind::kUnsupportedWord: return "unsupported_word";
    case RefusalKind::kUnsupportedCode: return "unsupported_code";
    case RefusalKind::kNeedsMachineSetting: return "needs_machine_setting";
    case RefusalKind::kNotEnabled: return "not_enabled";
    case RefusalKind::kCannotVerify: return "cannot_verify";
    case RefusalKind::kUnusedWord: return "unused_word";
    case RefusalKind::kControlAlarm: return "control_alarm";
    case RefusalKind::kUnknownPosition: return "unknown_position";
    case RefusalKind::kUnitsMismatch: return "units_mismatch";
    case RefusalKind::kArcPlaneWords: return "arc_plane_words";
    case RefusalKind::kArcGeometry: return "arc_geometry";
    case RefusalKind::kCutterComp: return "cutter_comp";
    case RefusalKind::kSubprogramNotFound: return "subprogram_not_found";
    case RefusalKind::kSubprogramFlow: return "subprogram_flow";
    case RefusalKind::kRunawayProgram: return "runaway_program";
    case RefusalKind::kToolLengthNoH: return "tool_length_no_h";
    case RefusalKind::kCutterCompInterference: return "cutter_comp_interference";
  }
  return "unknown";
}

namespace {

// The serial output statement "<keyword>[text]" of a dialect (lexical serial_output_keyword, form
// plain_text_only); findDprnt is it with the Haas keyword, for the scanners that do not read the
// dialect yet (RFC 0011 card C6).
std::optional<DprntStatement> findSerialOutput(std::string_view block, std::string_view keyword) {
  if (keyword.empty()) return std::nullopt;
  std::string up(block);
  for (char& c : up) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  const std::size_t at = up.find(keyword);
  if (at == std::string::npos) return std::nullopt;
  DprntStatement d;
  d.start = at;
  std::size_t i = at + keyword.size();
  while (i < block.size() && block[i] == ' ') ++i;
  if (i >= block.size() || block[i] != '[') return d;  // not the modelled form
  const std::size_t close = block.rfind(']');
  if (close == std::string_view::npos || close < i) return d;
  for (std::size_t k = close + 1; k < block.size(); ++k)
    if (!std::isspace(static_cast<unsigned char>(block[k]))) return d;
  const std::string_view text = block.substr(i + 1, close - i - 1);
  if (text.find_first_of("#[]") != std::string_view::npos) return d;
  d.plainText = true;
  d.text = std::string(text);
  return d;
}

}  // namespace

std::optional<DprntStatement> findDprnt(std::string_view block) { return findSerialOutput(block, "DPRNT"); }

namespace {

using K = RefusalKind;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kEps = 1e-12;
bool known(double v) { return !std::isnan(v); }
Vec3 nanVec() { return {kNaN, kNaN, kNaN}; }

struct Block {
  std::vector<double> g;            // G codes (may be several)
  std::vector<double> m;
  std::map<char, double> words;     // all other letters, at most once each
  std::set<char> decimal;           // letters whose number was written with a decimal point
  std::optional<std::string> dprnt;  // a plain DPRNT[text] statement (findDprnt): its text
  bool empty() const { return g.empty() && m.empty() && words.empty() && !dprnt; }
  std::optional<double> get(char c) const {
    auto it = words.find(c);
    if (it == words.end()) return std::nullopt;
    return it->second;
  }
};

Error lineError(int line, const std::string& msg) { return detail::locatedError("", line, msg); }

// ------------------------------------------------------------------ the dialect (RFC 0011)
namespace ctl = ::cam::sim::controller;
using PK = ctl::ParamValue::Kind;

// What a code does: the catalogue behaviours this interpreter implements
// (engine/sim/controller/behaviour_catalogue.h). The interpreter switches on these, never on code
// numbers.
enum class Op {
  kUnimplemented,  // a catalogue behaviour this interpreter does not implement (refused)
  kRefuse,         // "refuse": the profile's reason
  kUnset,          // "unset": the meaning is not confirmed
  // Acting as G codes (before and with the block's motion).
  kRapid, kLinear, kArc, kCycleCancel, kDwell,
  kPlaneXY, kPlaneXZ, kPlaneYZ, kUnitsInch, kUnitsMm, kAbsolute, kIncremental, kFeedPerMinute,
  kWcsSelect, kWcsIndexed, kWcsAlias, kMachineCoords, kHome, kProgramSet, kLocalShift, kCoordinateSet,
  kLengthPositive, kLengthCancel, kCompCancel, kCompLeft, kCompRight,
  kDrill, kDrillDwell, kPeckChipBreak, kPeckFullRetract, kTapRigid, kFineBore, kBackBore, kReam, kBoreStop,
  kBoreDwell, kReturnInitial, kReturnR, kBoltCircle, kBoltArc, kBoltLine, kPocket, kLookahead, kSmoothing,
  // Acting as M codes (one per block, after the motion).
  kStop, kOptionalStop, kEnd, kCallLocal, kCallProgram, kReturn, kSpindleCw, kSpindleCcw, kSpindleStop,
  kSpindleOrient, kFloodOn, kFloodOff, kThroughSpindleOn, kThroughSpindleOff, kToolChange,
};

struct OpInfo {
  std::string_view behaviour;
  Op op;
  bool mSlot;  // acts in the block's M-code slot (after the motion)
};

constexpr OpInfo kOps[] = {
    {"motion.rapid", Op::kRapid, false},
    {"motion.linear", Op::kLinear, false},
    {"motion.arc", Op::kArc, false},
    {"motion.cycle_cancel", Op::kCycleCancel, false},
    {"dwell", Op::kDwell, false},
    {"plane.xy", Op::kPlaneXY, false},
    {"plane.xz", Op::kPlaneXZ, false},
    {"plane.yz", Op::kPlaneYZ, false},
    {"units.inch", Op::kUnitsInch, false},
    {"units.mm", Op::kUnitsMm, false},
    {"distance.absolute", Op::kAbsolute, false},
    {"distance.incremental", Op::kIncremental, false},
    {"feed.per_minute", Op::kFeedPerMinute, false},
    {"wcs.select", Op::kWcsSelect, false},
    {"wcs.select_indexed", Op::kWcsIndexed, false},
    {"wcs.alias_range", Op::kWcsAlias, false},
    {"machine_coords", Op::kMachineCoords, false},
    {"home.reference_return", Op::kHome, false},
    {"offset.program_set", Op::kProgramSet, false},
    {"offset.local_shift", Op::kLocalShift, false},
    {"offset.coordinate_set", Op::kCoordinateSet, false},
    {"length.positive", Op::kLengthPositive, false},
    {"length.cancel", Op::kLengthCancel, false},
    {"comp.cancel", Op::kCompCancel, false},
    {"comp.left", Op::kCompLeft, false},
    {"comp.right", Op::kCompRight, false},
    {"cycle.drill", Op::kDrill, false},
    {"cycle.drill_dwell", Op::kDrillDwell, false},
    {"cycle.peck_chip_break", Op::kPeckChipBreak, false},
    {"cycle.peck_full_retract", Op::kPeckFullRetract, false},
    {"cycle.tap_rigid", Op::kTapRigid, false},
    {"cycle.fine_bore", Op::kFineBore, false},
    {"cycle.back_bore", Op::kBackBore, false},
    {"cycle.ream", Op::kReam, false},
    {"cycle.bore_stop", Op::kBoreStop, false},
    {"cycle.bore_dwell", Op::kBoreDwell, false},
    {"cycle.return_initial", Op::kReturnInitial, false},
    {"cycle.return_r", Op::kReturnR, false},
    {"pattern.bolt_circle", Op::kBoltCircle, false},
    {"pattern.bolt_arc", Op::kBoltArc, false},
    {"pattern.bolt_line", Op::kBoltLine, false},
    {"pocket.circular", Op::kPocket, false},
    {"lookahead.limit", Op::kLookahead, false},
    {"smoothing.note", Op::kSmoothing, false},
    {"program.stop", Op::kStop, true},
    {"program.optional_stop", Op::kOptionalStop, true},
    {"program.end", Op::kEnd, true},
    {"call.local_label", Op::kCallLocal, true},
    {"call.program", Op::kCallProgram, true},
    {"call.return", Op::kReturn, true},
    {"spindle.cw", Op::kSpindleCw, true},
    {"spindle.ccw", Op::kSpindleCcw, true},
    {"spindle.stop", Op::kSpindleStop, true},
    {"spindle.orient", Op::kSpindleOrient, true},
    {"coolant.flood_on", Op::kFloodOn, true},
    {"coolant.flood_off", Op::kFloodOff, true},
    {"coolant.through_spindle_on", Op::kThroughSpindleOn, true},
    {"coolant.through_spindle_off", Op::kThroughSpindleOff, true},
    {"tool.change", Op::kToolChange, true},
};

bool isCycleOp(Op op) {
  switch (op) {
    case Op::kDrill: case Op::kDrillDwell: case Op::kPeckChipBreak: case Op::kPeckFullRetract: case Op::kTapRigid:
    case Op::kFineBore: case Op::kBackBore: case Op::kReam: case Op::kBoreStop: case Op::kBoreDwell:
      return true;
    default:
      return false;
  }
}

// One code of the dialect, ready for dispatch.
struct Code {
  Op op = Op::kUnimplemented;
  bool mSlot = false;
  int x10 = 0;
  std::string name;                      // canonical, "G81", "G43.4", "M30"
  const ctl::DialectCode* entry = nullptr;
  bool cycle() const { return isCycleOp(op); }
  // The code number in the public int fields (Motion::cycleCode, patternCode, InterpEvent::cycleCode).
  int number() const { return x10 / 10; }
  bool reads(char word) const { return entry->words.find(word) != std::string::npos; }
};

// A parameter of a code as compiled: a literal, or the value of the machine setting it refers to
// (Resolved::setting, ::label). nullptr when the profile does not give it.
const ctl::Resolved* param(const Code& c, const char* name) {
  auto it = c.entry->params.find(name);
  return it == c.entry->params.end() ? nullptr : &it->second;
}
// Its text (an enum value), "" when absent, unset or not text.
std::string paramText(const Code& c, const char* name) {
  const ctl::Resolved* r = param(c, name);
  return r && r->value.kind == PK::kText ? r->value.text : std::string();
}
// Its number (a length or integer), nullopt when absent, unset or not a number.
std::optional<double> paramNumber(const Code& c, const char* name) {
  const ctl::Resolved* r = param(c, name);
  if (!r || r->value.kind != PK::kNumber) return std::nullopt;
  return r->value.number;
}
// Its boolean, nullopt when absent, unset or not a boolean.
std::optional<bool> paramBool(const Code& c, const char* name) {
  const ctl::Resolved* r = param(c, name);
  if (!r || r->value.kind != PK::kBool) return std::nullopt;
  return r->value.boolean;
}
// How a message names the setting behind a parameter: the profile's label ("Setting 40"), "" when
// the setting has none or the value is a literal.
std::string settingLabel(const Code& c, const char* name) {
  const ctl::Resolved* r = param(c, name);
  return r ? r->label : std::string();
}
// " (<label>)" or "" (messages: "the start-up type (Setting 43)").
std::string labelInParens(const std::string& label) { return label.empty() ? std::string() : " (" + label + ")"; }

// A literal parameter of a code; nullptr when it is absent or refers to a machine setting. For
// parameters the catalogue does not allow to come from a setting.
const ctl::ParamValue* literal(const Code& c, const char* name) {
  auto it = c.entry->params.find(name);
  if (it == c.entry->params.end() || !it->second.setting.empty()) return nullptr;
  return &it->second.value;
}
std::string literalText(const Code& c, const char* name) {
  const ctl::ParamValue* p = literal(c, name);
  return p && p->kind == PK::kText ? p->text : std::string();
}
bool literalBool(const Code& c, const char* name) {
  const ctl::ParamValue* p = literal(c, name);
  return p && p->kind == PK::kBool && p->boolean;
}
const ctl::ParamValue* literalRange(const Code& c, const char* name) {
  const ctl::ParamValue* p = literal(c, name);
  return p && p->kind == PK::kIntRange ? p : nullptr;
}
bool literalListHas(const Code& c, const char* name, std::string_view value) {
  const ctl::ParamValue* p = literal(c, name);
  return p && p->kind == PK::kTextList && std::find(p->list.begin(), p->list.end(), value) != p->list.end();
}
// "G154 P{n}" with n.
std::string registerName(std::string pattern, long long n) {
  const std::size_t at = pattern.find("{n}");
  if (at != std::string::npos) pattern.replace(at, 3, std::to_string(n));
  return pattern;
}

// The block rules of the dialect (profile "lexical").
struct Lexical {
  bool parentheses = false, semicolon = false;  // comment forms
  bool percentLine = false;                      // a line starting with '%' is the program delimiter
  bool leadingSlash = false;                     // block delete: a '/' at the start of the block
  std::string letters;                           // words a block may hold, the machine's rotary addresses included
  std::string lengthLetters;                     // refused without a decimal point (not zero)
  std::string serialKeyword;                     // "" when the control has no serial output statement
  std::size_t mCodesPerBlock = 1;
  std::vector<std::pair<int, int>> groupExceptions;  // G codes x10: the second may follow the first in one block
  std::string feedLabel;                         // what decides how an F without a decimal point is read
  // block_delete_switch: true on (a '/' line is skipped), false off; nullopt when "either" or unset
  // (a '/' line is refused).
  std::optional<bool> blockDeleteOn;
};

// The dialect, prepared for one run. Not copyable: powerUpMotion points into `g` (a move keeps
// the map's nodes).
struct Prepared {
  Prepared() = default;
  Prepared(const Prepared&) = delete;
  Prepared& operator=(const Prepared&) = delete;
  Prepared(Prepared&&) = default;
  Prepared& operator=(Prepared&&) = default;

  std::string id;
  std::map<int, Code> g, m;                      // key: code x10
  Lexical lex;
  const Code* powerUpMotion = nullptr;
  Plane powerUpPlane = Plane::kXY;
  bool powerUpIncremental = false;
  bool powerUpReturnInitial = true;
  std::string powerUpWorkOffset;
  bool controlInInch = false;                    // power-up units (Haas Setting 9)
  std::string unitsLabel;                        // that setting's label, "" none
  std::string notReady;                          // why no program can run with it; "" ready

  // The entry for a code value as read from a block; nullptr when not listed (or listed as a refusal
  // for rotary machines on a machine without rotary axes).
  const Code* find(char letter, double value) const {
    const double scaled = value * 10.0;
    const long long x10 = std::llround(scaled);
    if (std::fabs(scaled - static_cast<double>(x10)) > 1e-6 || x10 < 0 || x10 > 100000) return nullptr;
    const auto& table = letter == 'G' ? g : m;
    auto it = table.find(static_cast<int>(x10));
    return it == table.end() ? nullptr : &it->second;
  }
};

const ctl::Resolved* lexicalValue(const ctl::Dialect& d, const char* key) {
  auto it = d.lexical.find(key);
  return it == d.lexical.end() ? nullptr : &it->second;
}

// Builds the dispatch table and checks that the dialect says everything the interpreter needs
// before any block runs (power-up modes, lexical rules). `rotaryAxes`: the machine's rotary
// addresses.
Prepared prepare(const ctl::Dialect& d, const std::string& rotaryAxes) {
  Prepared p;
  p.id = d.id;
  const bool rotaryMachine = !rotaryAxes.empty();
  for (const auto* table : {&d.gCodes, &d.mCodes}) {
    for (const auto& [x10, e] : *table) {
      Code c;
      c.x10 = x10;
      c.name = e.code;
      c.entry = &e;
      if (e.behaviour == "refuse") {
        c.op = Op::kRefuse;
        const ctl::ParamValue* applies = literal(c, "applies");
        if (applies && applies->kind == PK::kText && applies->text == "rotary_machines" && !rotaryMachine) continue;
      } else if (e.behaviour == "unset") {
        c.op = Op::kUnset;
      } else {
        for (const OpInfo& info : kOps)
          if (info.behaviour == e.behaviour) {
            c.op = info.op;
            c.mSlot = info.mSlot;
          }
      }
      (e.letter == 'G' ? p.g : p.m)[x10] = std::move(c);
    }
  }

  // Lexical rules. A rule with one implemented value must have it; "unset" (or a value this
  // interpreter does not implement) makes every program cannot verify.
  std::vector<std::string> missing;
  auto text = [&](const char* key) -> std::string {
    const ctl::Resolved* r = lexicalValue(d, key);
    if (!r || r->value.kind != PK::kText) {
      missing.push_back(key);
      return "";
    }
    return r->value.text;
  };
  auto require = [&](const char* key, std::string_view value) {
    const ctl::Resolved* r = lexicalValue(d, key);
    if (!r || r->value.kind != PK::kText || r->value.text != value) missing.push_back(key);
  };
  if (const ctl::Resolved* r = lexicalValue(d, "comments"); r && r->value.kind == PK::kTextList) {
    for (const std::string& form : r->value.list) {
      if (form == "parentheses") p.lex.parentheses = true;
      if (form == "semicolon_to_end") p.lex.semicolon = true;
    }
  } else {
    missing.push_back("comments");
  }
  require("program_delimiter", "percent_line");
  p.lex.percentLine = true;
  require("block_delete", "leading_slash");
  p.lex.leadingSlash = true;
  if (const ctl::Resolved* r = lexicalValue(d, "block_delete_switch"); r && r->value.kind == PK::kBool)
    p.lex.blockDeleteOn = r->value.boolean;
  p.lex.letters = text("letters");
  const std::string rotaryLetters = text("rotary_letters");
  if (rotaryLetters == "machine_rotary_axes") p.lex.letters += rotaryAxes;
  p.lex.lengthLetters = text("length_letters");
  require("length_word_without_decimal", "refuse");
  require("rotary_word_without_decimal", "refuse");
  if (const ctl::Resolved* r = lexicalValue(d, "m_codes_per_block"); r && r->value.kind == PK::kNumber && r->value.number == 1)
    p.lex.mCodesPerBlock = 1;
  else
    missing.push_back("m_codes_per_block");  // more than one M code per block is not modelled
  require("m_code_timing", "after_motion");
  require("group_conflict", "refuse");
  if (const ctl::Resolved* r = lexicalValue(d, "group_conflict_exceptions"); r && r->value.kind == PK::kTextList) {
    for (const std::string& pair : r->value.list) {
      const std::size_t space = pair.find(' ');
      const auto first = ctl::parseCode(pair.substr(0, space));
      const auto second = space == std::string::npos ? std::nullopt : ctl::parseCode(pair.substr(space + 1));
      if (first && second && first->letter == 'G' && second->letter == 'G')
        p.lex.groupExceptions.emplace_back(first->x10, second->x10);
      else
        missing.push_back("group_conflict_exceptions");
    }
  } else {
    missing.push_back("group_conflict_exceptions");
  }
  if (const ctl::Resolved* r = lexicalValue(d, "serial_output_keyword"); r && r->value.kind == PK::kText) {
    p.lex.serialKeyword = r->value.text;
    require("serial_output_form", "plain_text_only");
  }
  require("feed_word_without_decimal", "warn_once");
  if (const ctl::Resolved* r = lexicalValue(d, "feed_word_without_decimal_label"); r && r->value.kind == PK::kText)
    p.lex.feedLabel = r->value.text;

  // Power-up modes: each a code of the dialect with the expected behaviour.
  std::vector<std::string> powerUpMissing;
  auto powerUpCode = [&](const char* key) -> const Code* {
    auto it = d.powerUp.find(key);
    const Code* c = nullptr;
    if (it != d.powerUp.end() && it->second.value.kind == PK::kText)
      if (auto code = ctl::parseCode(it->second.value.text)) c = p.find(code->letter, code->x10 / 10.0);
    if (!c) powerUpMissing.push_back(key);
    return c;
  };
  if (const Code* c = powerUpCode("motion")) {
    if (c->op == Op::kRapid || c->op == Op::kLinear) p.powerUpMotion = c;
    else powerUpMissing.push_back("motion");
  }
  if (const Code* c = powerUpCode("plane")) {
    if (c->op == Op::kPlaneXY) p.powerUpPlane = Plane::kXY;
    else if (c->op == Op::kPlaneXZ) p.powerUpPlane = Plane::kXZ;
    else if (c->op == Op::kPlaneYZ) p.powerUpPlane = Plane::kYZ;
    else powerUpMissing.push_back("plane");
  }
  if (const Code* c = powerUpCode("distance")) {
    if (c->op == Op::kAbsolute || c->op == Op::kIncremental) p.powerUpIncremental = c->op == Op::kIncremental;
    else powerUpMissing.push_back("distance");
  }
  if (const Code* c = powerUpCode("feed_mode"); c && c->op != Op::kFeedPerMinute) powerUpMissing.push_back("feed_mode");
  if (const Code* c = powerUpCode("cycle_return")) {
    if (c->op == Op::kReturnInitial || c->op == Op::kReturnR) p.powerUpReturnInitial = c->op == Op::kReturnInitial;
    else powerUpMissing.push_back("cycle_return");
  }
  if (const Code* c = powerUpCode("comp"); c && c->op != Op::kCompCancel) powerUpMissing.push_back("comp");
  if (const Code* c = powerUpCode("length"); c && c->op != Op::kLengthCancel) powerUpMissing.push_back("length");
  if (auto it = d.powerUp.find("work_offset"); it != d.powerUp.end() && it->second.value.kind == PK::kText)
    p.powerUpWorkOffset = it->second.value.text;
  else
    powerUpMissing.push_back("work_offset");
  // Units (on the Haas a setting, Setting 9): mm or inch.
  if (auto it = d.powerUp.find("units");
      it != d.powerUp.end() && it->second.value.kind == PK::kText &&
      (it->second.value.text == "mm" || it->second.value.text == "inch")) {
    p.controlInInch = it->second.value.text == "inch";
    p.unitsLabel = it->second.label;
  } else {
    powerUpMissing.push_back("units");
  }

  auto join = [](const std::vector<std::string>& v) {
    std::string s;
    for (const std::string& k : v) s += (s.empty() ? "" : ", ") + k;
    return s;
  };
  if (!powerUpMissing.empty())
    p.notReady = "power-up modes not set in controller profile '" + d.id + "': " + join(powerUpMissing) +
                 " (cannot verify)";
  else if (!missing.empty())
    p.notReady = "lexical rules not set in controller profile '" + d.id + "': " + join(missing) + " (cannot verify)";
  return p;
}

// True if `s` holds the G code with value code x10 / 10 as a word (G65, G065, G65.0; not G650 or
// G6.5).
bool hasGWord(const std::string& s, int x10) {
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (std::toupper(static_cast<unsigned char>(s[i])) != 'G') continue;
    std::size_t j = i + 1;
    while (j < s.size() && s[j] == ' ') ++j;
    std::size_t k = j;
    while (k < s.size() && std::isdigit(static_cast<unsigned char>(s[k]))) ++k;
    if (k == j) continue;
    double v = 0.0;
    std::size_t e = k;
    if (e < s.size() && s[e] == '.') {
      ++e;
      while (e < s.size() && std::isdigit(static_cast<unsigned char>(s[e]))) ++e;
    }
    if (std::from_chars(s.data() + j, s.data() + e, v).ec != std::errc()) continue;
    if (std::fabs(v * 10.0 - x10) < 1e-6) return true;
  }
  return false;
}

// Why a block with a word the interpreter cannot read is refused. A code the dialect refuses often
// brings such words (G47 engraving E/I/J, G65 arguments on the Haas): the block is refused for the
// first such code, in code order, with the profile's reason. Else macro variables, else the word.
// `bad` is the unreadable character.
Error unreadableWord(const std::string& s, char bad, int line, const Prepared& d, RefusalKind* kind) {
  *kind = K::kUnsupportedCode;
  for (const auto& [x10, c] : d.g)
    if (c.op == Op::kRefuse && hasGWord(s, x10)) return lineError(line, literalText(c, "reason"));
  *kind = K::kUnsupportedWord;
  if (bad == '#' || bad == '[' || bad == ']')
    return lineError(line, "macro variables and expressions (#, [ ]) are not modelled: a #3006 stop message, "
                           "parametric feeds or a macro (cannot verify)");
  return lineError(line, std::string("unsupported word '") + bad + "'");
}

// Strip comments and parse words. Returns an empty Block for blank / comment-only lines.
Result<Block> parseLine(std::string_view raw, int line, const InterpOptions& opt, const Prepared& d, bool* skipped,
                        RefusalKind* kind) {
  *skipped = false;
  *kind = K::kSyntax;
  const Lexical& lex = d.lex;
  std::string s;
  int paren = 0;
  for (char c : raw) {
    if (lex.parentheses && c == '(') { ++paren; continue; }
    if (lex.parentheses && c == ')') { if (paren == 0) return lineError(line, "unbalanced ')'"); --paren; continue; }
    if (paren) continue;
    if (lex.semicolon && c == ';') break;
    s += c;
  }
  if (paren) return lineError(line, "unterminated comment");
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  if (lex.percentLine && i < s.size() && s[i] == '%') return Block{};
  if (lex.leadingSlash && i < s.size() && s[i] == '/') {
    if (!lex.blockDeleteOn) {
      *kind = K::kNeedsMachineSetting;
      return lineError(line, "block delete line ('/'): the block delete switch position is not set (cannot verify)");
    }
    if (*lex.blockDeleteOn) { *skipped = true; return Block{}; }
    ++i;
  }
  Block b;
  // Serial output (DPRNT[text] on the Haas): no motion (findSerialOutput). Only an N word may come
  // before it.
  if (auto dp = findSerialOutput(std::string_view(s).substr(i), lex.serialKeyword)) {
    if (!dp->plainText) {
      *kind = K::kCannotVerify;
      return lineError(line, lex.serialKeyword + " with macro variables or an unusual form is not modelled (cannot verify)");
    }
    b.dprnt = dp->text;
    s.resize(i + dp->start);
  }
  // The letters of the dialect; rotary addresses only for the rotary axes the machine has
  // (InterpOptions::rotaryAxes, V5 M1; lexical rotary_letters): on a 3-axis machine A/B/C stay
  // "unsupported word" as before.
  const std::string& letters = lex.letters;
  while (i < s.size()) {
    const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    if (std::isspace(static_cast<unsigned char>(ch))) { ++i; continue; }
    if (letters.find(ch) == std::string::npos) return unreadableWord(s, s[i], line, d, kind);
    ++i;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '+' || s[j] == '-')) ++j;
    while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) ++j;
    if (j == i) {
      if (j < s.size() && (s[j] == '#' || s[j] == '[')) return unreadableWord(s, s[j], line, d, kind);  // F#101
      return lineError(line, std::string("letter '") + ch + "' without a number");
    }
    std::string num(s.substr(i, j - i));
    const bool hasDecimal = num.find('.') != std::string::npos;
    if (!num.empty() && num[0] == '+') num.erase(0, 1);
    if (!num.empty() && num.back() == '.') num += '0';
    if (!num.empty() && (num[0] == '.' || (num[0] == '-' && num.size() > 1 && num[1] == '.')))
      num.insert(num[0] == '-' ? 1 : 0, "0");
    double v = 0.0;
    auto [p, ec] = std::from_chars(num.data(), num.data() + num.size(), v);
    if (ec != std::errc() || p != num.data() + num.size())
      return lineError(line, "bad number '" + num + "'");
    // Review finding 1: a Haas reads a length word written without a decimal point in the least
    // input increment (X1 = 0.0001 in, or 0.001 mm), not in whole units. Refused rather than
    // guessed (lexical length_word_without_decimal "refuse", the only rule modelled); zero means
    // zero either way. Integer words that are not lengths (G M N O T S H D L P) are unaffected; F
    // has its own warning below.
    if (!hasDecimal && v != 0.0 && lex.lengthLetters.find(ch) != std::string::npos) {
      *kind = K::kCannotVerify;
      return lineError(line, std::string(1, ch) + std::string(s.substr(i, j - i)) +
                                 ": number without a decimal point; a Haas reads it in the least increment "
                                 "(0.0001 in / 0.001 mm), not in whole units (write it with a decimal point; "
                                 "cannot verify)");
    }
    // The same Fanuc rule for a rotary word: without a decimal point it is read in the least
    // increment (0.001 deg), not in whole degrees. Refused rather than guessed (lexical
    // rotary_word_without_decimal "refuse").
    if (!hasDecimal && v != 0.0 && opt.rotaryAxes.count(std::string(1, ch))) {
      *kind = K::kCannotVerify;
      return lineError(line, std::string(1, ch) + std::string(s.substr(i, j - i)) +
                                 ": rotary word without a decimal point; the control reads it in the least increment "
                                 "(0.001 deg), not in whole degrees (write it with a decimal point; cannot verify)");
    }
    i = j;
    if (ch == 'G') b.g.push_back(v);
    else if (ch == 'M') b.m.push_back(v);
    else {
      if (b.words.count(ch)) return lineError(line, std::string("word '") + ch + "' given twice");
      b.words[ch] = v;
      if (hasDecimal) b.decimal.insert(ch);
    }
  }
  if (b.dprnt && (!b.g.empty() || !b.m.empty() || b.words.size() != b.words.count('N'))) {
    *kind = K::kCannotVerify;
    return lineError(line, lex.serialKeyword + " in a block with other words (cannot verify)");
  }
  *kind = K::kNone;
  return b;
}

// Program flow requested by a block (executed after the block's motion).
struct Flow {
  enum class Kind { kNone, kCallLocal, kCallExternal, kReturn } kind = Kind::kNone;
  int target = 0;   // N label (M97) or program number (M98)
  int repeat = 1;   // L
  int maxNesting = 0;  // the call code's max_nesting: M97 + M98 levels below the main program
};

bool isInteger(double v) { return std::fabs(v - std::round(v)) < 1e-9 && std::fabs(v) < 1e9; }

class Machine {
 public:
  // Power-up state from the dialect (`d` ready: Prepared::notReady empty).
  Machine(const InterpOptions& o, const Prepared& d)
      : opt_(o),
        d_(d),
        plane_(d.powerUpPlane),
        scale_(d.controlInInch ? 25.4 : 1.0),
        incremental_(d.powerUpIncremental),
        motion_(d.powerUpMotion),
        returnToInitial_(d.powerUpReturnInitial),
        wcs_(d.powerUpWorkOffset) {
    for (const auto& [addr, axis] : o.rotaryAxes) rot_[addr] = kNaN;
    for (const auto& [addr, rad] : o.rotaryStart) rot_[addr] = radToDeg(rad);  // validated in run()
    rotBefore_ = rot_;
  }

  RefusalKind failKind() const { return failKind_; }

  Status execute(const Block& b, const std::string& program, int line, InterpResult& out, Flow& flow) {
    used_.clear();
    const bool compBefore = comp_.active();
    if (auto st = executeBlock(b, program, line, out, flow); !st.ok()) return st;
    // A block that moved nothing while compensation stayed active (M08, G04, S/F only) counts
    // against the look-ahead limit like a Z-only move (review finding 4). Blank and comment-only
    // lines are not blocks (b.empty()).
    if (compBefore && comp_.active() && !blockMoved_ && !b.empty())
      if (auto st = compStatus(comp_.blockWithoutMotion(program_, line_)); !st.ok()) return st;
    // Fail closed: a word nothing in the block read would be silently dropped otherwise.
    for (char c : std::string("IJKRQPLH"))
      if (b.get(c) && !used_.count(c))
        return err(K::kUnusedWord, std::string("word '") + c + "' has no meaning in this block (cannot verify)");
    return Status::Ok();
  }

  // End of the whole run.
  Status finish(int line) {
    line_ = line;
    if (comp_.active()) return err(K::kCutterComp, "program ends with cutter compensation active (G40 missing)");
    return Status::Ok();
  }

 private:
  // ------------------------------------------------------------------ helpers
  static bool isCycle(const Code* c) { return c && c->cycle(); }
  static bool isOp(const Code* c, Op op) { return c && c->op == op; }
  // The block's code that has no implementation in this slot (G or M), or whose meaning the
  // profile leaves unset or refuses: why it is refused.
  Error codeRefusal(const Code& c, char letter, double value) const {
    switch (c.op) {
      case Op::kRefuse:
        return err(K::kUnsupportedCode, literalText(c, "reason"));
      case Op::kUnset:
        return err(K::kUnsupportedCode, c.name + ": controller profile '" + d_.id +
                                            "' lists it, but its meaning is not confirmed (behaviour unset; cannot verify)");
      default:
        return err(K::kUnsupportedCode, std::string("unsupported ") + letter + " code " + letter + fmt(value) +
                                            " (behaviour '" + c.entry->behaviour +
                                            "' is not modelled for this code; cannot verify)");
    }
  }
  // A parameter the behaviour needs is unset: the profile's literal "unset", or a machine setting
  // whose value is "unset" (named by its label when it has one).
  Error unsetParameter(const Code& c, const char* name) const {
    const ctl::Resolved* r = param(c, name);
    if (r && !r->setting.empty())
      return err(K::kNeedsMachineSetting, c.name + ": machine setting " + r->setting + labelInParens(r->label) +
                                              " is unset (cannot verify)");
    return err(K::kCannotVerify, c.name + ": parameter '" + std::string(name) + "' is unset in controller profile '" +
                                     d_.id + "' (cannot verify)");
  }
  // Where a setting behind a parameter is set, for messages: "machine file <setting>" (the
  // machine's controller settings), or the profile when the parameter is a literal "unset".
  std::string settingSource(const Code& c, const char* name) const {
    const ctl::Resolved* r = param(c, name);
    if (r && !r->setting.empty()) return "machine file " + r->setting + labelInParens(r->label);
    return "unset in controller profile '" + d_.id + "'";
  }
  // The G76/G77 shift for Q = `q` in the code's shift_direction (Setting 27 on the Haas); nullopt
  // when unset.
  static std::optional<Vec2> shiftOf(const Code& c, double q) {
    const std::string d = paramText(c, "shift_direction");
    if (d == "x_plus") return Vec2{q, 0};
    if (d == "x_minus") return Vec2{-q, 0};
    if (d == "y_plus") return Vec2{0, q};
    if (d == "y_minus") return Vec2{0, -q};
    return std::nullopt;
  }
  bool hasRotaryWord(const Block& b) const { return !rotaryWordsOf(b).empty(); }
  std::string rotaryWordsOf(const Block& b) const {
    std::string r;
    for (const auto& [addr, deg] : rot_)
      if (b.get(addr[0])) r += addr;
    return r;
  }
  // "P1, P2 or P3" for a short range of word values, "P0..P999" for a long one.
  static std::string wordValues(char word, long long lo, long long hi) {
    const std::string w(1, word);
    if (hi - lo > 3) return w + std::to_string(lo) + ".." + w + std::to_string(hi);
    std::string s;
    for (long long n = lo; n <= hi; ++n) s += (n == lo ? "" : n == hi ? " or " : ", ") + w + std::to_string(n);
    return s;
  }
  static std::string fmt(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%g", v);
    return buf;
  }
  Error err(RefusalKind k, const std::string& msg) const {
    failKind_ = k;
    return detail::locatedError(program_, line_, msg);
  }
  Status compStatus(Status st) const {
    if (!st.ok()) failKind_ = comp_.lastErrorWasInterference() ? K::kCutterCompInterference : K::kCutterComp;
    return st;
  }
  // Reads a word and marks it used (see the unused-word check in execute()).
  std::optional<double> w(const Block& b, char c) const {
    auto v = b.get(c);
    if (v) used_.insert(c);
    return v;
  }
  double len(double v) const { return v * scale_; }
  bool shiftActive() const {
    return g52_.x != 0 || g52_.y != 0 || g52_.z != 0 || g92_.x != 0 || g92_.y != 0 || g92_.z != 0;
  }

  // ------------------------------------------------------------------ one block
  Status executeBlock(const Block& b, const std::string& program, int line, InterpResult& out, Flow& flow) {
    line_ = line;
    program_ = program;
    out_ = &out;
    flow = Flow{};
    blockToolChange_ = blockG28_ = blockG53_ = blockMoved_ = false;
    blockX_ = b.get('X').has_value();
    blockY_ = b.get('Y').has_value();
    blockZ_ = b.get('Z').has_value();
    rotBefore_ = rot_;
    blockRotWords_ = rotaryWordsOf(b);
    if (auto o = b.get('O')) out.programNumber = std::to_string(static_cast<long long>(*o));
    if (b.dprnt) {
      // ASSUMPTION (machinist question 8): DPRNT only sends its text out of the RS-232 port; it
      // neither waits for a listener nor stops the program.
      note(d_.lex.serialKeyword + "[" + *b.dprnt + "] accepted: serial output only, no motion");
      return Status::Ok();
    }
    const Plane planeBefore = plane_;
    const double scaleBefore = scale_;

    // 1. G codes, by behaviour. Modal ones take effect now (before the block's motion); the
    // non-modal ones are flagged and run below. The variable names say the Haas code of each
    // behaviour, for reading only.
    const Code* motionG = nullptr;
    bool g40 = false, g43 = false, g49 = false;
    const Code* home = nullptr;     // home.reference_return
    const Code* dwell = nullptr;    // dwell
    const Code* g53 = nullptr;      // machine_coords
    const Code* g52 = nullptr;      // offset.local_shift
    const Code* g92 = nullptr;      // offset.coordinate_set
    const Code* compCode = nullptr; // comp.left / comp.right
    const Code* g10 = nullptr;      // offset.program_set
    const Code* g154 = nullptr;     // wcs.select_indexed
    const Code* g103 = nullptr;     // lookahead.limit
    const Code* g187 = nullptr;     // smoothing.note
    const Code* pocket = nullptr;   // pocket.circular
    const Code* pattern = nullptr;  // pattern.*
    int nonModal = 0;
    int compRequest = 0;  // +1 comp.left (G41), -1 comp.right (G42)
    std::string wcsRequest;
    std::map<std::string, const Code*> groupCode;  // modal group -> the code the block gave for it
    for (double g : b.g) {
      const int gi = static_cast<int>(std::lround(g * 10));  // G code x10 (G43.4 -> 434)
      if (std::fabs(g * 10 - gi) > 1e-6) return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g));
      const Code* c = d_.find('G', g);
      // Two different codes of one modal group in a block (review finding 3): a Fanuc-style
      // control takes the last one or alarms, and which is not documented for the classic Haas;
      // refused instead of silently taking the last. Exceptions: the profile's
      // group_conflict_exceptions (on the Haas "G80 G00" / "G80 G01": cancel, then the new motion
      // mode; posts write it, and either reading gives the same result).
      if (c && !c->entry->group.empty()) {
        const auto [it, fresh] = groupCode.emplace(c->entry->group, c);
        if (!fresh && it->second->x10 != gi) {
          const std::pair<int, int> order{it->second->x10, gi};
          const auto& ex = d_.lex.groupExceptions;
          if (std::find(ex.begin(), ex.end(), order) == ex.end())
            return err(K::kCannotVerify, "G" + fmt(it->second->x10 / 10.0) + " and G" + fmt(g) +
                                             " are in the same modal group in one block (cannot verify)");
          it->second = c;
        }
      }
      if (!c) return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g));
      if (c->mSlot) return codeRefusal(*c, 'G', g);
      switch (c->op) {
        case Op::kRapid: case Op::kLinear: case Op::kArc: case Op::kCycleCancel:
        case Op::kDrill: case Op::kDrillDwell: case Op::kPeckChipBreak: case Op::kPeckFullRetract: case Op::kTapRigid:
        case Op::kFineBore: case Op::kBackBore: case Op::kReam: case Op::kBoreStop: case Op::kBoreDwell:
          motionG = c;
          break;
        case Op::kDwell: dwell = c; break;
        case Op::kProgramSet: g10 = c; break;
        case Op::kPocket: pocket = c; break;
        case Op::kPlaneXY: plane_ = Plane::kXY; break;
        case Op::kPlaneXZ: plane_ = Plane::kXZ; break;
        case Op::kPlaneYZ: plane_ = Plane::kYZ; break;
        case Op::kUnitsInch:
          if (!d_.controlInInch && !opt_.allowInchPrograms)
            return err(K::kUnitsMismatch, "G20 (inch) on a control set up in mm: offsets and settings would be read in "
                                          "different units (cannot verify)");
          scale_ = 25.4;
          break;
        case Op::kUnitsMm:
          if (d_.controlInInch)
            return err(K::kUnitsMismatch, "G21 (mm) on a control set up in inch" + labelInParens(d_.unitsLabel) +
                                              ": offsets and settings would be read in different units (cannot verify)");
          scale_ = 1.0;
          break;
        case Op::kHome: home = c; break;
        case Op::kCompCancel: g40 = true; break;  // cutter comp off
        case Op::kCompLeft: compRequest = 1; compCode = c; break;
        case Op::kCompRight: compRequest = -1; compCode = c; break;
        case Op::kLengthPositive: g43 = true; break;
        case Op::kLengthCancel: g49 = true; break;
        case Op::kLocalShift: g52 = c; break;
        case Op::kMachineCoords: g53 = c; break;
        case Op::kWcsSelect:
          wcsRequest = literalText(*c, "register");
          if (wcsRequest.empty()) return unsetParameter(*c, "register");
          break;
        case Op::kWcsAlias:  // G110-G129 = G154 P1-P20 on the Haas [WB p.43]
          wcsRequest = c->entry->aliasRegister;
          if (wcsRequest.empty()) return unsetParameter(*c, "register");
          break;
        case Op::kBoltCircle: case Op::kBoltArc: case Op::kBoltLine: pattern = c; break;
        case Op::kAbsolute: incremental_ = false; break;
        case Op::kIncremental: incremental_ = true; break;
        case Op::kCoordinateSet: g92 = c; break;
        case Op::kFeedPerMinute: break;
        case Op::kReturnInitial: returnToInitial_ = true; break;
        case Op::kReturnR: returnToInitial_ = false; break;
        case Op::kLookahead: g103 = c; break;
        case Op::kWcsIndexed: g154 = c; break;
        case Op::kSmoothing: g187 = c; break;
        default: return codeRefusal(*c, 'G', g);  // refuse, unset, or not implemented
      }
      if (c->entry->nonModal) ++nonModal;
    }
    if (g43 && g49) return err(K::kCannotVerify, "G43 and G49 in the same block (cannot verify)");
    if (nonModal > 1)
      return err(K::kCannotVerify, "more than one of G04/G10/G12/G13/G28/G52/G53/G70/G71/G72/G92 in a block (cannot verify)");
    if ((dwell || g10 || g52 || g92 || pocket) && motionG)
      return err(K::kCannotVerify, "a motion G code in the same block as G04/G10/G12/G13/G52/G92 (cannot verify)");
    if (pattern && motionG && !isCycle(motionG))
      return err(K::kCannotVerify, pattern->name + " with " + motionG->name +
                                       " in the same block (a pattern needs a canned cycle; cannot verify)");
    if (g53 && motionG && motionG->op != Op::kRapid)
      return err(K::kCannotVerify, "G53 is modelled only as a rapid (G00) move (cannot verify)");

    // wcs.select_indexed (G154 P: work offsets 7-105, Haas software 12.02 and later).
    if (g154) {
      if (paramBool(*g154, "enabled") != true)
        return err(K::kNeedsMachineSetting, "G154: before Haas software 12.02 G154 is a five-axis tapping cycle, not a "
                                            "work offset; set g154SelectsWorkOffset once the software version is known "
                                            "(cannot verify)");
      const ctl::ParamValue* range = literalRange(*g154, "range");
      const std::string word = literalText(*g154, "word");
      const std::string names = literalText(*g154, "register");
      if (!range) return unsetParameter(*g154, "range");
      if (word.size() != 1) return unsetParameter(*g154, "word");
      if (names.empty()) return unsetParameter(*g154, "register");
      auto p = w(b, word[0]);
      if (!p || !isInteger(*p) || *p < range->lo || *p > range->hi)
        return err(K::kControlAlarm, g154->name + " needs " + word + std::to_string(range->lo) + ".." + word +
                                         std::to_string(range->hi));
      if (!wcsRequest.empty()) return err(K::kCannotVerify, "two work offset codes in one block (cannot verify)");
      wcsRequest = registerName(names, std::lround(*p));
    }

    // Comp interactions (checked before any state changes that comp forbids).
    if (g40 && compRequest) return err(K::kCutterComp, "G40 and G41/G42 in the same block");
    if (comp_.active()) {
      if (compRequest) return err(K::kCutterComp, "G41/G42 while cutter compensation is already active (cannot verify)");
      if (plane_ != planeBefore) return err(K::kCutterComp, "plane change while cutter compensation is active");
      if (scale_ != scaleBefore) return err(K::kCutterComp, "G20/G21 change while cutter compensation is active");
      if (!wcsRequest.empty() && wcsRequest != wcs_)
        return err(K::kCutterComp, "work offset change while cutter compensation is active");
      if (g53 || g10 || g52 || g92 || pocket || pattern)
        return err(K::kCutterComp, "G53/G10/G52/G92/G12/G13/G70-G72 with cutter compensation active (cannot verify)");
    }
    if (!wcsRequest.empty() && wcsRequest != wcs_) {
      if (g92_.x != 0 || g92_.y != 0 || g92_.z != 0)
        return err(K::kCannotVerify, "work offset change while a G92 shift is active (cannot verify)");
      wcs_ = wcsRequest;
    }

    // Tool length compensation and its H register.
    if (auto h = w(b, 'H')) {
      if (!g43) return err(K::kCannotVerify, "H word without G43 in the block (cannot verify)");
      if (!isInteger(*h) || *h < 0) return err(K::kControlAlarm, "H must be a non-negative integer");
      hRegister_ = static_cast<int>(std::lround(*h));
    } else if (g43) {
      return err(K::kToolLengthNoH, "G43 without an H word (cannot verify)");
    }
    if (g43) {
      if (hChanged_.count(hRegister_))
        return err(K::kCannotVerify, "G43 H" + std::to_string(hRegister_) + " after G10 changed that register (cannot verify)");
      lengthComp_ = true;
    }
    if (g49) {
      lengthComp_ = false;
      hRegister_ = -1;
    }
    if (g43 || g49) lengthUnknownAfterG28_ = lengthUnknownAfterG53_ = false;  // the block sets the tool length state again

    if (auto dw = b.get('D')) {
      if (!isInteger(*dw) || *dw < 0) return err(K::kControlAlarm, "D must be a non-negative integer");
      const int dv = static_cast<int>(std::lround(*dw));
      if (comp_.active() && dv != compD_)
        return err(K::kCutterComp, "D changed while cutter compensation is active (cannot verify)");
      dRegister_ = dv;
    }

    // 2. Feed, spindle, tool selection.
    if (auto f = b.get('F')) {
      feed_ = *f * scale_;
      if (!b.decimal.count('F') && !warnedIntegerF_) {
        warnedIntegerF_ = true;
        // lexical feed_word_without_decimal "warn_once", with the profile's label for what decides it.
        const std::string who = d_.lex.feedLabel.empty() ? "the control's settings decide" : d_.lex.feedLabel + " decides";
        out.warnings.push_back(detail::locatedError(program_, line_, "F" + fmt(*f) +
                                   " has no decimal point: read as F" + fmt(*f) +
                                   ". (" + who + " how the control reads it; confirm)").message);
      }
    }
    if (auto s = b.get('S')) rpm_ = *s;
    if (auto t = b.get('T')) {
      if (!isInteger(*t) || *t < 0) return err(K::kControlAlarm, "T must be a non-negative integer");
      selectedTool_ = static_cast<int>(std::lround(*t));
    }

    // 3. M code, by behaviour: validated now, its effect applied after the block's motion
    // [WB p.19-20] (lexical m_code_timing "after_motion", m_codes_per_block 1).
    if (b.m.size() > d_.lex.mCodesPerBlock) return err(K::kControlAlarm, "more than one M code in a block (the control allows one)");
    const Code* mcode = nullptr;
    if (!b.m.empty()) {
      const double m = b.m.front();
      if (!isInteger(m)) return err(K::kUnsupportedCode, "unsupported M code M" + fmt(m));
      const Code* c = d_.find('M', m);
      if (!c) return err(K::kUnsupportedCode, "unsupported M code M" + fmt(m));
      if (!c->mSlot) return codeRefusal(*c, 'M', m);
      switch (c->op) {
        case Op::kStop: case Op::kOptionalStop: case Op::kSpindleCw: case Op::kSpindleCcw: case Op::kSpindleStop:
        case Op::kSpindleOrient: case Op::kFloodOn: case Op::kFloodOff: case Op::kThroughSpindleOn:
        case Op::kThroughSpindleOff:
          break;
        case Op::kEnd:
          if (comp_.active()) return err(K::kCutterComp, "program end with cutter compensation active (G40 missing)");
          break;
        case Op::kToolChange:
          // hsim rule (RFC 0011 section 4, class c), whatever alone_in_block says: the order of a tool
          // change and a motion in one block is not modelled.
          if (comp_.active()) return err(K::kCutterComp, "tool change with cutter compensation active");
          if (b.get('X') || b.get('Y') || b.get('Z') || hasRotaryWord(b) || motionG || nonModal)
            return err(K::kCannotVerify, "M06 in a block with motion (cannot verify the order)");
          blockToolChange_ = true;
          break;
        case Op::kCallLocal: case Op::kCallProgram: {
          const std::string pw = literalText(*c, "label_word"), lw = literalText(*c, "repeat_word");
          if (pw.size() != 1) return unsetParameter(*c, "label_word");
          if (lw.size() != 1) return unsetParameter(*c, "repeat_word");
          auto p = w(b, pw[0]);
          if (!p || !isInteger(*p) || *p <= 0) return err(K::kControlAlarm, c->name + " needs " + pw + "<positive integer>");
          const double l = w(b, lw[0]).value_or(1.0);
          if (!isInteger(l) || l < 1) return err(K::kControlAlarm, lw + " must be a positive integer");
          const bool cycleBlock = isCycle(motionG) || (isCycle(motion_) && (b.get('X') || b.get('Y') || b.get('Z')));
          if (dwell || g10 || g154 || g103 || g187 || pattern || pocket || cycleBlock)
            return err(K::kCannotVerify, "P word used by both a call and a dwell/cycle in the same block");
          const std::optional<double> nesting = paramNumber(*c, "max_nesting");
          if (!nesting) return unsetParameter(*c, "max_nesting");
          flow.kind = c->op == Op::kCallLocal ? Flow::Kind::kCallLocal : Flow::Kind::kCallExternal;
          flow.target = static_cast<int>(std::lround(*p));
          flow.repeat = static_cast<int>(std::lround(l));
          flow.maxNesting = static_cast<int>(std::lround(*nesting));
          break;
        }
        case Op::kReturn:
          if (b.get('P')) return err(K::kCannotVerify, "M99 P (return to a label) is not supported (cannot verify)");
          flow.kind = Flow::Kind::kReturn;
          break;
        default: return codeRefusal(*c, 'M', m);  // refuse, unset, or not implemented
      }
      mcode = c;
    }

    // 4. Look-ahead and smoothing: accepted, they do not change the programmed path.
    if (g103) {
      const ctl::ParamValue* range = literalRange(*g103, "p_range");
      if (!range) return unsetParameter(*g103, "p_range");
      if (auto p = w(b, 'P'); p && (!isInteger(*p) || *p < range->lo || *p > range->hi))
        return err(K::kControlAlarm, g103->name + " needs P" + std::to_string(range->lo) + "..P" + std::to_string(range->hi));
      note(g103->name + " (block look-ahead limit) accepted: it changes look-ahead only, not the programmed path");
    }
    if (g187) {
      const ctl::ParamValue* range = literalRange(*g187, "p_range");
      if (!range) return unsetParameter(*g187, "p_range");
      auto p = w(b, 'P');
      if (!p || !isInteger(*p) || *p < range->lo || *p > range->hi)
        return err(K::kCannotVerify, g187->name + " is modelled only with " + wordValues('P', range->lo, range->hi) +
                                         " (cannot verify)");
      if (b.get('X') || b.get('Y') || b.get('Z') || hasRotaryWord(b) || motionG || nonModal)
        return err(K::kCannotVerify, g187->name + " in a block with motion (cannot verify)");
      note(g187->name + " P" + fmt(*p) + " (smoothness) accepted: corner rounding (Setting 85) is not modelled");
    }

    // 5. Motion and the non-modal codes.
    if (auto st = motionPart(b, motionG, home, dwell, g40, g53, g10, g52, g92, pocket, pattern, compRequest, compCode);
        !st.ok())
      return st;
    // A G43/G49 block that moved nothing: its tool length state is reported as an event (a block
    // with motion carries it on its motions).
    if ((g43 || g49) && !blockMoved_) {
      InterpEvent e;
      e.kind = EventKind::kToolLengthOffset;
      e.lengthComp = lengthComp_;
      e.hRegister = lengthComp_ ? hRegister_ : -1;
      addEvent(std::move(e));
    }

    // 6. The M code's effect, after the motion.
    if (mcode) applyM(*mcode, out);
    return Status::Ok();
  }

  Status motionPart(const Block& b, const Code* motionG, const Code* home, const Code* dwell, bool g40, const Code* g53,
                    const Code* g10, const Code* g52, const Code* g92, const Code* pocket, const Code* pattern,
                    int compRequest, const Code* compCode) {
    // Rotary words (V5 M1) are joint positions on plain G0/G1 blocks only.
    if (!blockRotWords_.empty()) {
      const std::string words = "rotary word " + std::string(1, blockRotWords_[0]);
      const char* code = dwell ? "G04" : g10 ? "G10" : g52 ? "G52" : g92 ? "G92" : g53 ? "G53" : home ? "G28"
                       : pocket ? "G12/G13" : pattern ? "a bolt-hole pattern (G70-G72)" : nullptr;
      if (code)
        return err(K::kCannotVerify, words + " in a block with " + code +
                                         ": rotary words are modelled only on G0/G1 (cannot verify)");
      if (comp_.active() || compRequest)
        return err(K::kCannotVerify, words + " with cutter compensation (G41/G42): not modelled (cannot verify)");
      const Code* mode = motionG ? motionG : motion_;
      if (isOp(mode, Op::kArc))
        return err(K::kCannotVerify, words + " in a " + mode->name +
                                         " arc block (a rotary helix): not modelled (cannot verify)");
      if (isCycle(mode))
        return err(K::kCannotVerify, words + " in a canned cycle block (" + mode->name +
                                         "): not modelled (cannot verify)");
      if (!isOp(mode, Op::kRapid) && !isOp(mode, Op::kLinear))
        return err(K::kCannotVerify, words + " with no G0/G1 motion mode active (cannot verify)");
    }
    if (dwell) return doDwell(b, *dwell);
    if (g10) return doG10(b, *g10);
    if (g52) return doG52(b, *g52);
    if (g92) return doG92(b, *g92);

    // Motion modal state. G00/G01 (and any other group-01 code) cancel a canned cycle [WB p.17].
    bool definingCycle = false;
    if (motionG) {
      if (motionG->op == Op::kCycleCancel) {
        motion_ = motionG;
        clearCycle();
      } else {
        if (isCycle(motionG)) {
          if (!isCycle(motion_)) clearCycle();  // a new cycle starts fresh
          definingCycle = true;
        } else {
          clearCycle();
        }
        motion_ = motionG;
      }
    }
    const bool hasAxis = b.get('X') || b.get('Y') || b.get('Z');
    const bool xyWords = b.get('X') || b.get('Y');
    const bool straight = isOp(motion_, Op::kRapid) || isOp(motion_, Op::kLinear);

    if (g53) return doG53(b, *g53);
    if (lengthUnknownAfterG53_ && (home || pocket || pattern || b.get('Z') || (isCycle(motion_) && (hasAxis || definingCycle))))
      return err(K::kCannotVerify, "Z move after a G53 Z made with G43 active: whether the tool length offset applies "
                                   "again is not documented; program G43 H or G49 again first (cannot verify)");
    if (home) {
      if (comp_.active() || compRequest) return err(K::kCutterComp, "G28 with cutter compensation active");
      return doHome(b, *home);
    }
    // G28 with G43 active and g28LengthOffset unset: whether the tool length offset still applies
    // is not known, so nothing that places Z may run until G43 or G49 sets it again.
    if (lengthUnknownAfterG28_ && (pocket || pattern || b.get('Z') || (isCycle(motion_) && (hasAxis || definingCycle))))
      return err(K::kNeedsMachineSetting, "Z move after G28 with G43 active: whether G28 cancels the tool length offset "
                                          "is not set (" + g28Source_ + "); program G43 H or G49 again first (cannot verify)");
    if (pocket) return doPocket(b, *pocket);
    if (pattern) return doPattern(b, *pattern, definingCycle);

    if (compRequest) {
      if (!hasAxis || !xyWords || !straight)
        return err(K::kCutterComp, "G41/G42 must be on a G0/G1 block with an XY move (start-up; not on an arc)");
      if (auto st = armComp(compRequest, *compCode); !st.ok()) return st;
    }
    if (g40 && comp_.active()) {
      if (!xyWords || !straight)
        return err(K::kCutterComp, "G40 must be on a G0/G1 block with an XY move (lead-out; not on an arc)");
      compCancelling_ = true;
    }
    if (isCycle(motion_)) {
      if (!hasAxis && !definingCycle) return Status::Ok();
      if (comp_.active()) return err(K::kCutterComp, "canned cycle with cutter compensation active");
      if (!definingCycle && !xyWords)
        return err(K::kCannotVerify, "Z/R-only block while a canned cycle is active: whether the control drills "
                                     "again is not documented (cannot verify)");
      return doCycle(b);
    }
    if (!hasAxis && blockRotWords_.empty()) {
      if (isOp(motionG, Op::kArc) && (b.get('I') || b.get('J') || b.get('K')))
        return err(K::kArcGeometry, "arc without end point");
      return Status::Ok();
    }
    if (isOp(motion_, Op::kCycleCancel)) return err(K::kCannotVerify, "axis words with G80 active and no motion mode");
    Vec3 target = targetOf(b);
    if (straight) {
      std::map<std::string, double> rotTarget = rot_;
      if (!blockRotWords_.empty())
        if (auto st = rotaryTargets(b, rotTarget); !st.ok()) return st;
      if (isOp(motion_, Op::kLinear) && feed_ <= 0.0) return err(K::kControlAlarm, "G1 without feed rate");
      if (auto st = checkRotaryMove(pos_, target, rotTarget); !st.ok()) return st;
      const Vec3 from = pos_;
      pos_ = target;
      rot_ = rotTarget;
      if (isOp(motion_, Op::kRapid)) return emitMove(MotionKind::kRapid, from, target);
      return emitMove(MotionKind::kLinear, from, target, feed_);
    }
    if (isOp(motion_, Op::kArc)) {
      const std::string direction = literalText(*motion_, "direction");
      if (direction != "cw" && direction != "ccw") return unsetParameter(*motion_, "direction");
      const std::optional<double> tolerance = paramNumber(*motion_, "tolerance");
      if (!tolerance) return unsetParameter(*motion_, "tolerance");
      return doArc(b, target, direction == "ccw", *tolerance);
    }
    return err(K::kCannotVerify, "no motion mode");
  }

  // ------------------------------------------------------------------ M codes
  void addEvent(InterpEvent e) {
    e.program = program_;
    e.line = line_;
    e.motionIndex = out_->motions.size();
    out_->events.push_back(std::move(e));
  }
  void note(const std::string& text) {
    out_->warnings.push_back(detail::locatedError(program_, line_, text).message);
    InterpEvent e;
    e.kind = EventKind::kNote;
    e.text = text;
    addEvent(std::move(e));
  }
  // stops_spindle_and_coolant (M00 / M01 / M06 on the Haas): spindle stopped, coolant off [WB p.19].
  void allStop() {
    spindleOn_ = false;
    spindleDir_ = 0;
    oriented_ = false;
    flood_ = false;
    // ASSUMPTION: "turns off coolant" includes through-spindle coolant.
    tsc_ = false;
  }

  void applyM(const Code& c, InterpResult& out) {
    InterpEvent e;
    const bool stops = literalBool(c, "stops_spindle_and_coolant");
    switch (c.op) {
      case Op::kStop:
        if (stops) allStop();
        e.kind = EventKind::kProgramStop;
        addEvent(e);
        break;
      case Op::kOptionalStop:
        e.kind = EventKind::kOptionalStop;
      {
        const std::string sw = paramText(c, "switch");  // "on", "off"; "" unset
        e.switchKnown = sw == "on" || sw == "off";
        e.stops = sw != "off";
      }
        // With the switch on, M01 acts as M00 [WB p.19]. With the switch unknown, take the worst
        // case for the checks that follow: spindle stopped until the program restarts it.
        if (e.stops && stops) allStop();
        addEvent(e);
        break;
      case Op::kEnd: out.reachedEnd = true; break;
      case Op::kSpindleCw: case Op::kSpindleCcw: {
        const int dir = c.op == Op::kSpindleCw ? 1 : -1;
        if (spindleOn_ && spindleDir_ == -dir) spindleReversed(dir, 0);  // M03 <-> M04 while running
        spindleOn_ = true;
        spindleDir_ = dir;
        oriented_ = false;
        break;
      }
      // ASSUMPTION: after M05 the spindle angle is not known (an M19 orientation is not kept).
      case Op::kSpindleStop: spindleOn_ = false; spindleDir_ = 0; oriented_ = false; break;
      case Op::kToolChange:
        tool_ = selectedTool_;
        if (stops) allStop();  // M06 stops the spindle and the coolant [WB p.19]
        e.kind = EventKind::kToolChange;
        e.tool = tool_;
        addEvent(e);
        break;
      case Op::kFloodOn: case Op::kFloodOff: case Op::kThroughSpindleOn: case Op::kThroughSpindleOff:
        if (c.op == Op::kFloodOn) flood_ = true;
        if (c.op == Op::kThroughSpindleOn) tsc_ = true;
        // off_stops: the coolants an off code stops. ASSUMPTION on the Haas: M09 does not stop
        // through-spindle coolant (M89 does).
        if (literalListHas(c, "off_stops", "flood")) flood_ = false;
        if (literalListHas(c, "off_stops", "through_spindle")) tsc_ = false;
        e.kind = EventKind::kCoolant;
        e.text = literalText(c, "event_text");
        e.behaviour = c.entry->behaviour;
        addEvent(e);
        break;
      case Op::kSpindleOrient:
        spindleOn_ = false;  // oriented spindle: stopped
        spindleDir_ = 0;
        oriented_ = true;
        e.kind = EventKind::kSpindleOrient;
        addEvent(e);
        break;
      default: break;  // call.*: program flow, handled by the caller
    }
  }

  void spindleReversed(int newDirection, int cycleCode) {
    InterpEvent e;
    e.kind = EventKind::kSpindleReverse;
    e.spindleDirection = newDirection;
    e.cycleCode = cycleCode;
    addEvent(std::move(e));
  }

  // ------------------------------------------------------------------ cutter comp
  // "(Setting 40: radius or diameter)" with the d_measure label; "(radius or diameter)" without.
  static std::string dMeasureWhat(const Code& c) {
    const std::string label = settingLabel(c, "d_measure");
    return "(" + (label.empty() ? std::string() : label + ": ") + "radius or diameter)";
  }
  // d_measure: true diameter, false radius, nullopt unset.
  static std::optional<bool> dIsDiameter(const Code& c) {
    const std::string m = paramText(c, "d_measure");
    if (m == "diameter") return true;
    if (m == "radius") return false;
    return std::nullopt;
  }

  Status armComp(int side, const Code& code) {
    if (plane_ != Plane::kXY) return err(K::kCutterComp, "cutter compensation in G18/G19 (cannot verify)");
    const std::optional<bool> diameter = dIsDiameter(code);
    if (!diameter)
      return err(K::kNeedsMachineSetting,
                 "cutter compensation needs the D-register measure " + dMeasureWhat(code) + " in the machine profile");
    // The compensation geometry is Fanuc-style (cutter_comp.h): any other style is refused.
    const std::string startup = paramText(code, "startup");
    const std::optional<double> maxNonPlane = paramNumber(code, "max_non_plane_blocks");
    if ((startup != "type_a" && startup != "type_b") || paramText(code, "style") != "fanuc")
      return err(K::kNeedsMachineSetting, "cutter compensation needs the start-up type" +
                                              labelInParens(settingLabel(code, "startup")) + " and Fanuc-style compensation" +
                                              labelInParens(settingLabel(code, "style")) + " in the machine profile");
    if (!maxNonPlane) return unsetParameter(code, "max_non_plane_blocks");
    if (dRegister_ < 0) return err(K::kCutterComp, "G41/G42 without a D register");
    auto r = dRadius(dRegister_, *diameter);
    if (!r.ok()) return r.error();
    compSettings_.radius = r.value();
    compSettings_.side = side;
    compSettings_.style = startup == "type_a" ? CompStartup::kTypeA : CompStartup::kTypeB;
    compSettings_.maxNonPlaneBlocks = static_cast<int>(std::lround(*maxNonPlane));
    compD_ = dRegister_;
    compStarting_ = true;
    return Status::Ok();
  }

  // Tool radius from a D register (`diameter`: the dialect's d_measure, Setting 40 on the Haas).
  Result<double> dRadius(int d, bool diameter) const {
    if (dChanged_.count(d))
      return err(K::kCannotVerify, "D" + std::to_string(d) + " was changed by G10 in this program (cannot verify)");
    auto it = opt_.dOffsets.find(d);
    if (it == opt_.dOffsets.end())
      return err(K::kCutterComp, "no value for D" + std::to_string(d) + " in the offset table");
    if (!(it->second >= 0.0))
      return err(K::kCutterComp, "negative or invalid D" + std::to_string(d) + " value (cannot verify)");
    return diameter ? it->second / 2 : it->second;
  }

  // ------------------------------------------------------------------ motion output
  Motion makeMotion(MotionKind k, Vec3 from, Vec3 to, double feed, bool cycle) const {
    Motion m;
    m.kind = k;
    m.from = from;
    m.to = to;
    m.feed = feed;
    m.line = line_;
    m.program = program_;
    m.tool = tool_;
    m.spindleRpm = rpm_;
    m.spindleOn = spindleOn_;
    m.fromCycle = cycle;
    m.wcs = wcs_;
    m.programmedTo = to;
    m.lengthComp = lengthComp_;
    m.hRegister = lengthComp_ ? hRegister_ : -1;
    m.dRegister = dRegister_;
    m.incremental = incremental_;
    m.toolChangeBlock = blockToolChange_;
    m.requestedTool = selectedTool_;
    m.spindleDirection = spindleOn_ ? spindleDir_ : 0;
    m.spindleOriented = !spindleOn_ && oriented_;
    m.floodCoolant = flood_;
    m.throughSpindleCoolant = tsc_;
    m.g28Block = blockG28_;
    m.g53Block = blockG53_;
    m.cycleCode = cycle ? cycleCode_ : 0;
    m.patternCode = cycle ? patternCode_ : 0;
    m.localShift = g52_ + g92_;
    m.offsetChanges = out_ ? out_->offsetChanges.size() : 0;
    m.xWord = blockX_;
    m.yWord = blockY_;
    m.zWord = blockZ_;
    for (const auto& [addr, deg] : rotBefore_) m.rotaryFrom[addr] = known(deg) ? degToRad(deg) : kNaN;
    for (const auto& [addr, deg] : rot_) m.rotaryTo[addr] = known(deg) ? degToRad(deg) : kNaN;
    m.rotaryWords = blockRotWords_;
    return m;
  }

  // Programmed G0/G1/G2/G3 motion: through cutter compensation when it is active.
  Status emitMove(MotionKind k, Vec3 from, Vec3 to, double feed = 0.0, Vec3 center = {}, bool ccw = false) {
    blockMoved_ = true;  // even when cutter compensation holds it back for look-ahead
    Motion m = makeMotion(k, from, to, feed, false);
    if (k == MotionKind::kArc) {
      m.center = center;
      m.plane = plane_;
      m.ccw = ccw;
    }
    if (compStarting_) {
      compStarting_ = false;
      return compStatus(comp_.start(compSettings_, m));
    }
    if (compCancelling_) {
      compCancelling_ = false;
      return compStatus(comp_.cancel(m, out_->motions));
    }
    if (comp_.active()) return compStatus(comp_.add(m, out_->motions));
    out_->motions.push_back(m);
    return Status::Ok();
  }

  Vec3 targetOf(const Block& b) const {
    Vec3 t = pos_;
    auto apply = [&](char c, double& comp) {
      if (auto v = b.get(c)) comp = incremental_ ? (known(comp) ? comp + len(*v) : kNaN) : len(*v);
    };
    apply('X', t.x);
    apply('Y', t.y);
    apply('Z', t.z);
    return t;
  }

  // ------------------------------------------------------------------ rotary axes (V5 M1)
  // Joint values in degrees after the block's rotary words (RotaryWrap in the header). Values
  // that differ by less than kAngleTolDeg are the same angle: the accumulated joint carries the
  // rounding of the decimal words it was summed from, which must not turn "already there" into a
  // full turn.
  static constexpr double kAngleTolDeg = 1e-6;
  Status rotaryTargets(const Block& b, std::map<std::string, double>& target) const {
    for (const char c : blockRotWords_) {
      const std::string addr(1, c);
      const RotaryAxisOptions& axis = opt_.rotaryAxes.at(addr);
      const double v = *b.get(c);
      const double cur = rot_.at(addr);
      const std::string word = "rotary word " + addr + fmt(v);
      switch (axis.wrap) {
        case RotaryWrap::kUnset:
          return err(K::kNeedsMachineSetting, word + ": how an absolute word moves this axis is not set (machine file "
                                                     "rotary." + addr + ".wrap; cannot verify)");
        case RotaryWrap::kNotContinuous:
        case RotaryWrap::kUnwound:
          target[addr] = incremental_ ? (known(cur) ? cur + v : kNaN) : v;
          break;
        case RotaryWrap::kShortestPath:
        case RotaryWrap::kSignedDirection: {
          const bool signedDir = axis.wrap == RotaryWrap::kSignedDirection;
          const char* name = signedDir ? "signed_direction" : "shortest_path";
          if (incremental_)
            return err(K::kCannotVerify, word + " in G91 on a continuous axis with wrap " + name +
                                             ": not modelled (cannot verify)");
          const double angle = signedDir ? std::fabs(v) : v;
          if (!(angle >= 0.0 && angle < 360.0))
            return err(K::kCannotVerify, word + ": with wrap " + name + " the target angle must be in [0, 360) "
                                             "(cannot verify)");
          if (!known(cur)) {  // start of the program: the path to it is not known either way
            target[addr] = angle;
            break;
          }
          double now = std::fmod(cur, 360.0);
          if (now < 0.0) now += 360.0;
          double d = angle - now;  // in (-360, 360)
          if (std::fabs(d) < kAngleTolDeg || std::fabs(std::fabs(d) - 360.0) < kAngleTolDeg) d = 0.0;
          if (!signedDir) {
            if (d > 180.0) d -= 360.0;
            else if (d < -180.0) d += 360.0;
            if (std::fabs(std::fabs(d) - 180.0) < kAngleTolDeg)
              return err(K::kCannotVerify, word + ": the target is 180 deg away, both ways are equally short; which "
                                               "way the control turns is not known (cannot verify)");
          } else {
            if (d == 0.0)
              return err(K::kCannotVerify, word + ": the target is the current angle; whether the control stays or "
                                               "turns a full revolution is not known (cannot verify)");
            if (!std::signbit(v) && d < 0.0) d += 360.0;
            if (std::signbit(v) && d > 0.0) d -= 360.0;
          }
          target[addr] = d == 0.0 ? cur : cur + d;
          break;
        }
      }
    }
    return Status::Ok();
  }

  // Refusals for a G0/G1 that turns a rotary axis (RFC 0010 2.3, section 4). No-op on a 3-axis
  // machine.
  Status checkRotaryMove(Vec3 from, Vec3 to, const std::map<std::string, double>& rotTarget) const {
    if (rot_.empty()) return Status::Ok();
    auto moves = [](double a, double b, bool word) {
      if (known(a) && known(b)) return a != b;
      return known(a) != known(b) || word;
    };
    std::string turning;
    for (const auto& [addr, before] : rot_)
      if (moves(before, rotTarget.at(addr), blockRotWords_.find(addr) != std::string::npos)) turning += addr;
    if (turning.empty()) return Status::Ok();
    const int linear = (moves(from.x, to.x, blockX_) ? 1 : 0) + (moves(from.y, to.y, blockY_) ? 1 : 0) +
                       (moves(from.z, to.z, blockZ_) ? 1 : 0);
    if (isOp(motion_, Op::kRapid)) {
      if (opt_.rapidPath == RapidPath::kUnset && linear + turning.size() >= 2)
        return err(K::kNeedsMachineSetting, "rapid turns rotary axis " + std::string(1, turning[0]) +
                                                " together with other axes: the control's rapid path is not set "
                                                "(machine file rapid_path; cannot verify)");
      return Status::Ok();
    }
    for (const char c : turning) {
      const std::string addr(1, c);
      if (opt_.rotaryAxes.at(addr).interpolation == RotaryInterpolation::kUnset)
        return err(K::kNeedsMachineSetting, "feed move turns rotary axis " + addr + ": how the control interpolates "
                                                "it is not set (machine file rotary." + addr + ".interpolation; cannot verify)");
    }
    if (opt_.rotaryFeedG94 == RotaryFeedG94::kUnset)
      return err(K::kNeedsMachineSetting, "feed move turns rotary axis " + std::string(1, turning[0]) +
                                              ": how the control reads F on it under G94 is not set (machine file "
                                              "controller_profile.rotary_feed_g94; cannot verify)");
    if (scale_ != 1.0)
      return err(K::kCannotVerify, "feed move turns rotary axis " + std::string(1, turning[0]) +
                                       " in inch mode: F mixing degrees and inches is not modelled (cannot verify)");
    return Status::Ok();
  }

  // Cycle, pocket and return motions (never compensated: comp is rejected around them).
  void emit(MotionKind k, Vec3 from, Vec3 to, double feed = 0.0, bool cycle = false) {
    blockMoved_ = true;
    out_->motions.push_back(makeMotion(k, from, to, feed, cycle));
  }
  void emitArc(Vec3 from, Vec3 to, Vec3 center, bool ccw, double feed, bool cycle) {
    blockMoved_ = true;
    Motion m = makeMotion(MotionKind::kArc, from, to, feed, cycle);
    m.center = center;
    m.plane = Plane::kXY;
    m.ccw = ccw;
    out_->motions.push_back(m);
  }

  // ------------------------------------------------------------------ G04
  // `code`: the dwell or cycle code; its p_without_decimal says how a P without a decimal point is
  // read ("milliseconds": P1500 = 1.5 s and P1.5 = 1.5 s; "seconds"; unset: seconds unknown).
  void recordDwell(double p, bool decimal, const Code& code, int cycleCode = 0) {
    InterpEvent e;
    e.kind = EventKind::kDwell;
    e.cycleCode = cycleCode;
    e.dwellP = p;
    e.dwellPHasDecimal = decimal;
    const std::string units = paramText(code, "p_without_decimal");
    if (units == "seconds") e.dwellSeconds = p;
    else if (units == "milliseconds") e.dwellSeconds = decimal ? p : p / 1000.0;
    addEvent(std::move(e));
  }

  Status doDwell(const Block& b, const Code& code) {
    if (b.get('X') || b.get('Y') || b.get('Z'))
      return err(K::kCannotVerify, "G04 with axis words (the dwell time is P; cannot verify)");
    auto p = w(b, 'P');
    if (!p) return err(K::kControlAlarm, "G04 needs P (dwell time)");
    if (*p < 0) return err(K::kControlAlarm, "G04 P must not be negative");
    recordDwell(*p, b.decimal.count('P') > 0, code);
    return Status::Ok();
  }

  // ------------------------------------------------------------------ G28 / G53
  Status doHome(const Block& b, const Code& code) {
    if (isCycle(motion_)) return err(K::kCannotVerify, "G28 while a canned cycle is active (cannot verify)");
    blockG28_ = true;
    const bool all = !b.get('X') && !b.get('Y') && !b.get('Z');
    // G28 without axis words homes every axis, the rotary ones too on most controls, but whether
    // and along which path is not documented for this machine.
    if (all && !rot_.empty())
      return err(K::kCannotVerify, "G28 without axis words on a machine with rotary axes: whether and how it homes "
                                   "the rotary axes is not modelled; name the linear axes (cannot verify)");
    // G28 with axis words: through the intermediate point (current point for G91 X0 / Z0),
    // then those axes to machine home. G28 without axis words: every axis straight to machine
    // zero [WB p.47]. G28 ignores the tool length offset [WB p.47]: the machine sim places the
    // home move by machine position. The interpreter's `to` on a homed axis is the program
    // position of machine zero (homeProgram), NaN when the options do not give it.
    Vec3 via = pos_;
    if (!all) {
      via = targetOf(b);
      if (!(via == pos_)) emit(MotionKind::kRapid, pos_, via);
    }
    // Tool length state after G28 (the dialect's cancels_length_offset). The home motion itself
    // keeps the state it started with; the change applies to the motions after it.
    const bool hadLength = lengthComp_;
    const std::optional<bool> g28Cancels = paramBool(code, "cancels_length_offset");
    if (hadLength && !g28Cancels) {
      lengthUnknownAfterG28_ = true;
      g28Source_ = settingSource(code, "cancels_length_offset");
    }
    const bool cancels = hadLength && g28Cancels.value_or(false);
    Vec3 to = via;
    if (all || b.get('X')) to.x = homeProgram(0, false);
    if (all || b.get('Y')) to.y = homeProgram(1, false);
    // Unset with G43 active: the program Z of machine home is not known.
    if (all || b.get('Z')) to.z = hadLength && !g28Cancels ? kNaN : homeProgram(2, hadLength && !cancels);
    emit(MotionKind::kHome, via, to);
    pos_ = to;
    if (cancels) {
      // Z did not move, but without H the same machine Z is H higher in program Z. Unknown when
      // Z was not homed and the H value is not given.
      if (!(all || b.get('Z'))) {
        auto it = opt_.homeLengthOffsets.find(hRegister_);
        const bool hKnown = hRegister_ == 0 || (it != opt_.homeLengthOffsets.end() && !hChanged_.count(hRegister_));
        pos_.z = hKnown && known(pos_.z) ? pos_.z + (hRegister_ == 0 ? 0.0 : it->second) : kNaN;
      }
      lengthComp_ = false;
      hRegister_ = -1;
    }
    return Status::Ok();
  }

  // Program coordinate (mm) of machine zero on axis a (0 X, 1 Y, 2 Z) in the active work offset,
  // or NaN when the options do not give what is needed (see InterpOptions::homeWorkOffsets).
  // withLength: G43 stays active after the G28 (the dialect says G28 keeps it), so H is part of the
  // mapping on Z.
  double homeProgram(int a, bool withLength) const {
    auto pick = [a](const Vec3& v) { return a == 0 ? v.x : a == 1 ? v.y : v.z; };
    if (a == 2 && withLength) {
      if (hRegister_ < 0 || hChanged_.count(hRegister_)) return kNaN;
    }
    if (!opt_.homeG52AtStart) return kNaN;
    double wo = kNaN;
    if (auto it = opt_.homeWorkOffsets.find(wcs_); it != opt_.homeWorkOffsets.end()) wo = pick(it->second);
    // G10 L2/L20 changes the program made to this work offset, in order (NaN: axis not given).
    for (const OffsetChange& c : out_->offsetChanges) {
      if (c.kind != OffsetChangeKind::kWorkOffset || c.target != wcs_) continue;
      const double v = pick(c.xyz);
      if (!known(v)) continue;
      wo = c.incremental ? wo + v : v;
    }
    if (!known(wo)) return kNaN;
    double h = 0.0;
    if (a == 2 && withLength && hRegister_ > 0) {
      auto it = opt_.homeLengthOffsets.find(hRegister_);
      if (it == opt_.homeLengthOffsets.end()) return kNaN;
      h = it->second;
    }
    return 0.0 - (wo + pick(*opt_.homeG52AtStart) + pick(g52_ + g92_)) - h;
  }

  Status doG53(const Block& b, const Code& code) {
    if (!opt_.allowMachineCoordinateMoves)
      return err(K::kNotEnabled, "G53 machine-coordinate move: the machine simulator does not place machine-coordinate "
                                 "moves yet (cannot verify)");
    if (isCycle(motion_)) return err(K::kCannotVerify, "G53 while a canned cycle is active (cannot verify)");
    // Reviewed 2026-12-21 against the workbook: it calls G53 "Machine Coordinate Positioning,
    // Non-Modal" (G-code table) and says it "temporarily ignores work offsets, and positions the
    // machine axes from machine home" [WB p.44, p.48], but it never says that G53 moves at rapid
    // whatever the active motion code is (unlike G28, listed as "Rapid traverse"), and every G53
    // example has G00 active. So G53 under G01/G02/G03 stays refused until the operator's manual
    // or the control confirms how it moves.
    if (!isOp(motion_, Op::kRapid)) return err(K::kCannotVerify, "G53 is modelled only as a rapid (G00) move (cannot verify)");
    if (incremental_) return err(K::kCannotVerify, "G53 in G91 (cannot verify)");
    // The workbook says to cancel the tool length offset with G49 in the G53 block [WB p.48]; with
    // G43 still active the control's behaviour is not documented.
    if (lengthComp_ && b.get('Z')) {
      if (paramBool(code, "ignores_length_offset") != true)
        return err(K::kNeedsMachineSetting, "G53 Z with tool length compensation active: whether G53 ignores the tool "
                                            "length offset is not set (" + settingSource(code, "ignores_length_offset") +
                                            "; or program G53 G49 Z..) (cannot verify)");
      // ASSUMPTION (machinist question 9): the G53 move goes to the commanded machine Z with no
      // tool length offset; what H does on the next program Z move is not known (see options).
      lengthUnknownAfterG53_ = true;
    }
    if (!b.get('X') && !b.get('Y') && !b.get('Z')) return err(K::kControlAlarm, "G53 without axis words");
    blockG53_ = true;
    Vec3 to = pos_;
    Vec3 machine = nanVec();
    if (auto x = b.get('X')) { machine.x = len(*x); to.x = kNaN; }
    if (auto y = b.get('Y')) { machine.y = len(*y); to.y = kNaN; }
    if (auto z = b.get('Z')) { machine.z = len(*z); to.z = kNaN; }
    Motion m = makeMotion(MotionKind::kRapid, pos_, to, 0.0, false);
    m.machineCoords = true;
    m.machineTo = machine;
    blockMoved_ = true;
    out_->motions.push_back(m);
    pos_ = to;
    return Status::Ok();
  }

  // ------------------------------------------------------------------ offsets: G10, G52, G92
  Status offsetsAllowed(const char* code) const {
    if (!opt_.allowOffsetChanges)
      return err(K::kNotEnabled, std::string(code) + " changes offsets during the run; the machine simulator does not "
                                                     "apply offset changes yet (cannot verify)");
    return Status::Ok();
  }

  void recordOffset(OffsetChange c) {
    c.program = program_;
    c.line = line_;
    c.motionIndex = out_->motions.size();
    out_->offsetChanges.push_back(std::move(c));
  }

  Status doG10(const Block& b, const Code& code) {
    if (auto st = offsetsAllowed("G10"); !st.ok()) return st;
    auto l = w(b, 'L');
    auto p = w(b, 'P');
    if (!l || !isInteger(*l)) return err(K::kControlAlarm, "G10 needs L");
    if (!p || !isInteger(*p)) return err(K::kControlAlarm, "G10 needs P");
    const int li = static_cast<int>(std::lround(*l));
    const int pi = static_cast<int>(std::lround(*p));
    OffsetChange c;
    c.incremental = incremental_;
    const bool axes = b.get('X') || b.get('Y') || b.get('Z');
    if (li == 2 || li == 20) {
      // L2 P1..Pn: the work offsets l2_registers; L20 P: the indexed bank l20_register over l20_range.
      const ctl::ParamValue* l2 = literal(code, "l2_registers");
      const ctl::ParamValue* l20 = literalRange(code, "l20_range");
      const std::string bank = literalText(code, "l20_register");
      if (!l2 || l2->kind != PK::kTextList || l2->list.empty()) return unsetParameter(code, "l2_registers");
      if (!l20) return unsetParameter(code, "l20_range");
      if (bank.empty()) return unsetParameter(code, "l20_register");
      const int l2Count = static_cast<int>(l2->list.size());
      if (li == 2 && (pi < 1 || pi > l2Count))
        return err(K::kCannotVerify, "G10 L2 is modelled for P1..P" + std::to_string(l2Count) + " (" + l2->list.front() +
                                         ".." + l2->list.back() + ") only (cannot verify)");
      if (li == 20 && (pi < l20->lo || pi > l20->hi))
        return err(K::kControlAlarm, "G10 L20 needs P" + std::to_string(l20->lo) + "..P" + std::to_string(l20->hi));
      if (!axes) return err(K::kControlAlarm, "G10 L" + std::to_string(li) + " without X, Y or Z");
      c.kind = OffsetChangeKind::kWorkOffset;
      c.target = li == 2 ? l2->list[static_cast<std::size_t>(pi - 1)] : registerName(bank, pi);
      if (auto x = b.get('X')) c.xyz.x = len(*x);
      if (auto y = b.get('Y')) c.xyz.y = len(*y);
      if (auto z = b.get('Z')) c.xyz.z = len(*z);
      // The active work offset moved: the tool's program-frame position on those axes is no longer
      // known to the interpreter.
      if (c.target == wcs_) {
        if (known(c.xyz.x)) pos_.x = kNaN;
        if (known(c.xyz.y)) pos_.y = kNaN;
        if (known(c.xyz.z)) pos_.z = kNaN;
        if (isCycle(motion_)) return err(K::kCannotVerify, "G10 changes the active work offset during a canned cycle (cannot verify)");
      }
    } else if (li >= 10 && li <= 13) {
      if (axes) return err(K::kCannotVerify, "G10 L" + std::to_string(li) + " with axis words (cannot verify)");
      auto r = w(b, 'R');
      if (!r) return err(K::kControlAlarm, "G10 L" + std::to_string(li) + " needs R (the offset value)");
      if (pi < 1) return err(K::kControlAlarm, "G10 L" + std::to_string(li) + " needs P1 or more");
      c.value = len(*r);
      if (li == 10 || li == 11) {
        c.kind = li == 10 ? OffsetChangeKind::kToolLength : OffsetChangeKind::kToolLengthWear;
        c.target = "H" + std::to_string(pi);
        if (lengthComp_ && pi == hRegister_)
          return err(K::kCannotVerify, "G10 changes H" + std::to_string(pi) + " while G43 uses it (cannot verify)");
        hChanged_.insert(pi);
      } else {
        c.kind = li == 12 ? OffsetChangeKind::kDiameter : OffsetChangeKind::kDiameterWear;
        c.target = "D" + std::to_string(pi);
        dChanged_.insert(pi);
      }
    } else {
      return err(K::kCannotVerify, "G10 L" + std::to_string(li) + " is not modelled (cannot verify)");
    }
    recordOffset(std::move(c));
    return Status::Ok();
  }

  // offset.local_shift / coordinate_set style: only persistent_through_reset (the Haas setting
  // value HAAS, Setting 33) is modelled.
  Status coordinateStyleIsHaas(const char* code, const Code& c) const {
    if (paramText(c, "style") != "persistent_through_reset") {
      const std::string label = settingLabel(c, "style");
      return err(K::kNeedsMachineSetting, std::string(code) + " depends on " +
                                              (label.empty() ? std::string("the coordinate system setting") : label + " (coordinate system)") +
                                              "; only HAAS is modelled and the machine profile does not say HAAS (cannot verify)");
    }
    return Status::Ok();
  }

  Status doG52(const Block& b, const Code& code) {
    if (auto st = offsetsAllowed("G52"); !st.ok()) return st;
    if (auto st = coordinateStyleIsHaas("G52", code); !st.ok()) return st;
    if (incremental_) return err(K::kCannotVerify, "G52 in G91 (cannot verify)");
    if (isCycle(motion_)) return err(K::kCannotVerify, "G52 while a canned cycle is active (cannot verify)");
    if (!b.get('X') && !b.get('Y') && !b.get('Z')) return err(K::kControlAlarm, "G52 without X, Y or Z");
    // ASSUMPTION: an axis not given keeps its G52 value ("cancelled with G52 X0 and/or Y0 and/or
    // Z0" [WB p.44]). The new local origin is relative to the work offset, not cumulative.
    Vec3 shift = g52_;
    if (auto x = b.get('X')) shift.x = len(*x);
    if (auto y = b.get('Y')) shift.y = len(*y);
    if (auto z = b.get('Z')) shift.z = len(*z);
    pos_ = pos_ - (shift - g52_);  // the tool does not move; its program coordinates do
    g52_ = shift;
    OffsetChange c;
    c.kind = OffsetChangeKind::kLocalShift;
    c.target = "G52";
    c.xyz = shift;
    recordOffset(std::move(c));
    return Status::Ok();
  }

  Status doG92(const Block& b, const Code& code) {
    if (auto st = offsetsAllowed("G92"); !st.ok()) return st;
    if (auto st = coordinateStyleIsHaas("G92", code); !st.ok()) return st;
    if (incremental_) return err(K::kCannotVerify, "G92 in G91 (cannot verify)");
    if (isCycle(motion_)) return err(K::kCannotVerify, "G92 while a canned cycle is active (cannot verify)");
    if (!b.get('X') && !b.get('Y') && !b.get('Z')) return err(K::kControlAlarm, "G92 without X, Y or Z");
    // ASSUMPTION (Setting 33 HAAS, "Set Work Coordinate Value (Fanuc) (HAAS)" [WB p.16]): G92 shifts
    // every work coordinate system so the tool's current position reads as the given values; an
    // axis not given is unchanged. G92 cancels G52 [WB p.44].
    Vec3 cmd = pos_;
    auto take = [&](char c, double& v) -> Status {
      if (auto a = b.get(c)) {
        if (!known(v)) return err(K::kUnknownPosition, std::string("G92 ") + c + " from an unknown position");
        v = len(*a);
      }
      return Status::Ok();
    };
    if (auto st = take('X', cmd.x); !st.ok()) return st;
    if (auto st = take('Y', cmd.y); !st.ok()) return st;
    if (auto st = take('Z', cmd.z); !st.ok()) return st;
    // The machine position does not change: W + g52 + g92 + pos == W + 0 + g92' + cmd on each given
    // axis. On an axis not given, G52 being cancelled would move the program frame by an amount the
    // workbook does not state, so a G52 shift there is refused.
    const char* names = "XYZ";
    const double given[3] = {b.get('X') ? 1.0 : 0.0, b.get('Y') ? 1.0 : 0.0, b.get('Z') ? 1.0 : 0.0};
    double* g92a[3] = {&g92_.x, &g92_.y, &g92_.z};
    const double g52a[3] = {g52_.x, g52_.y, g52_.z};
    const double posa[3] = {pos_.x, pos_.y, pos_.z};
    const double cmda[3] = {cmd.x, cmd.y, cmd.z};
    for (int a = 0; a < 3; ++a)
      if (given[a] == 0.0 && g52a[a] != 0.0)
        return err(K::kCannotVerify, std::string("G92 without ") + names[a] + " while G52 shifts " + names[a] +
                                         " (cannot verify)");
    for (int a = 0; a < 3; ++a)
      if (given[a] != 0.0) *g92a[a] = g52a[a] + *g92a[a] + posa[a] - cmda[a];
    g52_ = {};
    pos_ = cmd;
    OffsetChange c;
    c.kind = OffsetChangeKind::kG92Shift;
    c.target = "G92";
    c.xyz = g92_;
    recordOffset(std::move(c));
    return Status::Ok();
  }

  // ------------------------------------------------------------------ arcs
  // `tolerance`: start / end radius mismatch allowed, mm (motion.arc tolerance).
  Status doArc(const Block& b, Vec3 target, bool ccw, double tolerance) {
    // Map to the arc plane: (u, v) in-plane, w = helical axis.
    auto split = [&](Vec3 p, double& u, double& v, double& wv) {
      switch (plane_) {
        case Plane::kXY: u = p.x; v = p.y; wv = p.z; break;
        case Plane::kXZ: u = p.z; v = p.x; wv = p.y; break;  // G18: Z-X plane
        case Plane::kYZ: u = p.y; v = p.z; wv = p.x; break;
      }
    };
    double su = kNaN, sv = kNaN, sw = kNaN, eu = kNaN, ev = kNaN, ew = kNaN;
    split(pos_, su, sv, sw);
    split(target, eu, ev, ew);
    if (!known(su) || !known(sv) || !known(eu) || !known(ev)) return err(K::kUnknownPosition, "arc from an unknown position");
    if (feed_ <= 0.0) return err(K::kControlAlarm, "arc without feed rate");
    double cu, cv;
    const char iu = plane_ == Plane::kXY ? 'I' : plane_ == Plane::kXZ ? 'K' : 'J';
    const char iv = plane_ == Plane::kXY ? 'J' : plane_ == Plane::kXZ ? 'I' : 'K';
    // The centre word along the plane normal has no meaning here (K in G17, J in G18, I in G19);
    // seeing one usually means the program was written for another plane. Controls differ
    // (alarm or ignore), so it is "cannot verify" rather than silently dropped.
    const char normal = plane_ == Plane::kXY ? 'K' : plane_ == Plane::kXZ ? 'J' : 'I';
    if (b.get(normal))
      return err(K::kArcPlaneWords, std::string(1, normal) + " is not a centre word for an arc in " +
                                        (plane_ == Plane::kXY ? "G17" : plane_ == Plane::kXZ ? "G18" : "G19") +
                                        " (wrong plane?) (cannot verify)");
    const auto wu = w(b, iu), wvv = w(b, iv), wr = w(b, 'R');
    if (wr && (wu || wvv)) return err(K::kArcGeometry, "arc with both R and I/J/K centre words (cannot verify)");
    if (wr) {
      const double rr = len(*wr);
      const double dx = eu - su, dy = ev - sv, d = std::hypot(dx, dy);
      if (d < 1e-12) return err(K::kArcGeometry, "R-format arc with identical start and end");
      if (d > 2 * std::fabs(rr) + tolerance) return err(K::kArcGeometry, "R-format arc radius too small");
      const double h = std::sqrt(std::max(0.0, rr * rr - d * d / 4));
      // Center on the left of start->end for (ccw, R>0 short arc); flip for cw or R<0.
      double side = ccw ? 1.0 : -1.0;
      if (rr < 0) side = -side;
      cu = su + dx / 2 - side * h * dy / d;
      cv = sv + dy / 2 + side * h * dx / d;
    } else {
      if (!wu && !wvv) return err(K::kArcGeometry, "arc without center (I/J/K or R)");
      cu = su + len(wu.value_or(0.0));
      cv = sv + len(wvv.value_or(0.0));
    }
    const double r0 = std::hypot(su - cu, sv - cv), r1 = std::hypot(eu - cu, ev - cv);
    if (std::fabs(r0 - r1) > tolerance)
      return err(K::kArcGeometry, "arc radius mismatch: start " + fmt(r0) + " end " + fmt(r1));
    Vec3 center;
    switch (plane_) {
      case Plane::kXY: center = {cu, cv, sw}; break;
      case Plane::kXZ: center = {cv, sw, cu}; break;
      case Plane::kYZ: center = {sw, cu, cv}; break;
    }
    (void)ew;
    const Vec3 from = pos_;
    pos_ = target;
    return emitMove(MotionKind::kArc, from, target, feed_, center, ccw);
  }

  // ------------------------------------------------------------------ canned cycles
  void clearCycle() {
    cycleActive_ = false;
    initialZ_ = cycleZ_ = cycleR_ = cycleQ_ = kNaN;
    cycleP_ = kNaN;
    cyclePDecimal_ = false;
    peckIJK_ = false;
    peckI_ = peckJ_ = peckK_ = kNaN;
    shiftIJ_ = false;
    shiftI_ = shiftJ_ = 0.0;
  }

  // Reads the cycle words of the block into the modal cycle state and checks them. `allowL`: the
  // block's L belongs to the cycle (not to a pattern in the same block). Returns the L count.
  Result<int> loadCycleWords(const Block& b, bool allowL) {
    if (plane_ != Plane::kXY) return err(K::kCannotVerify, "canned cycles outside G17 (cannot verify)");
    if (incremental_) return err(K::kCannotVerify, "canned cycles in G91 are not supported");
    if (!cycleActive_) {
      if (!known(pos_.z)) return err(K::kUnknownPosition, "canned cycle with unknown Z (initial level)");
      initialZ_ = pos_.z;  // G98 level: Z where the cycle was first defined [WB p.72]
      cycleActive_ = true;
    }
    if (auto z = w(b, 'Z')) cycleZ_ = len(*z);
    if (auto r = w(b, 'R')) cycleR_ = len(*r);
    // The active cycle (motion_ is a cycle here); the words it reads are the catalogue's.
    const Code& g = *motion_;
    const bool peck = g.op == Op::kPeckChipBreak || g.op == Op::kPeckFullRetract;
    const bool boringShift = g.op == Op::kFineBore || g.op == Op::kBackBore;
    const auto q = g.reads('Q') ? w(b, 'Q') : std::nullopt;
    if (g.reads('P')) {
      if (auto p = w(b, 'P')) {
        if (*p < 0) return err(K::kControlAlarm, "dwell P must not be negative");
        cycleP_ = *p;
        cyclePDecimal_ = b.decimal.count('P') > 0;
      }
    }
    if (peck) {
      const auto i = w(b, 'I'), j = w(b, 'J'), k = w(b, 'K');
      if (q && (i || j || k)) return err(K::kCannotVerify, "Q together with I/J/K in a peck cycle (cannot verify)");
      if (i || j || k) {
        if (!i || !j || !k) return err(K::kCannotVerify, "peck cycle I/J/K must be given together (cannot verify)");
        peckIJK_ = true;
        peckI_ = len(*i);
        peckJ_ = len(*j);
        peckK_ = len(*k);
      } else if (q) {
        peckIJK_ = false;
        cycleQ_ = len(*q);
      }
      if (peckIJK_) {
        if (!(peckI_ > 0.0) || !(peckJ_ >= 0.0) || !(peckK_ > 0.0))
          return err(K::kControlAlarm, "peck cycle needs I > 0, J >= 0, K > 0");
      } else if (!(cycleQ_ > 0.0)) {
        return err(K::kControlAlarm, "peck cycle needs Q > 0");
      }
    }
    if (boringShift) {
      const auto i = w(b, 'I'), j = w(b, 'J');
      if (q && (i || j)) return err(K::kCannotVerify, "boring shift given both as Q and as I/J (cannot verify)");
      if (i || j) {
        shiftIJ_ = true;
        shiftI_ = len(i.value_or(0.0));
        shiftJ_ = len(j.value_or(0.0));
      } else if (q) {
        shiftIJ_ = false;
        cycleQ_ = len(*q);
      }
      if (!shiftIJ_) {
        if (!(cycleQ_ > 0.0)) return err(K::kControlAlarm, g.name + " needs a shift: Q > 0 or I/J");
        if (shiftOf(g, 1.0) == std::nullopt) {
          const std::string label = settingLabel(g, "shift_direction");
          return err(K::kNeedsMachineSetting, g.name + " Q shifts in the " + (label.empty() ? "shift" : label) +
                                                  " direction, which the machine profile does not give (cannot verify)");
        }
      } else if (shiftI_ == 0.0 && shiftJ_ == 0.0) {
        return err(K::kControlAlarm, g.name + " shift I/J is zero");
      }
    }
    int count = 1;
    if (allowL) {
      if (auto l = w(b, 'L')) {
        if (!isInteger(*l) || *l < 0 || *l > 1)
          return err(K::kCannotVerify, "canned cycle L other than L0/L1 in G90 (repeats need G91; cannot verify)");
        count = static_cast<int>(std::lround(*l));
      }
    }
    if (!known(cycleZ_) || !known(cycleR_)) return err(K::kControlAlarm, "canned cycle needs Z and R");
    if (feed_ <= 0.0) return err(K::kControlAlarm, "canned cycle without feed rate");
    if (g.op == Op::kBackBore) {
      // Back bore: R is the bottom (rapid in below the part), Z is above it (bore up) [WB p.94].
      if (cycleZ_ <= cycleR_) return err(K::kControlAlarm, "G77: Z must be above R (back bore)");
      if (!returnToInitial_)
        return err(K::kCannotVerify, "G77 with G99: where the tool retracts is not documented (use G98; cannot verify)");
      if (initialZ_ <= cycleZ_) return err(K::kControlAlarm, "G77: the initial level must be above Z");
    } else if (cycleR_ <= cycleZ_) {
      return err(K::kControlAlarm, "R plane must be above Z");
    }
    return count;
  }

  // A cycle-defining block with no X and no Y: the cycle's block_without_xy parameter. "drills"
  // (the only value modelled): one hole at the current XY [WB p.71], as Haas Setting 28 ON, the
  // shop control's value, read from its settings page photos (docs/hsim/shop-haas-settings.md).
  // "unset": refused. With Setting 28 OFF that block would drill nothing (not modelled).
  Status doCycle(const Block& b) {
    cycleCode_ = motion_->number();
    patternCode_ = 0;
    auto count = loadCycleWords(b, true);
    if (!count.ok()) return count.error();
    if (count.value() != 0 && !b.get('X') && !b.get('Y') && literalText(*motion_, "block_without_xy") != "drills")
      return unsetParameter(*motion_, "block_without_xy");
    Vec3 xy = pos_;
    if (auto x = b.get('X')) xy.x = len(*x);
    if (auto y = b.get('Y')) xy.y = len(*y);
    if (count.value() == 0) {
      // L0: the cycle is defined but runs at the next position [WB p.70]. Whether an X/Y in the
      // same block is moved to first is not documented.
      if (b.get('X') || b.get('Y')) return err(K::kCannotVerify, "canned cycle L0 with X/Y (cannot verify)");
      return Status::Ok();
    }
    if (!known(xy.x) || !known(xy.y)) return err(K::kUnknownPosition, "canned cycle position unknown");
    return runCycleAt({xy.x, xy.y});
  }

  // One hole of the active canned cycle at `hole` (rapid there at the current, or R if lower,
  // level; the cycle; the retract).
  Status runCycleAt(Vec2 hole) {
    if (!known(pos_.z)) return err(K::kUnknownPosition, "canned cycle from an unknown Z");
    const Op op = motion_->op;
    const int g = motion_->number();  // the cycle's code number for InterpEvent::cycleCode
    const bool backBore = op == Op::kBackBore;
    // Tool below R at the start of a hole (review finding 2): the control either moves XY at the
    // current Z and then rapids up to R, or raises Z first; the order is not documented, and
    // `clear` below would draw one diagonal rapid that is neither. G77 is exempt: its R is the
    // bottom of the part and the tool rapids in at its current level.
    if (!backBore && pos_.z < cycleR_ - kEps)
      return err(K::kCannotVerify, "canned cycle started with the tool at Z" + fmt(pos_.z / scale_) +
                                       ", below the R plane R" + fmt(cycleR_ / scale_) +
                                       ": the order of the XY move and the rise to R is not documented "
                                       "(cannot verify)");
    const double retractZ = returnToInitial_ ? initialZ_ : cycleR_;
    const double clear = backBore ? pos_.z : std::max(pos_.z, cycleR_);
    auto at = [&](double z) { return Vec3{hole.x, hole.y, z}; };

    Vec3 p = pos_;
    auto rapid = [&](Vec3 to) { if (!(to == p)) emit(MotionKind::kRapid, p, to, 0.0, true); p = to; };
    auto feed = [&](Vec3 to) { emit(MotionKind::kLinear, p, to, feed_, true); p = to; };
    auto dwellAtBottom = [&]() { if (known(cycleP_)) recordDwell(cycleP_, cyclePDecimal_, *motion_, g); };
    const bool spindleWas = spindleOn_;
    const int dirWas = spindleDir_;
    const bool orientedWas = oriented_;
    // G76/G77 stop the spindle at its oriented position before the shift [WB p.93-94]; G86
    // just stops it (angle unknown).
    auto spindleStop = [&](bool orient) { spindleOn_ = false; spindleDir_ = 0; oriented_ = orient; };
    auto spindleRestore = [&]() { spindleOn_ = spindleWas; spindleDir_ = dirWas; oriented_ = orientedWas; };
    // Shift away from the wall (G76/G77): Setting 27 direction by Q, or I/J [WB p.93-94].
    Vec2 shift{shiftI_, shiftJ_};
    if (!shiftIJ_)
      if (auto q = shiftOf(*motion_, cycleQ_)) shift = *q;  // unset: refused in loadCycleWords
    auto shifted = [&](double z) { return Vec3{hole.x + shift.x, hole.y + shift.y, z}; };

    rapid(at(clear));  // move over the hole at the current (or R, if lower) level
    switch (op) {
      case Op::kDrill:
        rapid(at(cycleR_)); feed(at(cycleZ_)); rapid(at(retractZ));
        break;
      case Op::kDrillDwell:
        rapid(at(cycleR_)); feed(at(cycleZ_)); dwellAtBottom(); rapid(at(retractZ));
        break;
      case Op::kReam:
        rapid(at(cycleR_)); feed(at(cycleZ_)); feed(at(cycleR_)); rapid(at(retractZ));
        break;
      case Op::kBoreDwell:
        rapid(at(cycleR_)); feed(at(cycleZ_)); dwellAtBottom(); feed(at(cycleR_)); rapid(at(retractZ));
        break;
      case Op::kTapRigid: {
        // The tapping cycle starts the spindle itself [WB p.92]: forward in (M03 for a right-hand
        // tap, G84; M04 for a left-hand one, G74), reversed out. ASSUMPTION: the spindle runs
        // forward again after the cycle. Each reversal while the spindle runs is reported as an
        // event (cycle time, V8).
        const std::string hand = literalText(*motion_, "hand");
        if (hand != "right" && hand != "left") return unsetParameter(*motion_, "hand");
        const int fwd = hand == "right" ? 1 : -1;
        if (spindleOn_ && spindleDir_ == -fwd) spindleReversed(fwd, g);
        spindleOn_ = true;
        spindleDir_ = fwd;
        oriented_ = false;
        rapid(at(cycleR_));
        feed(at(cycleZ_));
        spindleReversed(-fwd, g);  // at the hole bottom
        spindleDir_ = -fwd;
        feed(at(cycleR_));
        spindleReversed(fwd, g);   // back at R
        spindleDir_ = fwd;
        rapid(at(retractZ));
        break;
      }
      case Op::kBoreStop:
        // Bore in, spindle stop, rapid out; ASSUMPTION: the spindle restarts at the retract level.
        rapid(at(cycleR_)); feed(at(cycleZ_));
        spindleStop(false); rapid(at(retractZ)); spindleRestore();
        break;
      case Op::kFineBore:
        // Bore in, dwell, orient (spindle stopped), shift, rapid out, shift back, spindle on.
        // ASSUMPTION: the shift moves are rapids; the spindle restarts after the shift back.
        rapid(at(cycleR_)); feed(at(cycleZ_)); dwellAtBottom();
        spindleStop(true);
        rapid(shifted(cycleZ_)); rapid(shifted(retractZ)); rapid(at(retractZ));
        spindleRestore();
        break;
      case Op::kBackBore:
        // Stop, shift, rapid in (to R, below the part), shift back, spindle on, bore up to Z, stop,
        // shift, rapid out, shift back [WB p.94]. ASSUMPTION: the tool goes over the hole before the
        // first shift, the shift moves are rapids, and the spindle restarts after the last shift back.
        spindleStop(true);
        rapid(shifted(clear)); rapid(shifted(cycleR_)); rapid(at(cycleR_));
        spindleRestore();
        feed(at(cycleZ_));
        spindleStop(true);
        rapid(shifted(cycleZ_)); rapid(shifted(initialZ_)); rapid(at(initialZ_));
        spindleRestore();
        break;
      case Op::kPeckFullRetract: case Op::kPeckChipBreak: {
        const bool full = op == Op::kPeckFullRetract;
        // G83: reapproach_clearance (Setting 22) and retract_above_r (Setting 52); G73: retract.
        const std::optional<double> reapproach = paramNumber(*motion_, "reapproach_clearance");
        const std::optional<double> retractAboveR = paramNumber(*motion_, "retract_above_r");
        const std::optional<double> chipBreak = paramNumber(*motion_, "retract");
        if (full && !reapproach) return unsetParameter(*motion_, "reapproach_clearance");
        if (full && !retractAboveR) return unsetParameter(*motion_, "retract_above_r");
        if (!full && !chipBreak) return unsetParameter(*motion_, "retract");
        rapid(at(cycleR_));
        double depth = cycleR_;
        int n = 0;
        while (depth > cycleZ_ + kEps) {
          const double step = peckIJK_ ? std::max(peckI_ - n * peckJ_, peckK_) : cycleQ_;
          const double next = std::max(depth - step, cycleZ_);
          if (full && n > 0) rapid(at(depth + *reapproach));  // Setting 22 above the last peck
          feed(at(next));
          depth = next;
          ++n;
          if (depth > cycleZ_ + kEps) rapid(at(full ? cycleR_ + *retractAboveR : depth + *chipBreak));
          if (n > 100000) return err(K::kRunawayProgram, "peck cycle with more than 100000 pecks");
        }
        dwellAtBottom();
        rapid(at(retractZ));
        break;
      }
      default: return err(K::kUnsupportedCode, "unsupported cycle");  // not a cycle behaviour
    }
    pos_ = p;
    return Status::Ok();
  }

  // ------------------------------------------------------------------ G70 / G71 / G72
  Status doPattern(const Block& b, const Code& code, bool definingCycle) {
    const std::string& name = code.name;
    const Op op = code.op;
    if (!isCycle(motion_)) return err(K::kControlAlarm, name + " needs an active canned cycle");
    if (incremental_) return err(K::kCannotVerify, name + " in G91 (cannot verify)");
    // The workbook allows the pattern centre / start in the G70 block, but not whether the tool
    // moves there first.
    if (b.get('X') || b.get('Y'))
      return err(K::kCannotVerify, name + " with X/Y: whether the control moves to that point first is not "
                                          "documented (position in the block before; cannot verify)");
    cycleCode_ = motion_->number();
    patternCode_ = code.number();
    // The cycle words (Z, R, ...) may be in the pattern block, with or without the cycle code; a
    // cycle in the same block does not drill at the start position [WB p.96-98].
    auto loaded = loadCycleWords(b, false);
    if (!loaded.ok()) return loaded.error();
    (void)definingCycle;
    if (!known(pos_.x) || !known(pos_.y)) return err(K::kUnknownPosition, name + " from an unknown position");
    const auto i = w(b, 'I'), j = w(b, 'J'), l = w(b, 'L');
    const auto k = op == Op::kBoltArc ? w(b, 'K') : std::nullopt;
    if (!i || !j || !l) return err(K::kCannotVerify, name + " needs I, J and L (cannot verify)");
    if (op == Op::kBoltArc && !k) return err(K::kCannotVerify, name + " needs K (angular spacing; cannot verify)");
    if (!isInteger(*l) || *l < 1) return err(K::kControlAlarm, name + " L must be a positive integer");
    const int count = static_cast<int>(std::lround(*l));
    if (count > 10000) return err(K::kCannotVerify, name + " with more than 10000 holes (cannot verify)");
    const Vec2 c{pos_.x, pos_.y};
    const double start = degToRad(*j);  // from 3 o'clock, CCW positive [WB p.95]
    std::vector<Vec2> holes;
    if (op == Op::kBoltCircle || op == Op::kBoltArc) {
      if (!(*i > 0.0))
        return err(K::kCannotVerify, name + " with I <= 0 (the radius; a negative I is not documented; cannot verify)");
      const double r = len(*i);
      const double step = op == Op::kBoltCircle ? 2 * kPi / count : degToRad(*k);
      if (op == Op::kBoltArc && *k == 0.0) return err(K::kControlAlarm, name + " K (angular spacing) is zero");
      for (int n = 0; n < count; ++n) {
        const double a = start + n * step;
        holes.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a)});
      }
    } else {
      const std::string firstHole = paramText(code, "first_hole");
      if (firstHole != "at_start_point" && firstHole != "one_spacing_from_start")
        return err(K::kNeedsMachineSetting, "G72: whether the first hole is at the start point is not documented; set "
                                            "boltLineFirstHole once the machinist confirms it (cannot verify)");
      if (*i == 0.0) return err(K::kControlAlarm, name + " I (spacing) is zero");
      const double s = len(*i);
      const int first = firstHole == "at_start_point" ? 0 : 1;
      for (int n = 0; n < count; ++n) {
        const double d = (n + first) * s;
        holes.push_back({c.x + d * std::cos(start), c.y + d * std::sin(start)});
      }
    }
    // ASSUMPTION: the tool goes straight from hole to hole (no return to the centre) and stays at
    // the last hole after the pattern.
    for (const Vec2& h : holes)
      if (auto st = runCycleAt(h); !st.ok()) return st;
    return Status::Ok();
  }

  // ------------------------------------------------------------------ G12 / G13
  Status doPocket(const Block& b, const Code& code) {
    const std::string& name = code.name;
    const std::string direction = literalText(code, "direction");
    if (direction != "cw" && direction != "ccw") return unsetParameter(code, "direction");
    const bool ccw = direction == "ccw";
    if (paramText(code, "path") != "semicircle_lead_in")
      return err(K::kNeedsMachineSetting, name + " circular pocket: the exact tool path (lead-in) is not documented; "
                                                 "set circularPocketPath once the machinist confirms it (cannot verify)");
    if (plane_ != Plane::kXY) return err(K::kCannotVerify, name + " outside G17 (cannot verify)");
    if (isCycle(motion_)) return err(K::kCannotVerify, name + " while a canned cycle is active (cannot verify)");
    if (b.get('X') || b.get('Y'))
      return err(K::kCannotVerify, name + " with X/Y: how the control moves to the centre is not documented "
                                          "(position in the block before; cannot verify)");
    if (w(b, 'K') || w(b, 'Q'))
      return err(K::kCannotVerify, name + " with K/Q (multi-pass spiral) is not modelled (cannot verify)");
    if (!known(pos_.x) || !known(pos_.y) || !known(pos_.z))
      return err(K::kUnknownPosition, name + " from an unknown position");
    auto i = w(b, 'I');
    if (!i || !(*i > 0.0)) return err(K::kControlAlarm, name + " needs I > 0 (radius)");
    auto d = b.get('D');
    if (!d) return err(K::kCannotVerify, name + " without D in the block (cannot verify)");
    const int dv = static_cast<int>(std::lround(*d));
    double toolR = 0.0;  // D0: no compensation [WB p.49]
    if (dv != 0) {
      const std::optional<bool> diameter = dIsDiameter(code);
      if (!diameter)
        return err(K::kNeedsMachineSetting, name + " needs the D-register measure " + dMeasureWhat(code) +
                                                " in the machine profile");
      auto r = dRadius(dv, *diameter);
      if (!r.ok()) return r.error();
      toolR = r.value();
    }
    const double r = len(*i) - toolR;
    if (!(r > 1e-9)) return err(K::kControlAlarm, name + " radius I is not larger than the tool radius");
    const auto l = w(b, 'L');
    int loops = 1;
    if (l) {
      if (!isInteger(*l) || *l < 1) return err(K::kControlAlarm, name + " L must be a positive integer");
      loops = static_cast<int>(std::lround(*l));
      if (loops > 1 && (!incremental_ || !b.get('Z')))
        return err(K::kCannotVerify, name + " L > 1 needs G91 and Z (cannot verify)");
      if (loops > 10000) return err(K::kCannotVerify, name + " with more than 10000 loops (cannot verify)");
    }
    if (feed_ <= 0.0) return err(K::kControlAlarm, name + " without feed rate");
    cycleCode_ = code.number();
    patternCode_ = 0;
    // Path (setting circular_pocket_path "semicircle_lead_in"), ASSUMPTION for the machinist to confirm
    // on the control's graphics: per loop, Z (absolute, or the G91 increment) at F at the centre C;
    // then a half circle of radius r/2 about C + (r/2, 0) from C to C + (r, 0); the full circle of
    // radius r about C (as two half circles); a half circle about C + (r/2, 0) back to C. All arcs
    // CW for G12, CCW for G13, at F. The tool stays at the centre at depth [WB p.49].
    const Vec3 c0 = pos_;
    Vec3 p = pos_;
    for (int n = 0; n < loops; ++n) {
      if (auto z = b.get('Z')) {
        const double zt = incremental_ ? p.z + len(*z) : len(*z);
        if (zt != p.z) {
          emit(MotionKind::kLinear, p, {p.x, p.y, zt}, feed_, true);
          p.z = zt;
        }
      }
      const Vec3 ctr{c0.x, c0.y, p.z};
      const Vec3 mid{c0.x + r / 2, c0.y, p.z};
      const Vec3 east{c0.x + r, c0.y, p.z};
      const Vec3 west{c0.x - r, c0.y, p.z};
      emitArc(ctr, east, mid, ccw, feed_, true);
      emitArc(east, west, ctr, ccw, feed_, true);
      emitArc(west, east, ctr, ccw, feed_, true);
      emitArc(east, ctr, mid, ccw, feed_, true);
      p = ctr;
    }
    pos_ = p;
    return Status::Ok();
  }

  // ------------------------------------------------------------------ state
  const InterpOptions& opt_;
  InterpResult* out_ = nullptr;
  int line_ = 0;
  std::string program_;
  mutable std::set<char> used_;
  mutable RefusalKind failKind_ = RefusalKind::kNone;
  Vec3 pos_{kNaN, kNaN, kNaN};
  const Prepared& d_;
  Plane plane_;
  double scale_;  // 25.4 while the program is in inch
  bool incremental_;
  const Code* motion_;               // the active motion mode (power-up: the dialect's)
  double feed_ = 0.0;
  double rpm_ = 0.0;
  bool spindleOn_ = false;
  int spindleDir_ = 0;
  bool oriented_ = false;            // stopped at the oriented position (M19, G76/G77 stop)
  bool flood_ = false, tsc_ = false;
  int tool_ = 0, selectedTool_ = 0;
  bool lengthComp_ = false;
  int hRegister_ = -1;
  bool lengthUnknownAfterG28_ = false;  // G28 with G43 active and its cancels_length_offset unset
  std::string g28Source_;               // where that is set, for the message (settingSource)
  bool lengthUnknownAfterG53_ = false;  // G53 Z with G43 active (g53IgnoresLengthOffset)
  bool returnToInitial_;
  std::string wcs_;
  Vec3 g52_{}, g92_{};
  std::set<int> dChanged_, hChanged_;
  bool warnedIntegerF_ = false;
  // Per-block flags copied onto the block's motions.
  bool blockToolChange_ = false, blockG28_ = false, blockG53_ = false;
  bool blockMoved_ = false;                      // the block generated a motion (or handed one to comp)
  bool blockX_ = false, blockY_ = false, blockZ_ = false;  // axis words of the block
  // Rotary joints (V5 M1): address -> joint value in degrees (NaN: not established). Kept in
  // degrees so the program's decimal values add without radian rounding; converted per motion.
  std::map<std::string, double> rot_;
  std::map<std::string, double> rotBefore_;  // rot_ at the start of the block
  std::string blockRotWords_;                // rotary addresses written in the block ("BC")
  int cycleCode_ = 0, patternCode_ = 0;
  // Canned cycle state.
  bool cycleActive_ = false;
  double initialZ_ = kNaN, cycleZ_ = kNaN, cycleR_ = kNaN, cycleQ_ = kNaN;
  double cycleP_ = kNaN;
  bool cyclePDecimal_ = false;
  bool peckIJK_ = false;
  double peckI_ = kNaN, peckJ_ = kNaN, peckK_ = kNaN;
  bool shiftIJ_ = false;
  double shiftI_ = 0.0, shiftJ_ = 0.0;
  // Cutter compensation.
  int dRegister_ = -1;
  int compD_ = -1;
  bool compStarting_ = false, compCancelling_ = false;
  detail::CompSettings compSettings_;
  detail::CutterComp comp_;
};

// The 1-based line of the first line with anything but white space on it (1 for an empty text):
// where a dialect that cannot run any program refuses it.
int firstBlockLine(std::string_view text) {
  int line = 1;
  for (char c : text) {
    if (c == '\n') ++line;
    else if (!std::isspace(static_cast<unsigned char>(c))) return line;
  }
  return 1;
}

// One program text, parsed up front (a parse error anywhere in it is an error, as before).
struct ParsedProgram {
  std::string name;
  std::vector<std::pair<int, Block>> lines;    // (1-based line, block); blank lines are empty blocks
  std::map<long long, std::vector<std::size_t>> labels;  // N value -> indices into lines
};

Result<ParsedProgram> parseProgram(std::string_view text, std::string name, const InterpOptions& options,
                                   const Prepared& dialect, RefusalKind* kind) {
  ParsedProgram prog;
  prog.name = std::move(name);
  int line = 0;
  std::size_t start = 0;
  while (start <= text.size()) {
    std::size_t end = text.find('\n', start);
    if (end == std::string_view::npos) end = text.size();
    std::string_view raw = text.substr(start, end - start);
    if (!raw.empty() && raw.back() == '\r') raw.remove_suffix(1);
    ++line;
    bool skipped = false;
    auto block = parseLine(raw, line, options, dialect, &skipped, kind);
    if (!block.ok()) return detail::locatedError(prog.name, line, block.error().message.substr(block.error().message.find(": ") + 2));
    if (auto n = block.value().get('N'); n && isInteger(*n))
      prog.labels[std::llround(*n)].push_back(prog.lines.size());
    prog.lines.emplace_back(line, std::move(block).value());
    if (end == text.size()) break;
    start = end + 1;
  }
  return prog;
}

Result<InterpResult> run(std::string_view program, const InterpOptions& options, RefusalKind& kind) {
  InterpResult out;
  for (const auto& [addr, axis] : options.rotaryAxes)
    if (addr != "A" && addr != "B" && addr != "C") {
      kind = K::kNeedsMachineSetting;
      return Error{ErrorCode::kInvalidArgument, "InterpOptions::rotaryAxes: '" + addr + "' is not a rotary address (A, B or C)"};
    }
  for (const auto& [addr, rad] : options.rotaryStart)
    if (!options.rotaryAxes.count(addr) || !std::isfinite(rad)) {
      kind = K::kNeedsMachineSetting;
      return Error{ErrorCode::kInvalidArgument,
                   "InterpOptions::rotaryStart: '" + addr + "' is not a rotary axis of the machine or its value is not finite"};
    }
  // The dialect (RFC 0011): the caller's. None: the control's codes and settings are not known.
  if (!options.dialect) {
    kind = K::kNeedsMachineSetting;
    return detail::locatedError(options.mainProgramName, firstBlockLine(program),
                                "no controller profile: the control's codes and settings are not known (cannot verify)");
  }
  std::string rotaryAddresses;
  for (const auto& [addr, axis] : options.rotaryAxes) rotaryAddresses += addr;
  const Prepared dialect = prepare(*options.dialect, rotaryAddresses);
  if (!dialect.notReady.empty()) {
    kind = K::kCannotVerify;
    return detail::locatedError(options.mainProgramName, firstBlockLine(program), dialect.notReady);
  }
  Machine machine(options, dialect);

  auto mainProg = parseProgram(program, options.mainProgramName, options, dialect, &kind);
  if (!mainProg.ok()) return mainProg.error();
  std::map<int, ParsedProgram> externals;  // parsed on first call

  struct Frame {
    const ParsedProgram* caller;
    std::size_t returnIndex;   // index in caller to resume at
    int callLine;              // caller's line (for messages)
    const ParsedProgram* callee;
    std::size_t startIndex;    // where a repeat restarts
    int remaining;             // repeats still to run after the current pass
  };
  std::vector<Frame> stack;
  const ParsedProgram* cur = &mainProg.value();
  std::size_t idx = 0;
  long long executed = 0;
  int lastLine = 0;

  // Appends the call chain to an error raised inside a subprogram.
  auto withTrace = [&](Error e) {
    for (auto it = stack.rbegin(); it != stack.rend(); ++it)
      e.message += std::string(" [called from ") + (it->caller->name.empty() ? "" : it->caller->name + " ") +
                   "line " + std::to_string(it->callLine) + "]";
    return e;
  };
  auto fail = [&](RefusalKind k, Error e) {
    kind = k;
    return withTrace(std::move(e));
  };

  while (!out.reachedEnd) {
    if (idx >= cur->lines.size()) {
      if (stack.empty()) break;  // end of the main program text
      int lastBlockLine = 0;
      for (const auto& [l, blk] : cur->lines)
        if (!blk.empty()) lastBlockLine = l;
      return fail(K::kSubprogramFlow, detail::locatedError(cur->name, lastBlockLine, "subprogram ends without M99"));
    }
    const auto& [line, block] = cur->lines[idx];
    lastLine = line;
    ++idx;
    if (block.empty()) continue;
    if (++executed > options.maxBlocks)
      return fail(K::kRunawayProgram, detail::locatedError(cur->name, line, "more than " + std::to_string(options.maxBlocks) +
                                                                                " blocks executed (runaway repeat count?)"));
    Block b = block;
    if (cur != &mainProg.value()) b.words.erase('O');  // a subprogram's O header is not the job's number
    Flow flow;
    if (auto st = machine.execute(b, cur->name, line, out, flow); !st.ok()) return fail(machine.failKind(), st.error());
    if (out.reachedEnd) break;
    switch (flow.kind) {
      case Flow::Kind::kNone: break;
      case Flow::Kind::kCallLocal:
      case Flow::Kind::kCallExternal: {
        if (static_cast<int>(stack.size()) >= flow.maxNesting)
          return fail(K::kSubprogramFlow, detail::locatedError(cur->name, line, "subprogram nesting deeper than " +
                                                                                    std::to_string(flow.maxNesting) + " levels"));
        const ParsedProgram* callee = cur;
        std::size_t startIndex = 0;
        if (flow.kind == Flow::Kind::kCallLocal) {
          auto it = cur->labels.find(flow.target);
          if (it == cur->labels.end())
            return fail(K::kSubprogramNotFound,
                        detail::locatedError(cur->name, line, "M97: no block N" + std::to_string(flow.target) + " in this program"));
          if (it->second.size() > 1)
            return fail(K::kSubprogramFlow, detail::locatedError(cur->name, line, "M97: label N" + std::to_string(flow.target) +
                                                                                      " appears more than once (cannot verify)"));
          startIndex = it->second.front();
        } else {
          auto pit = externals.find(flow.target);
          if (pit == externals.end()) {
            auto text = options.subprograms.find(flow.target);
            if (text == options.subprograms.end())
              return fail(K::kSubprogramNotFound, detail::locatedError(cur->name, line, "M98: program O" + std::to_string(flow.target) +
                                                                                            " was not supplied with the job"));
            RefusalKind parseKind = K::kNone;
            auto parsed = parseProgram(text->second, "O" + std::to_string(flow.target), options, dialect, &parseKind);
            if (!parsed.ok()) return fail(parseKind, parsed.error());
            // The O header, if present, must name the program it was supplied as.
            for (const auto& [l, blk] : parsed.value().lines) {
              if (blk.empty()) continue;
              if (auto o = blk.get('O'); o && std::llround(*o) != flow.target)
                return fail(K::kSubprogramFlow, detail::locatedError(parsed.value().name, l, "program header O" +
                                                    std::to_string(std::llround(*o)) + " does not match the M98 P number"));
              break;
            }
            pit = externals.emplace(flow.target, std::move(parsed).value()).first;
          }
          callee = &pit->second;
        }
        stack.push_back(Frame{cur, idx, line, callee, startIndex, flow.repeat - 1});
        cur = callee;
        idx = startIndex;
        break;
      }
      case Flow::Kind::kReturn: {
        if (stack.empty()) {
          kind = K::kSubprogramFlow;
          return detail::locatedError(cur->name, line,
                                      "M99 in the main program (the control would loop back to the start; cannot verify)");
        }
        Frame& f = stack.back();
        if (f.remaining > 0) {
          --f.remaining;
          idx = f.startIndex;
        } else {
          cur = f.caller;
          idx = f.returnIndex;
          stack.pop_back();
        }
        break;
      }
    }
  }
  if (out.reachedEnd || stack.empty()) {
    if (auto st = machine.finish(lastLine); !st.ok()) {
      kind = machine.failKind();
      return st.error();
    }
  }
  if (!out.reachedEnd) out.warnings.push_back("program has no M30/M2");
  return out;
}

}  // namespace

std::optional<bool> blockDeleteSwitch(const InterpOptions& options) {
  if (!options.dialect) return std::nullopt;
  auto it = options.dialect->lexical.find("block_delete_switch");
  if (it == options.dialect->lexical.end() || it->second.value.kind != PK::kBool) return std::nullopt;
  return it->second.value.boolean;
}

Result<InterpResult> interpret(std::string_view program, const InterpOptions& options, InterpFailure* failure) {
  RefusalKind kind = RefusalKind::kNone;
  auto r = run(program, options, kind);
  if (failure) {
    *failure = InterpFailure{};
    if (!r.ok()) {
      failure->kind = kind == RefusalKind::kNone ? RefusalKind::kCannotVerify : kind;
      failure->message = r.error().message;
    }
  }
  return r;
}

Result<InterpResult> interpret(std::string_view program, const InterpOptions& options) {
  return interpret(program, options, nullptr);
}

}  // namespace cam::sim
