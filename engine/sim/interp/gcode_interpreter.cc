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
//   - G04 P: no fraction part = milliseconds, with a fraction = seconds [WB p.46] (still an option
//     here, InterpOptions::dwellPUnits, because the shop's software may differ).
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
#include "engine/sim/interp/gcode_interpreter.h"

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

std::optional<DprntStatement> findDprnt(std::string_view block) {
  std::string up(block);
  for (char& c : up) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  const std::size_t at = up.find("DPRNT");
  if (at == std::string::npos) return std::nullopt;
  DprntStatement d;
  d.start = at;
  std::size_t i = at + 5;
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

// True if `s` holds the G code G<code> as a word (G65, G065, G65.0; not G650 or G6.5).
bool hasGWord(const std::string& s, int code) {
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
    if (std::fabs(v - code) < 1e-9) return true;
  }
  return false;
}

// Why a block with a word the interpreter cannot read is refused, for the codes that bring such
// words (G47 engraving E/I/J, G65 arguments, macro variables). `bad` is the unreadable character.
Error unreadableWord(const std::string& s, char bad, int line, RefusalKind* kind) {
  *kind = K::kUnsupportedCode;
  if (hasGWord(s, 47)) return lineError(line, "G47 engraving is not modelled (cannot verify)");
  if (hasGWord(s, 65))
    return lineError(line, "G65 macro call (probing, tool measuring or a shop macro) is not modelled (cannot verify)");
  *kind = K::kUnsupportedWord;
  if (bad == '#' || bad == '[' || bad == ']')
    return lineError(line, "macro variables and expressions (#, [ ]) are not modelled: a #3006 stop message, "
                           "parametric feeds or a macro (cannot verify)");
  return lineError(line, std::string("unsupported word '") + bad + "'");
}

// Strip comments and parse words. Returns an empty Block for blank / comment-only lines.
Result<Block> parseLine(std::string_view raw, int line, const InterpOptions& opt, bool* skipped, RefusalKind* kind) {
  *skipped = false;
  *kind = K::kSyntax;
  std::string s;
  int paren = 0;
  for (char c : raw) {
    if (c == '(') { ++paren; continue; }
    if (c == ')') { if (paren == 0) return lineError(line, "unbalanced ')'"); --paren; continue; }
    if (paren) continue;
    if (c == ';') break;
    s += c;
  }
  if (paren) return lineError(line, "unterminated comment");
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  if (i < s.size() && s[i] == '%') return Block{};
  if (i < s.size() && s[i] == '/') {
    if (opt.blockDelete) { *skipped = true; return Block{}; }
    ++i;
  }
  Block b;
  // DPRNT[text]: serial output, no motion (findDprnt). Only an N word may come before it.
  if (auto dp = findDprnt(std::string_view(s).substr(i))) {
    if (!dp->plainText) {
      *kind = K::kCannotVerify;
      return lineError(line, "DPRNT with macro variables or an unusual form is not modelled (cannot verify)");
    }
    b.dprnt = dp->text;
    s.resize(i + dp->start);
  }
  // A/B/C are read only for the rotary axes the machine has (InterpOptions::rotaryAxes, V5 M1);
  // on a 3-axis machine they stay "unsupported word" as before.
  std::string kLetters = "GMNOTSFHDLXYZIJKRQP";
  for (const auto& [addr, axis] : opt.rotaryAxes) kLetters += addr;
  while (i < s.size()) {
    const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    if (std::isspace(static_cast<unsigned char>(ch))) { ++i; continue; }
    if (kLetters.find(ch) == std::string::npos) return unreadableWord(s, s[i], line, kind);
    ++i;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '+' || s[j] == '-')) ++j;
    while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) ++j;
    if (j == i) {
      if (j < s.size() && (s[j] == '#' || s[j] == '[')) return unreadableWord(s, s[j], line, kind);  // F#101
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
    // guessed; zero means zero either way. Integer words that are not lengths (G M N O T S H D L
    // P) are unaffected; F has its own warning below.
    if (!hasDecimal && v != 0.0 && std::string_view("XYZIJKRQ").find(ch) != std::string_view::npos) {
      *kind = K::kCannotVerify;
      return lineError(line, std::string(1, ch) + std::string(s.substr(i, j - i)) +
                                 ": number without a decimal point; a Haas reads it in the least increment "
                                 "(0.0001 in / 0.001 mm), not in whole units (write it with a decimal point; "
                                 "cannot verify)");
    }
    // The same Fanuc rule for a rotary word: without a decimal point it is read in the least
    // increment (0.001 deg), not in whole degrees. Refused rather than guessed.
    if (!hasDecimal && v != 0.0 && (ch == 'A' || ch == 'B' || ch == 'C')) {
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
    return lineError(line, "DPRNT in a block with other words (cannot verify)");
  }
  *kind = K::kNone;
  return b;
}

// Program flow requested by a block (executed after the block's motion).
struct Flow {
  enum class Kind { kNone, kCallLocal, kCallExternal, kReturn } kind = Kind::kNone;
  int target = 0;   // N label (M97) or program number (M98)
  int repeat = 1;   // L
};

bool isInteger(double v) { return std::fabs(v - std::round(v)) < 1e-9 && std::fabs(v) < 1e9; }

class Machine {
 public:
  explicit Machine(const InterpOptions& o) : opt_(o), scale_(o.controlInInch ? 25.4 : 1.0) {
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
  static bool isCycle(int g) {
    return g == 73 || g == 74 || g == 76 || g == 77 || g == 81 || g == 82 || g == 83 || g == 84 || g == 85 ||
           g == 86 || g == 89;
  }
  // Modal group of a G code given x10 (0: non-modal, or a code with no group conflict to check).
  // 1 motion (G00-G03, canned cycles, G80), 2 plane, 3 G90/G91, 6 units, 7 cutter comp,
  // 8 tool length, 10 canned-cycle return, 12 work offset (G54-G59, G110-G129, G154).
  static int modalGroup(int gi) {
    switch (gi) {
      case 0: case 10: case 20: case 30: case 730: case 740: case 760: case 770: case 810: case 820: case 830:
      case 840: case 850: case 860: case 870: case 880: case 890: case 800:
        return 1;
      case 170: case 180: case 190: return 2;
      case 900: case 910: return 3;
      case 200: case 210: return 6;
      case 400: case 410: case 420: return 7;
      case 430: case 440: case 490: return 8;
      case 980: case 990: return 10;
      case 540: case 550: case 560: case 570: case 580: case 590: case 1540: return 12;
      default: return gi >= 1100 && gi <= 1290 && gi % 10 == 0 ? 12 : 0;
    }
  }
  // Codes of the rotary-machine control modes RFC 0010 leaves to M2/M3, on a machine with rotary
  // axes: why they are refused and the machine-file option they would need. nullptr: not one of
  // them. (A 3-axis machine keeps the plain "unsupported G code" message.)
  static const char* fiveAxisCodeRefusal(int gi) {
    switch (gi) {
      case 2540: case 2550:
        return "dynamic work offset is not modelled yet; it needs machine file "
               "controller_profile.dynamic_work_offset (RFC 0010 M2; cannot verify)";
      case 930:
        return "inverse time feed is not modelled yet; it needs machine file controller_profile.inverse_time "
               "(RFC 0010 M2; cannot verify)";
      case 2340: case 434: case 435:
        return "tool centre point control is not modelled yet; it needs machine file controller_profile.tcpc "
               "(RFC 0010 M3; cannot verify)";
      case 682: case 531:
        return "tilted work plane is not modelled yet; it needs a tilted-plane machine file option "
               "(RFC 0010 M2; cannot verify)";
      default: return nullptr;
    }
  }
  bool hasRotaryWord(const Block& b) const { return !rotaryWordsOf(b).empty(); }
  std::string rotaryWordsOf(const Block& b) const {
    std::string r;
    for (const auto& [addr, deg] : rot_)
      if (b.get(addr[0])) r += addr;
    return r;
  }
  static bool cycleUsesQ(int g) { return g == 73 || g == 83 || g == 76 || g == 77; }
  static bool cycleUsesP(int g) { return g == 73 || g == 82 || g == 83 || g == 76 || g == 89; }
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
      note("DPRNT[" + *b.dprnt + "] accepted: serial output only, no motion");
      return Status::Ok();
    }
    const Plane planeBefore = plane_;
    const double scaleBefore = scale_;

    // 1. G codes. Modal ones take effect now (before the block's motion); group-00 codes are
    // flagged and run below.
    std::optional<int> motionG;
    bool home = false, dwell = false, g40 = false, g43 = false, g49 = false, g53 = false, g10 = false, g52 = false,
         g92 = false, g154 = false, g103 = false, g187 = false;
    int pocket = 0, pattern = 0, nonModal = 0;
    int compRequest = 0;  // +1 G41, -1 G42
    std::string wcsRequest;
    std::map<int, int> groupCode;  // modal group -> the code (x10) the block gave for it
    for (double g : b.g) {
      const int gi = static_cast<int>(std::lround(g * 10));  // G code x10 (G43.4 -> 434)
      if (std::fabs(g * 10 - gi) > 1e-6) return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g));
      // Two different codes of one modal group in a block (review finding 3): a Fanuc-style
      // control takes the last one or alarms, and which is not documented for the classic Haas;
      // refused instead of silently taking the last. Exception: "G80 G00" / "G80 G01" (cancel,
      // then the new motion mode; posts write it, and either reading gives the same result).
      if (const int grp = modalGroup(gi); grp != 0) {
        const auto [it, fresh] = groupCode.emplace(grp, gi);
        if (!fresh && it->second != gi) {
          const bool cancelThenMove = grp == 1 && it->second == 800 && (gi == 0 || gi == 10);
          if (!cancelThenMove)
            return err(K::kCannotVerify, "G" + fmt(it->second / 10.0) + " and G" + fmt(g) +
                                             " are in the same modal group in one block (cannot verify)");
          it->second = gi;
        }
      }
      switch (gi) {
        case 0: case 10: case 20: case 30: motionG = gi / 10; break;
        case 730: case 740: case 760: case 770: case 810: case 820: case 830: case 840: case 850: case 860:
        case 890:
          motionG = gi / 10;
          break;
        case 470:
          return err(K::kUnsupportedCode, "G47 engraving is not modelled (cannot verify)");
        case 650:
          return err(K::kUnsupportedCode, "G65 macro call (probing, tool measuring or a shop macro) is not modelled "
                                          "(cannot verify)");
        case 870: case 880:
          return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g) +
                                               " (bore and manual retract: the operator jogs the tool out; cannot verify)");
        case 800: motionG = 80; break;
        case 40: dwell = true; ++nonModal; break;
        case 100: g10 = true; ++nonModal; break;
        case 120: case 130: pocket = gi / 10; ++nonModal; break;
        case 170: plane_ = Plane::kXY; break;
        case 180: plane_ = Plane::kXZ; break;
        case 190: plane_ = Plane::kYZ; break;
        case 200:
          if (!opt_.controlInInch && !opt_.allowInchPrograms)
            return err(K::kUnitsMismatch, "G20 (inch) on a control set up in mm: offsets and settings would be read in "
                                          "different units (cannot verify)");
          scale_ = 25.4;
          break;
        case 210:
          if (opt_.controlInInch)
            return err(K::kUnitsMismatch, "G21 (mm) on a control set up in inch (Setting 9): offsets and settings would be "
                                          "read in different units (cannot verify)");
          scale_ = 1.0;
          break;
        case 280: home = true; ++nonModal; break;
        case 400: g40 = true; break;                        // cutter comp off
        case 410: compRequest = 1; break;
        case 420: compRequest = -1; break;
        case 430: g43 = true; break;
        case 440:
          return err(K::kUnsupportedCode, "unsupported G code G44 (negative tool length compensation; cannot verify)");
        case 490: g49 = true; break;
        case 500: case 510:
          return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g) + " (scaling is not modelled; cannot verify)");
        case 520: g52 = true; ++nonModal; break;
        case 530: g53 = true; ++nonModal; break;
        case 540: case 550: case 560: case 570: case 580: case 590:
          wcsRequest = "G" + std::to_string(gi / 10);
          break;
        case 600:
          return err(K::kUnsupportedCode, "unsupported G code G60 (unidirectional positioning, Setting 35, is not "
                                          "modelled; cannot verify)");
        case 680: case 690:
          return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g) + " (rotation is not modelled; cannot verify)");
        case 700: case 710: case 720: pattern = gi / 10; ++nonModal; break;
        case 900: incremental_ = false; break;
        case 910: incremental_ = true; break;
        case 920: g92 = true; ++nonModal; break;
        case 940: break;                                    // feed per minute
        case 980: returnToInitial_ = true; break;
        case 990: returnToInitial_ = false; break;
        case 1030: g103 = true; break;
        case 1540: g154 = true; break;
        case 1870: g187 = true; break;
        default:
          if (gi >= 1100 && gi <= 1290 && gi % 10 == 0) {  // G110-G129 = G154 P1-P20 [WB p.43]
            wcsRequest = "G154 P" + std::to_string(gi / 10 - 109);
            break;
          }
          if (!opt_.rotaryAxes.empty())
            if (const char* why = fiveAxisCodeRefusal(gi)) return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g) + " (" + why + ")");
          return err(K::kUnsupportedCode, "unsupported G code G" + fmt(g));
      }
    }
    if (g43 && g49) return err(K::kCannotVerify, "G43 and G49 in the same block (cannot verify)");
    if (nonModal > 1)
      return err(K::kCannotVerify, "more than one of G04/G10/G12/G13/G28/G52/G53/G70/G71/G72/G92 in a block (cannot verify)");
    if ((dwell || g10 || g52 || g92 || pocket) && motionG)
      return err(K::kCannotVerify, "a motion G code in the same block as G04/G10/G12/G13/G52/G92 (cannot verify)");
    if (pattern && motionG && !isCycle(*motionG))
      return err(K::kCannotVerify, "G" + std::to_string(pattern) + " with G" + std::to_string(*motionG) +
                                       " in the same block (a pattern needs a canned cycle; cannot verify)");
    if (g53 && motionG && *motionG != 0)
      return err(K::kCannotVerify, "G53 is modelled only as a rapid (G00) move (cannot verify)");

    // G154 P (work offsets 7-105, software 12.02 and later).
    if (g154) {
      if (!opt_.g154SelectsWorkOffset)
        return err(K::kNeedsMachineSetting, "G154: before Haas software 12.02 G154 is a five-axis tapping cycle, not a "
                                            "work offset; set g154SelectsWorkOffset once the software version is known "
                                            "(cannot verify)");
      auto p = w(b, 'P');
      if (!p || !isInteger(*p) || *p < 1 || *p > 99) return err(K::kControlAlarm, "G154 needs P1..P99");
      if (!wcsRequest.empty()) return err(K::kCannotVerify, "two work offset codes in one block (cannot verify)");
      wcsRequest = "G154 P" + std::to_string(std::lround(*p));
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

    if (auto d = b.get('D')) {
      if (!isInteger(*d) || *d < 0) return err(K::kControlAlarm, "D must be a non-negative integer");
      const int dv = static_cast<int>(std::lround(*d));
      if (comp_.active() && dv != compD_)
        return err(K::kCutterComp, "D changed while cutter compensation is active (cannot verify)");
      dRegister_ = dv;
    }

    // 2. Feed, spindle, tool selection.
    if (auto f = b.get('F')) {
      feed_ = *f * scale_;
      if (!b.decimal.count('F') && !warnedIntegerF_) {
        warnedIntegerF_ = true;
        out.warnings.push_back(detail::locatedError(program_, line_, "F" + fmt(*f) +
                                   " has no decimal point: read as F" + fmt(*f) +
                                   ". (Haas Setting 77 decides how the control reads it; confirm)").message);
      }
    }
    if (auto s = b.get('S')) rpm_ = *s;
    if (auto t = b.get('T')) {
      if (!isInteger(*t) || *t < 0) return err(K::kControlAlarm, "T must be a non-negative integer");
      selectedTool_ = static_cast<int>(std::lround(*t));
    }

    // 3. M code: validated now, its effect applied after the block's motion [WB p.19-20].
    if (b.m.size() > 1) return err(K::kControlAlarm, "more than one M code in a block (the control allows one)");
    int mcode = -1;
    if (!b.m.empty()) {
      const double m = b.m.front();
      if (!isInteger(m)) return err(K::kUnsupportedCode, "unsupported M code M" + fmt(m));
      mcode = static_cast<int>(std::lround(m));
      switch (mcode) {
        case 0: case 1: case 3: case 4: case 5: case 8: case 9: case 19: case 88: case 89: break;
        case 2: case 30:
          if (comp_.active()) return err(K::kCutterComp, "program end with cutter compensation active (G40 missing)");
          break;
        case 6:
          if (comp_.active()) return err(K::kCutterComp, "tool change with cutter compensation active");
          if (b.get('X') || b.get('Y') || b.get('Z') || hasRotaryWord(b) || motionG || nonModal)
            return err(K::kCannotVerify, "M06 in a block with motion (cannot verify the order)");
          blockToolChange_ = true;
          break;
        case 97: case 98: {
          auto p = w(b, 'P');
          if (!p || !isInteger(*p) || *p <= 0)
            return err(K::kControlAlarm, "M" + std::to_string(mcode) + " needs P<positive integer>");
          const double l = w(b, 'L').value_or(1.0);
          if (!isInteger(l) || l < 1) return err(K::kControlAlarm, "L must be a positive integer");
          const bool cycleBlock = (motionG && isCycle(*motionG)) ||
                                  (isCycle(motion_) && (b.get('X') || b.get('Y') || b.get('Z')));
          if (dwell || g10 || g154 || g103 || g187 || pattern || pocket || cycleBlock)
            return err(K::kCannotVerify, "P word used by both a call and a dwell/cycle in the same block");
          flow.kind = mcode == 97 ? Flow::Kind::kCallLocal : Flow::Kind::kCallExternal;
          flow.target = static_cast<int>(std::lround(*p));
          flow.repeat = static_cast<int>(std::lround(l));
          break;
        }
        case 99:
          if (b.get('P')) return err(K::kCannotVerify, "M99 P (return to a label) is not supported (cannot verify)");
          flow.kind = Flow::Kind::kReturn;
          break;
        default: return err(K::kUnsupportedCode, "unsupported M code M" + fmt(m));
      }
    }

    // 4. Look-ahead and smoothing: accepted, they do not change the programmed path.
    if (g103) {
      if (auto p = w(b, 'P'); p && (!isInteger(*p) || *p < 0 || *p > 15))
        return err(K::kControlAlarm, "G103 needs P0..P15");
      note("G103 (block look-ahead limit) accepted: it changes look-ahead only, not the programmed path");
    }
    if (g187) {
      auto p = w(b, 'P');
      if (!p || !isInteger(*p) || *p < 1 || *p > 3)
        return err(K::kCannotVerify, "G187 is modelled only with P1, P2 or P3 (cannot verify)");
      if (b.get('X') || b.get('Y') || b.get('Z') || hasRotaryWord(b) || motionG || nonModal)
        return err(K::kCannotVerify, "G187 in a block with motion (cannot verify)");
      note("G187 P" + fmt(*p) + " (smoothness) accepted: corner rounding (Setting 85) is not modelled");
    }

    // 5. Motion and the group-00 codes.
    if (auto st = motionPart(b, motionG, home, dwell, g40, g53, g10, g52, g92, pocket, pattern, compRequest); !st.ok())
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
    applyM(b, mcode, out);
    return Status::Ok();
  }

  Status motionPart(const Block& b, std::optional<int> motionG, bool home, bool dwell, bool g40, bool g53, bool g10,
                    bool g52, bool g92, int pocket, int pattern, int compRequest) {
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
      const int mode = motionG ? *motionG : motion_;
      if (mode == 2 || mode == 3)
        return err(K::kCannotVerify, words + " in a G" + std::to_string(mode) +
                                         " arc block (a rotary helix): not modelled (cannot verify)");
      if (isCycle(mode))
        return err(K::kCannotVerify, words + " in a canned cycle block (G" + std::to_string(mode) +
                                         "): not modelled (cannot verify)");
      if (mode != 0 && mode != 1)
        return err(K::kCannotVerify, words + " with no G0/G1 motion mode active (cannot verify)");
    }
    if (dwell) return doDwell(b);
    if (g10) return doG10(b);
    if (g52) return doG52(b);
    if (g92) return doG92(b);

    // Motion modal state. G00/G01 (and any other group-01 code) cancel a canned cycle [WB p.17].
    bool definingCycle = false;
    if (motionG) {
      if (*motionG == 80) {
        motion_ = 80;
        clearCycle();
      } else {
        if (isCycle(*motionG)) {
          if (!isCycle(motion_)) clearCycle();  // a new cycle starts fresh
          definingCycle = true;
        } else {
          clearCycle();
        }
        motion_ = *motionG;
      }
    }
    const bool hasAxis = b.get('X') || b.get('Y') || b.get('Z');
    const bool xyWords = b.get('X') || b.get('Y');

    if (g53) return doG53(b);
    if (lengthUnknownAfterG53_ && (home || pocket || pattern || b.get('Z') || (isCycle(motion_) && (hasAxis || definingCycle))))
      return err(K::kCannotVerify, "Z move after a G53 Z made with G43 active: whether the tool length offset applies "
                                   "again is not documented; program G43 H or G49 again first (cannot verify)");
    if (home) {
      if (comp_.active() || compRequest) return err(K::kCutterComp, "G28 with cutter compensation active");
      return doHome(b);
    }
    // G28 with G43 active and g28LengthOffset unset: whether the tool length offset still applies
    // is not known, so nothing that places Z may run until G43 or G49 sets it again.
    if (lengthUnknownAfterG28_ && (pocket || pattern || b.get('Z') || (isCycle(motion_) && (hasAxis || definingCycle))))
      return err(K::kNeedsMachineSetting, "Z move after G28 with G43 active: whether G28 cancels the tool length offset "
                                          "is not set (machine file g28_cancels_length_offset); program G43 H or G49 "
                                          "again first (cannot verify)");
    if (pocket) return doPocket(b, pocket);
    if (pattern) return doPattern(b, pattern, definingCycle);

    if (compRequest) {
      if (!hasAxis || !xyWords || (motion_ != 0 && motion_ != 1))
        return err(K::kCutterComp, "G41/G42 must be on a G0/G1 block with an XY move (start-up; not on an arc)");
      if (auto st = armComp(compRequest); !st.ok()) return st;
    }
    if (g40 && comp_.active()) {
      if (!xyWords || (motion_ != 0 && motion_ != 1))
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
      if (motionG && (*motionG == 2 || *motionG == 3) && (b.get('I') || b.get('J') || b.get('K')))
        return err(K::kArcGeometry, "arc without end point");
      return Status::Ok();
    }
    if (motion_ == 80) return err(K::kCannotVerify, "axis words with G80 active and no motion mode");
    Vec3 target = targetOf(b);
    if (motion_ == 0 || motion_ == 1) {
      std::map<std::string, double> rotTarget = rot_;
      if (!blockRotWords_.empty())
        if (auto st = rotaryTargets(b, rotTarget); !st.ok()) return st;
      if (motion_ == 1 && feed_ <= 0.0) return err(K::kControlAlarm, "G1 without feed rate");
      if (auto st = checkRotaryMove(pos_, target, rotTarget); !st.ok()) return st;
      const Vec3 from = pos_;
      pos_ = target;
      rot_ = rotTarget;
      if (motion_ == 0) return emitMove(MotionKind::kRapid, from, target);
      return emitMove(MotionKind::kLinear, from, target, feed_);
    }
    if (motion_ == 2 || motion_ == 3) return doArc(b, target, motion_ == 3);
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
  void allStop() {  // M00 / M01 / M06: spindle stopped, coolant off [WB p.19]
    spindleOn_ = false;
    spindleDir_ = 0;
    oriented_ = false;
    flood_ = false;
    // ASSUMPTION: "turns off coolant" includes through-spindle coolant.
    tsc_ = false;
  }

  void applyM(const Block& b, int mcode, InterpResult& out) {
    (void)b;
    InterpEvent e;
    switch (mcode) {
      case 0:
        allStop();
        e.kind = EventKind::kProgramStop;
        addEvent(e);
        break;
      case 1:
        e.kind = EventKind::kOptionalStop;
        e.switchKnown = opt_.optionalStop != OptionalStopSwitch::kUnset;
        e.stops = opt_.optionalStop != OptionalStopSwitch::kOff;
        // With the switch on, M01 acts as M00 [WB p.19]. With the switch unknown, take the worst
        // case for the checks that follow: spindle stopped until the program restarts it.
        if (e.stops) allStop();
        addEvent(e);
        break;
      case 2: case 30: out.reachedEnd = true; break;
      case 3: case 4: {
        const int dir = mcode == 3 ? 1 : -1;
        if (spindleOn_ && spindleDir_ == -dir) spindleReversed(dir, 0);  // M03 <-> M04 while running
        spindleOn_ = true;
        spindleDir_ = dir;
        oriented_ = false;
        break;
      }
      // ASSUMPTION: after M05 the spindle angle is not known (an M19 orientation is not kept).
      case 5: spindleOn_ = false; spindleDir_ = 0; oriented_ = false; break;
      case 6:
        tool_ = selectedTool_;
        allStop();  // M06 stops the spindle and the coolant [WB p.19]
        e.kind = EventKind::kToolChange;
        e.tool = tool_;
        addEvent(e);
        break;
      case 8: case 9: case 88: case 89:
        if (mcode == 8) flood_ = true;
        if (mcode == 9) flood_ = false;  // ASSUMPTION: M09 does not stop through-spindle coolant (M89 does)
        if (mcode == 88) tsc_ = true;
        if (mcode == 89) tsc_ = false;
        e.kind = EventKind::kCoolant;
        e.text = "M" + std::string(mcode < 10 ? "0" : "") + std::to_string(mcode);
        addEvent(e);
        break;
      case 19:
        spindleOn_ = false;  // oriented spindle: stopped
        spindleDir_ = 0;
        oriented_ = true;
        e.kind = EventKind::kSpindleOrient;
        addEvent(e);
        break;
      default: break;  // M97/M98/M99: program flow, handled by the caller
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
  Status armComp(int side) {
    if (plane_ != Plane::kXY) return err(K::kCutterComp, "cutter compensation in G18/G19 (cannot verify)");
    if (opt_.dOffsetMeasure == DOffsetMeasure::kUnset)
      return err(K::kNeedsMachineSetting,
                 "cutter compensation needs the D-register measure (Setting 40: radius or diameter) in the machine profile");
    if (opt_.compStartup == CompStartup::kUnset)
      return err(K::kNeedsMachineSetting, "cutter compensation needs the start-up type (Setting 43) and Fanuc-style "
                                          "compensation (Setting 58) in the machine profile");
    if (dRegister_ < 0) return err(K::kCutterComp, "G41/G42 without a D register");
    auto r = dRadius(dRegister_);
    if (!r.ok()) return r.error();
    compSettings_.radius = r.value();
    compSettings_.side = side;
    compSettings_.style = opt_.compStartup;
    compSettings_.maxNonPlaneBlocks = opt_.compMaxNonPlaneBlocks;
    compD_ = dRegister_;
    compStarting_ = true;
    return Status::Ok();
  }

  // Tool radius from a D register (Setting 40 decides radius or diameter).
  Result<double> dRadius(int d) const {
    if (dChanged_.count(d))
      return err(K::kCannotVerify, "D" + std::to_string(d) + " was changed by G10 in this program (cannot verify)");
    auto it = opt_.dOffsets.find(d);
    if (it == opt_.dOffsets.end())
      return err(K::kCutterComp, "no value for D" + std::to_string(d) + " in the offset table");
    if (!(it->second >= 0.0))
      return err(K::kCutterComp, "negative or invalid D" + std::to_string(d) + " value (cannot verify)");
    return opt_.dOffsetMeasure == DOffsetMeasure::kDiameter ? it->second / 2 : it->second;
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
    if (motion_ == 0) {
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
  void recordDwell(double p, bool decimal, int cycleCode = 0) {
    InterpEvent e;
    e.kind = EventKind::kDwell;
    e.cycleCode = cycleCode;
    e.dwellP = p;
    e.dwellPHasDecimal = decimal;
    switch (opt_.dwellPUnits) {
      case DwellPUnits::kUnset: break;
      case DwellPUnits::kSeconds: e.dwellSeconds = p; break;
      case DwellPUnits::kDecimalSecondsIntegerMilliseconds: e.dwellSeconds = decimal ? p : p / 1000.0; break;
    }
    addEvent(std::move(e));
  }

  Status doDwell(const Block& b) {
    if (b.get('X') || b.get('Y') || b.get('Z'))
      return err(K::kCannotVerify, "G04 with axis words (the dwell time is P; cannot verify)");
    auto p = w(b, 'P');
    if (!p) return err(K::kControlAlarm, "G04 needs P (dwell time)");
    if (*p < 0) return err(K::kControlAlarm, "G04 P must not be negative");
    recordDwell(*p, b.decimal.count('P') > 0);
    return Status::Ok();
  }

  // ------------------------------------------------------------------ G28 / G53
  Status doHome(const Block& b) {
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
    // Tool length state after G28 (InterpOptions::g28LengthOffset). The home motion itself keeps
    // the state it started with; the change applies to the motions after it.
    const bool hadLength = lengthComp_;
    if (hadLength && opt_.g28LengthOffset == G28LengthOffset::kUnset) lengthUnknownAfterG28_ = true;
    const bool cancels = hadLength && opt_.g28LengthOffset == G28LengthOffset::kCancels;
    Vec3 to = via;
    if (all || b.get('X')) to.x = homeProgram(0, false);
    if (all || b.get('Y')) to.y = homeProgram(1, false);
    if (all || b.get('Z')) to.z = homeProgram(2, hadLength && !cancels);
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
  // withLength: G43 stays active after the G28, so H is part of the mapping on Z.
  double homeProgram(int a, bool withLength) const {
    auto pick = [a](const Vec3& v) { return a == 0 ? v.x : a == 1 ? v.y : v.z; };
    if (a == 2 && withLength) {
      if (opt_.g28LengthOffset != G28LengthOffset::kKeeps) return kNaN;  // kUnset: not known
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

  Status doG53(const Block& b) {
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
    if (motion_ != 0) return err(K::kCannotVerify, "G53 is modelled only as a rapid (G00) move (cannot verify)");
    if (incremental_) return err(K::kCannotVerify, "G53 in G91 (cannot verify)");
    // The workbook says to cancel the tool length offset with G49 in the G53 block [WB p.48]; with
    // G43 still active the control's behaviour is not documented.
    if (lengthComp_ && b.get('Z')) {
      if (!opt_.g53IgnoresLengthOffset)
        return err(K::kNeedsMachineSetting, "G53 Z with tool length compensation active: whether G53 ignores the tool "
                                            "length offset is not set (machine file g53_ignores_length_offset; or "
                                            "program G53 G49 Z..) (cannot verify)");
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

  Status doG10(const Block& b) {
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
      if (li == 2 && (pi < 1 || pi > 6))
        return err(K::kCannotVerify, "G10 L2 is modelled for P1..P6 (G54..G59) only (cannot verify)");
      if (li == 20 && (pi < 1 || pi > 99)) return err(K::kControlAlarm, "G10 L20 needs P1..P99");
      if (!axes) return err(K::kControlAlarm, "G10 L" + std::to_string(li) + " without X, Y or Z");
      c.kind = OffsetChangeKind::kWorkOffset;
      c.target = li == 2 ? "G" + std::to_string(53 + pi) : "G154 P" + std::to_string(pi);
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

  Status coordinateStyleIsHaas(const char* code) const {
    if (opt_.coordinateSystem != CoordinateSystemStyle::kHaas)
      return err(K::kNeedsMachineSetting, std::string(code) + " depends on Setting 33 (coordinate system); only HAAS is "
                                                              "modelled and the machine profile does not say HAAS (cannot verify)");
    return Status::Ok();
  }

  Status doG52(const Block& b) {
    if (auto st = offsetsAllowed("G52"); !st.ok()) return st;
    if (auto st = coordinateStyleIsHaas("G52"); !st.ok()) return st;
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

  Status doG92(const Block& b) {
    if (auto st = offsetsAllowed("G92"); !st.ok()) return st;
    if (auto st = coordinateStyleIsHaas("G92"); !st.ok()) return st;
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
  Status doArc(const Block& b, Vec3 target, bool ccw) {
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
      if (d > 2 * std::fabs(rr) + opt_.arcRadiusTolerance) return err(K::kArcGeometry, "R-format arc radius too small");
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
    if (std::fabs(r0 - r1) > opt_.arcRadiusTolerance)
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
    const int g = motion_;
    const auto q = cycleUsesQ(g) ? w(b, 'Q') : std::nullopt;
    if (cycleUsesP(g)) {
      if (auto p = w(b, 'P')) {
        if (*p < 0) return err(K::kControlAlarm, "dwell P must not be negative");
        cycleP_ = *p;
        cyclePDecimal_ = b.decimal.count('P') > 0;
      }
    }
    if (g == 73 || g == 83) {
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
    if (g == 76 || g == 77) {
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
        if (!(cycleQ_ > 0.0)) return err(K::kControlAlarm, "G" + std::to_string(g) + " needs a shift: Q > 0 or I/J");
        if (opt_.boringShift == BoringShift::kUnset)
          return err(K::kNeedsMachineSetting, "G" + std::to_string(g) + " Q shifts in the Setting 27 direction, which the "
                                              "machine profile does not give (cannot verify)");
      } else if (shiftI_ == 0.0 && shiftJ_ == 0.0) {
        return err(K::kControlAlarm, "G" + std::to_string(g) + " shift I/J is zero");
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
    if (g == 77) {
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

  // Setting 28 ("Can cycle act w/o X/Y") is taken as ON: a cycle-defining block with no X and no
  // Y drills one hole at the current XY [WB p.71]. ON is the shop control's value, read from its
  // settings page photos (docs/hsim/shop-haas-settings.md); with it OFF that block would drill
  // nothing. Not an InterpOptions value: a control set OFF needs one before hsim can check it.
  Status doCycle(const Block& b) {
    cycleCode_ = motion_;
    patternCode_ = 0;
    auto count = loadCycleWords(b, true);
    if (!count.ok()) return count.error();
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
    const int g = motion_;
    // Tool below R at the start of a hole (review finding 2): the control either moves XY at the
    // current Z and then rapids up to R, or raises Z first; the order is not documented, and
    // `clear` below would draw one diagonal rapid that is neither. G77 is exempt: its R is the
    // bottom of the part and the tool rapids in at its current level.
    if (g != 77 && pos_.z < cycleR_ - kEps)
      return err(K::kCannotVerify, "canned cycle started with the tool at Z" + fmt(pos_.z / scale_) +
                                       ", below the R plane R" + fmt(cycleR_ / scale_) +
                                       ": the order of the XY move and the rise to R is not documented "
                                       "(cannot verify)");
    const double retractZ = returnToInitial_ ? initialZ_ : cycleR_;
    const double clear = g == 77 ? pos_.z : std::max(pos_.z, cycleR_);
    auto at = [&](double z) { return Vec3{hole.x, hole.y, z}; };

    Vec3 p = pos_;
    auto rapid = [&](Vec3 to) { if (!(to == p)) emit(MotionKind::kRapid, p, to, 0.0, true); p = to; };
    auto feed = [&](Vec3 to) { emit(MotionKind::kLinear, p, to, feed_, true); p = to; };
    auto dwellAtBottom = [&]() { if (known(cycleP_)) recordDwell(cycleP_, cyclePDecimal_, g); };
    const bool spindleWas = spindleOn_;
    const int dirWas = spindleDir_;
    const bool orientedWas = oriented_;
    // G76/G77 stop the spindle at its oriented position before the shift [WB p.93-94]; G86
    // just stops it (angle unknown).
    auto spindleStop = [&](bool orient) { spindleOn_ = false; spindleDir_ = 0; oriented_ = orient; };
    auto spindleRestore = [&]() { spindleOn_ = spindleWas; spindleDir_ = dirWas; oriented_ = orientedWas; };
    // Shift away from the wall (G76/G77): Setting 27 direction by Q, or I/J [WB p.93-94].
    Vec2 shift{shiftI_, shiftJ_};
    if (!shiftIJ_) {
      switch (opt_.boringShift) {
        case BoringShift::kXPlus: shift = {cycleQ_, 0}; break;
        case BoringShift::kXMinus: shift = {-cycleQ_, 0}; break;
        case BoringShift::kYPlus: shift = {0, cycleQ_}; break;
        case BoringShift::kYMinus: shift = {0, -cycleQ_}; break;
        case BoringShift::kUnset: break;  // refused in loadCycleWords
      }
    }
    auto shifted = [&](double z) { return Vec3{hole.x + shift.x, hole.y + shift.y, z}; };

    rapid(at(clear));  // move over the hole at the current (or R, if lower) level
    switch (g) {
      case 81:
        rapid(at(cycleR_)); feed(at(cycleZ_)); rapid(at(retractZ));
        break;
      case 82:
        rapid(at(cycleR_)); feed(at(cycleZ_)); dwellAtBottom(); rapid(at(retractZ));
        break;
      case 85:
        rapid(at(cycleR_)); feed(at(cycleZ_)); feed(at(cycleR_)); rapid(at(retractZ));
        break;
      case 89:
        rapid(at(cycleR_)); feed(at(cycleZ_)); dwellAtBottom(); feed(at(cycleR_)); rapid(at(retractZ));
        break;
      case 84: case 74: {
        // The tapping cycle starts the spindle itself [WB p.92]: forward in (M03 for G84, M04 for
        // G74), reversed out. ASSUMPTION: the spindle runs forward again after the cycle.
        // Each reversal while the spindle runs is reported as an event (cycle time, V8).
        const int fwd = g == 84 ? 1 : -1;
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
      case 86:
        // Bore in, spindle stop, rapid out; ASSUMPTION: the spindle restarts at the retract level.
        rapid(at(cycleR_)); feed(at(cycleZ_));
        spindleStop(false); rapid(at(retractZ)); spindleRestore();
        break;
      case 76:
        // Bore in, dwell, orient (spindle stopped), shift, rapid out, shift back, spindle on.
        // ASSUMPTION: the shift moves are rapids; the spindle restarts after the shift back.
        rapid(at(cycleR_)); feed(at(cycleZ_)); dwellAtBottom();
        spindleStop(true);
        rapid(shifted(cycleZ_)); rapid(shifted(retractZ)); rapid(at(retractZ));
        spindleRestore();
        break;
      case 77:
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
      case 83: case 73: {
        rapid(at(cycleR_));
        double depth = cycleR_;
        int n = 0;
        while (depth > cycleZ_ + kEps) {
          const double step = peckIJK_ ? std::max(peckI_ - n * peckJ_, peckK_) : cycleQ_;
          const double next = std::max(depth - step, cycleZ_);
          if (g == 83 && n > 0) rapid(at(depth + opt_.peckClearance));  // Setting 22 above the last peck
          feed(at(next));
          depth = next;
          ++n;
          if (depth > cycleZ_ + kEps)
            rapid(at(g == 83 ? cycleR_ + opt_.peckRetractAboveR : depth + opt_.chipBreakRetract));
          if (n > 100000) return err(K::kRunawayProgram, "peck cycle with more than 100000 pecks");
        }
        dwellAtBottom();
        rapid(at(retractZ));
        break;
      }
      default: return err(K::kUnsupportedCode, "unsupported cycle");
    }
    pos_ = p;
    return Status::Ok();
  }

  // ------------------------------------------------------------------ G70 / G71 / G72
  Status doPattern(const Block& b, int code, bool definingCycle) {
    const std::string name = "G" + std::to_string(code);
    if (!isCycle(motion_)) return err(K::kControlAlarm, name + " needs an active canned cycle");
    if (incremental_) return err(K::kCannotVerify, name + " in G91 (cannot verify)");
    // The workbook allows the pattern centre / start in the G70 block, but not whether the tool
    // moves there first.
    if (b.get('X') || b.get('Y'))
      return err(K::kCannotVerify, name + " with X/Y: whether the control moves to that point first is not "
                                          "documented (position in the block before; cannot verify)");
    cycleCode_ = motion_;
    patternCode_ = code;
    // The cycle words (Z, R, ...) may be in the pattern block, with or without the cycle code; a
    // cycle in the same block does not drill at the start position [WB p.96-98].
    auto loaded = loadCycleWords(b, false);
    if (!loaded.ok()) return loaded.error();
    (void)definingCycle;
    if (!known(pos_.x) || !known(pos_.y)) return err(K::kUnknownPosition, name + " from an unknown position");
    const auto i = w(b, 'I'), j = w(b, 'J'), l = w(b, 'L');
    const auto k = code == 71 ? w(b, 'K') : std::nullopt;
    if (!i || !j || !l) return err(K::kCannotVerify, name + " needs I, J and L (cannot verify)");
    if (code == 71 && !k) return err(K::kCannotVerify, "G71 needs K (angular spacing; cannot verify)");
    if (!isInteger(*l) || *l < 1) return err(K::kControlAlarm, name + " L must be a positive integer");
    const int count = static_cast<int>(std::lround(*l));
    if (count > 10000) return err(K::kCannotVerify, name + " with more than 10000 holes (cannot verify)");
    const Vec2 c{pos_.x, pos_.y};
    const double start = degToRad(*j);  // from 3 o'clock, CCW positive [WB p.95]
    std::vector<Vec2> holes;
    if (code == 70 || code == 71) {
      if (!(*i > 0.0))
        return err(K::kCannotVerify, name + " with I <= 0 (the radius; a negative I is not documented; cannot verify)");
      const double r = len(*i);
      const double step = code == 70 ? 2 * kPi / count : degToRad(*k);
      if (code == 71 && *k == 0.0) return err(K::kControlAlarm, "G71 K (angular spacing) is zero");
      for (int n = 0; n < count; ++n) {
        const double a = start + n * step;
        holes.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a)});
      }
    } else {
      if (opt_.boltLineFirstHole == BoltLineFirstHole::kUnset)
        return err(K::kNeedsMachineSetting, "G72: whether the first hole is at the start point is not documented; set "
                                            "boltLineFirstHole once the machinist confirms it (cannot verify)");
      if (*i == 0.0) return err(K::kControlAlarm, "G72 I (spacing) is zero");
      const double s = len(*i);
      const int first = opt_.boltLineFirstHole == BoltLineFirstHole::kAtStartPoint ? 0 : 1;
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
  Status doPocket(const Block& b, int code) {
    const std::string name = "G" + std::to_string(code);
    const bool ccw = code == 13;
    if (opt_.circularPocketPath == CircularPocketPath::kUnset)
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
      if (opt_.dOffsetMeasure == DOffsetMeasure::kUnset)
        return err(K::kNeedsMachineSetting, name + " needs the D-register measure (Setting 40: radius or diameter) in "
                                                   "the machine profile");
      auto r = dRadius(dv);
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
    cycleCode_ = code;
    patternCode_ = 0;
    // Path (CircularPocketPath::kAssumedSemicircleLeadIn), ASSUMPTION for the machinist to confirm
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
  Plane plane_ = Plane::kXY;
  double scale_;  // 25.4 while the program is in inch
  bool incremental_ = false;
  int motion_ = 0;
  double feed_ = 0.0;
  double rpm_ = 0.0;
  bool spindleOn_ = false;
  int spindleDir_ = 0;
  bool oriented_ = false;            // stopped at the oriented position (M19, G76/G77 stop)
  bool flood_ = false, tsc_ = false;
  int tool_ = 0, selectedTool_ = 0;
  bool lengthComp_ = false;
  int hRegister_ = -1;
  bool lengthUnknownAfterG28_ = false;  // G28 with G43 active and g28LengthOffset unset
  bool lengthUnknownAfterG53_ = false;  // G53 Z with G43 active (g53IgnoresLengthOffset)
  bool returnToInitial_ = true;
  std::string wcs_ = "G54";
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

// One program text, parsed up front (a parse error anywhere in it is an error, as before).
struct ParsedProgram {
  std::string name;
  std::vector<std::pair<int, Block>> lines;    // (1-based line, block); blank lines are empty blocks
  std::map<long long, std::vector<std::size_t>> labels;  // N value -> indices into lines
};

Result<ParsedProgram> parseProgram(std::string_view text, std::string name, const InterpOptions& options,
                                   RefusalKind* kind) {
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
    auto block = parseLine(raw, line, options, &skipped, kind);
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
  Machine machine(options);

  auto mainProg = parseProgram(program, options.mainProgramName, options, &kind);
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
        if (static_cast<int>(stack.size()) >= options.maxSubprogramNesting)
          return fail(K::kSubprogramFlow, detail::locatedError(cur->name, line, "subprogram nesting deeper than " +
                                                                                    std::to_string(options.maxSubprogramNesting) + " levels"));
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
            auto parsed = parseProgram(text->second, "O" + std::to_string(flow.target), options, &parseKind);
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
