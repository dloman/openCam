// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/interp/gcode_interpreter.h"

#include "engine/sim/interp/cutter_comp.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <utility>

namespace cam::sim {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
bool known(double v) { return !std::isnan(v); }

struct Block {
  std::vector<double> g;            // G codes (may be several)
  std::vector<double> m;
  std::map<char, double> words;     // all other letters, at most once each
  bool empty() const { return g.empty() && m.empty() && words.empty(); }
  std::optional<double> get(char c) const {
    auto it = words.find(c);
    if (it == words.end()) return std::nullopt;
    return it->second;
  }
};

Error lineError(int line, const std::string& msg) { return detail::locatedError("", line, msg); }

// Strip comments and parse words. Returns an empty Block for blank / comment-only lines.
Result<Block> parseLine(std::string_view raw, int line, const InterpOptions& opt, bool* skipped) {
  *skipped = false;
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
  static const std::string kLetters = "GMNOTSFHDLXYZIJKRQP";
  while (i < s.size()) {
    const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    if (std::isspace(static_cast<unsigned char>(ch))) { ++i; continue; }
    if (kLetters.find(ch) == std::string::npos)
      return lineError(line, std::string("unsupported word '") + s[i] + "'");
    ++i;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '+' || s[j] == '-')) ++j;
    while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) ++j;
    if (j == i) return lineError(line, std::string("letter '") + ch + "' without a number");
    std::string num(s.substr(i, j - i));
    if (!num.empty() && num[0] == '+') num.erase(0, 1);
    if (!num.empty() && num.back() == '.') num += '0';
    if (!num.empty() && (num[0] == '.' || (num[0] == '-' && num.size() > 1 && num[1] == '.')))
      num.insert(num[0] == '-' ? 1 : 0, "0");
    double v = 0.0;
    auto [p, ec] = std::from_chars(num.data(), num.data() + num.size(), v);
    if (ec != std::errc() || p != num.data() + num.size())
      return lineError(line, "bad number '" + num + "'");
    i = j;
    if (ch == 'G') b.g.push_back(v);
    else if (ch == 'M') b.m.push_back(v);
    else {
      if (b.words.count(ch)) return lineError(line, std::string("word '") + ch + "' given twice");
      b.words[ch] = v;
    }
  }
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
  explicit Machine(const InterpOptions& o) : opt_(o), scale_(o.controlInInch ? 25.4 : 1.0) {}

  Status execute(const Block& b, const std::string& program, int line, InterpResult& out, Flow& flow) {
    line_ = line;
    program_ = program;
    out_ = &out;
    flow = Flow{};
    if (auto o = b.get('O')) out.programNumber = std::to_string(static_cast<long long>(*o));
    const Plane planeBefore = plane_;
    const double scaleBefore = scale_;
    const std::string wcsBefore = wcs_;

    // 1. Modal G codes.
    std::optional<int> motionG;
    bool home = false, dwell = false, g40 = false;
    int compRequest = 0;  // +1 G41, -1 G42
    for (double g : b.g) {
      const int gi = static_cast<int>(std::lround(g * 10));  // G code x10 (G43.4 -> 434)
      switch (gi) {
        case 0: case 10: case 20: case 30: motionG = gi / 10; break;
        case 730: case 810: case 820: case 830: case 840: case 850: motionG = gi / 10; break;
        case 800: motionG = 80; break;
        case 40: dwell = true; break;
        case 170: plane_ = Plane::kXY; break;
        case 180: plane_ = Plane::kXZ; break;
        case 190: plane_ = Plane::kYZ; break;
        case 200:
          if (!opt_.controlInInch && !opt_.allowInchPrograms)
            return err("G20 (inch) on a control set up in mm: offsets and settings would be read in "
                       "different units (cannot verify)");
          scale_ = 25.4;
          break;
        case 210:
          if (opt_.controlInInch)
            return err("G21 (mm) on a control set up in inch (Setting 9): offsets and settings would be "
                       "read in different units (cannot verify)");
          scale_ = 1.0;
          break;
        case 280: home = true; break;
        case 400: g40 = true; break;                        // cutter comp off
        case 410: compRequest = 1; break;
        case 420: compRequest = -1; break;
        case 430: lengthComp_ = true; break;
        case 490: lengthComp_ = false; break;
        case 540: case 550: case 560: case 570: case 580: case 590:
          wcs_ = "G" + std::to_string(gi / 10); break;
        case 900: incremental_ = false; break;
        case 910: incremental_ = true; break;
        case 940: break;                                    // feed per minute
        case 980: returnToInitial_ = true; break;
        case 990: returnToInitial_ = false; break;
        default: return err("unsupported G code G" + fmt(g));
      }
    }

    if (g40 && compRequest) return err("G40 and G41/G42 in the same block");
    if (comp_.active()) {
      if (compRequest) return err("G41/G42 while cutter compensation is already active (cannot verify)");
      if (plane_ != planeBefore) return err("plane change while cutter compensation is active");
      if (scale_ != scaleBefore) return err("G20/G21 change while cutter compensation is active");
      if (wcs_ != wcsBefore) return err("work offset change while cutter compensation is active");
    }
    if (auto d = b.get('D')) {
      if (!isInteger(*d) || *d < 0) return err("D must be a non-negative integer");
      const int dv = static_cast<int>(std::lround(*d));
      if (comp_.active() && dv != compD_)
        return err("D changed while cutter compensation is active (cannot verify)");
      dRegister_ = dv;
    }
    if (b.get('L') && !hasM(b, 97) && !hasM(b, 98)) return err("L word without M97/M98 (cannot verify)");

    // 2. Feed, spindle, tool selection.
    if (auto f = b.get('F')) feed_ = *f * scale_;
    if (auto s = b.get('S')) rpm_ = *s;
    if (auto t = b.get('T')) selectedTool_ = static_cast<int>(*t);

    // 3. M codes.
    for (double m : b.m) {
      const int mi = static_cast<int>(std::lround(m));
      switch (mi) {
        case 0: case 1: break;
        case 2: case 30:
          if (comp_.active()) return err("program end with cutter compensation active (G40 missing)");
          out.reachedEnd = true;
          break;
        case 3: case 4: spindleOn_ = true; break;
        case 5: spindleOn_ = false; break;
        case 6:
          if (comp_.active()) return err("tool change with cutter compensation active");
          tool_ = selectedTool_;
          break;
        case 8: case 9: break;
        case 97: case 98: {
          if (flow.kind != Flow::Kind::kNone) return err("more than one M97/M98/M99 in a block");
          auto p = b.get('P');
          if (!p || !isInteger(*p) || *p <= 0) return err("M" + std::to_string(mi) + " needs P<positive integer>");
          const double l = b.get('L').value_or(1.0);
          if (!isInteger(l) || l < 1) return err("L must be a positive integer");
          if (dwell || (motionG && isCycle(*motionG)) || (isCycle(motion_) && (b.get('X') || b.get('Y') || b.get('Z'))))
            return err("P word used by both a call and a dwell/cycle in the same block");
          flow.kind = mi == 97 ? Flow::Kind::kCallLocal : Flow::Kind::kCallExternal;
          flow.target = static_cast<int>(std::lround(*p));
          flow.repeat = static_cast<int>(std::lround(l));
          break;
        }
        case 99:
          if (flow.kind != Flow::Kind::kNone) return err("more than one M97/M98/M99 in a block");
          if (b.get('P')) return err("M99 P (return to a label) is not supported (cannot verify)");
          flow.kind = Flow::Kind::kReturn;
          break;
        default: return err("unsupported M code M" + fmt(m));
      }
    }

    if (dwell) return Status::Ok();  // G4 P: no motion

    // 4. Motion.
    if (motionG) {
      if (*motionG == 80) { motion_ = 80; cycleActive_ = false; }
      else {
        if (isCycle(*motionG) && !isCycle(motion_)) cycleActive_ = false;  // new cycle starts fresh
        motion_ = *motionG;
      }
    }
    const bool hasAxis = b.get('X') || b.get('Y') || b.get('Z');
    const bool xyWords = b.get('X') || b.get('Y');
    if (home) {
      if (comp_.active() || compRequest) return err("G28 with cutter compensation active");
      return doHome(b);
    }
    if (compRequest) {
      if (!hasAxis || !xyWords || (motion_ != 0 && motion_ != 1))
        return err("G41/G42 must be on a G0/G1 block with an XY move (start-up; not on an arc)");
      if (auto st = armComp(compRequest); !st.ok()) return st;
    }
    if (g40 && comp_.active()) {
      if (!xyWords || (motion_ != 0 && motion_ != 1))
        return err("G40 must be on a G0/G1 block with an XY move (lead-out; not on an arc)");
      compCancelling_ = true;
    }
    if (!hasAxis) {
      if (motionG && (*motionG == 2 || *motionG == 3) && (b.get('I') || b.get('J') || b.get('K')))
        return err("arc without end point");
      return Status::Ok();
    }
    if (isCycle(motion_)) {
      if (comp_.active()) return err("canned cycle with cutter compensation active");
      return doCycle(b);
    }
    if (motion_ == 80) return err("axis words with G80 active and no motion mode");
    Vec3 target = targetOf(b);
    if (motion_ == 0) {
      const Vec3 from = pos_;
      pos_ = target;
      return emitMove(MotionKind::kRapid, from, target);
    }
    if (motion_ == 1) {
      if (feed_ <= 0.0) return err("G1 without feed rate");
      const Vec3 from = pos_;
      pos_ = target;
      return emitMove(MotionKind::kLinear, from, target, feed_);
    }
    if (motion_ == 2 || motion_ == 3) return doArc(b, target, motion_ == 3);
    return err("no motion mode");
  }

  // End of the whole run.
  Status finish(int line) {
    line_ = line;
    if (comp_.active()) return err("program ends with cutter compensation active (G40 missing)");
    return Status::Ok();
  }

 private:
  static bool isCycle(int g) { return g == 73 || g == 81 || g == 82 || g == 83 || g == 84 || g == 85; }
  static bool hasM(const Block& b, int code) {
    return std::any_of(b.m.begin(), b.m.end(), [&](double m) { return std::lround(m) == code; });
  }
  static std::string fmt(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%g", v);
    return buf;
  }
  Error err(const std::string& msg) const { return detail::locatedError(program_, line_, msg); }

  // Checks the machine-profile values and the D register, then arms comp for this block's move.
  Status armComp(int side) {
    if (plane_ != Plane::kXY) return err("cutter compensation in G18/G19 (cannot verify)");
    if (opt_.dOffsetMeasure == DOffsetMeasure::kUnset)
      return err("cutter compensation needs the D-register measure (Setting 40: radius or diameter) in the machine profile");
    if (opt_.compStartup == CompStartup::kUnset)
      return err("cutter compensation needs the start-up type (Setting 43) and Fanuc-style compensation "
                 "(Setting 58) in the machine profile");
    if (dRegister_ < 0) return err("G41/G42 without a D register");
    auto it = opt_.dOffsets.find(dRegister_);
    if (it == opt_.dOffsets.end()) return err("no value for D" + std::to_string(dRegister_) + " in the offset table");
    if (!(it->second >= 0.0)) return err("negative or invalid D" + std::to_string(dRegister_) + " value (cannot verify)");
    compSettings_.radius = opt_.dOffsetMeasure == DOffsetMeasure::kDiameter ? it->second / 2 : it->second;
    compSettings_.side = side;
    compSettings_.style = opt_.compStartup;
    compSettings_.maxNonPlaneBlocks = opt_.compMaxNonPlaneBlocks;
    compD_ = dRegister_;
    compStarting_ = true;
    return Status::Ok();
  }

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
    return m;
  }

  // Programmed G0/G1/G2/G3 motion: through cutter compensation when it is active.
  Status emitMove(MotionKind k, Vec3 from, Vec3 to, double feed = 0.0, Vec3 center = {}, bool ccw = false) {
    Motion m = makeMotion(k, from, to, feed, false);
    if (k == MotionKind::kArc) {
      m.center = center;
      m.plane = plane_;
      m.ccw = ccw;
    }
    if (compStarting_) {
      compStarting_ = false;
      return comp_.start(compSettings_, m);
    }
    if (compCancelling_) {
      compCancelling_ = false;
      return comp_.cancel(m, out_->motions);
    }
    if (comp_.active()) return comp_.add(m, out_->motions);
    out_->motions.push_back(m);
    return Status::Ok();
  }

  double len(double v) const { return v * scale_; }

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

  // Cycle and return motions (never compensated: comp is rejected around them).
  void emit(MotionKind k, Vec3 from, Vec3 to, double feed = 0.0, bool cycle = false) {
    out_->motions.push_back(makeMotion(k, from, to, feed, cycle));
  }

  Status doHome(const Block& b) {
    // G28 with G91 X0 Y0 Z0 style: intermediate point = current (incremental zero) or the given
    // absolute point; then to machine home, whose WCS position is unknown here.
    Vec3 via = targetOf(b);
    if (!(via == pos_)) emit(MotionKind::kRapid, pos_, via);
    Vec3 to = via;
    if (b.get('X')) to.x = kNaN;
    if (b.get('Y')) to.y = kNaN;
    if (b.get('Z')) to.z = kNaN;
    emit(MotionKind::kHome, via, to);
    pos_ = to;
    return Status::Ok();
  }

  Status doArc(const Block& b, Vec3 target, bool ccw) {
    // Map to the arc plane: (u, v) in-plane, w = helical axis.
    auto split = [&](Vec3 p, double& u, double& v, double& w) {
      switch (plane_) {
        case Plane::kXY: u = p.x; v = p.y; w = p.z; break;
        case Plane::kXZ: u = p.z; v = p.x; w = p.y; break;  // G18: Z-X plane
        case Plane::kYZ: u = p.y; v = p.z; w = p.x; break;
      }
    };
    double su = kNaN, sv = kNaN, sw = kNaN, eu = kNaN, ev = kNaN, ew = kNaN;
    split(pos_, su, sv, sw);
    split(target, eu, ev, ew);
    if (!known(su) || !known(sv) || !known(eu) || !known(ev)) return err("arc from an unknown position");
    if (feed_ <= 0.0) return err("arc without feed rate");
    double cu, cv;
    const char iu = plane_ == Plane::kXY ? 'I' : plane_ == Plane::kXZ ? 'K' : 'J';
    const char iv = plane_ == Plane::kXY ? 'J' : plane_ == Plane::kXZ ? 'I' : 'K';
    // The centre word along the plane normal has no meaning here (K in G17, J in G18, I in G19);
    // seeing one usually means the program was written for another plane. Controls differ
    // (alarm or ignore), so it is "cannot verify" rather than silently dropped.
    const char normal = plane_ == Plane::kXY ? 'K' : plane_ == Plane::kXZ ? 'J' : 'I';
    if (b.get(normal))
      return err(std::string(1, normal) + " is not a centre word for an arc in " +
                 (plane_ == Plane::kXY ? "G17" : plane_ == Plane::kXZ ? "G18" : "G19") +
                 " (wrong plane?) (cannot verify)");
    if (b.get('R') && (b.get(iu) || b.get(iv)))
      return err("arc with both R and I/J/K centre words (cannot verify)");
    if (auto r = b.get('R')) {
      const double rr = len(*r);
      const double dx = eu - su, dy = ev - sv, d = std::hypot(dx, dy);
      if (d < 1e-12) return err("R-format arc with identical start and end");
      if (d > 2 * std::fabs(rr) + opt_.arcRadiusTolerance) return err("R-format arc radius too small");
      const double h = std::sqrt(std::max(0.0, rr * rr - d * d / 4));
      // Center on the left of start->end for (ccw, R>0 short arc); flip for cw or R<0.
      double side = ccw ? 1.0 : -1.0;
      if (rr < 0) side = -side;
      cu = su + dx / 2 - side * h * dy / d;
      cv = sv + dy / 2 + side * h * dx / d;
    } else {
      if (!b.get(iu) && !b.get(iv)) return err("arc without center (I/J/K or R)");
      cu = su + len(b.get(iu).value_or(0.0));
      cv = sv + len(b.get(iv).value_or(0.0));
    }
    const double r0 = std::hypot(su - cu, sv - cv), r1 = std::hypot(eu - cu, ev - cv);
    if (std::fabs(r0 - r1) > opt_.arcRadiusTolerance)
      return err("arc radius mismatch: start " + fmt(r0) + " end " + fmt(r1));
    Vec3 center;
    switch (plane_) {
      case Plane::kXY: center = {cu, cv, sw}; break;
      case Plane::kXZ: center = {cv, sw, cu}; break;
      case Plane::kYZ: center = {sw, cu, cv}; break;
    }
    (void)sw;
    (void)ew;
    const Vec3 from = pos_;
    pos_ = target;
    return emitMove(MotionKind::kArc, from, target, feed_, center, ccw);
  }

  Status doCycle(const Block& b) {
    if (incremental_) return err("canned cycles in G91 are not supported");
    if (!cycleActive_) {
      if (!known(pos_.z)) return err("canned cycle with unknown Z (initial level)");
      initialZ_ = pos_.z;
      cycleActive_ = true;
    }
    if (auto z = b.get('Z')) cycleZ_ = len(*z);
    if (auto r = b.get('R')) cycleR_ = len(*r);
    if (auto q = b.get('Q')) cycleQ_ = len(*q);
    if (!known(cycleZ_) || !known(cycleR_)) return err("canned cycle needs Z and R");
    if ((motion_ == 83 || motion_ == 73) && !(cycleQ_ > 0.0)) return err("peck cycle needs Q > 0");
    if (feed_ <= 0.0) return err("canned cycle without feed rate");
    if (cycleR_ <= cycleZ_) return err("R plane must be above Z");

    Vec3 xy = pos_;
    if (auto x = b.get('X')) xy.x = len(*x);
    if (auto y = b.get('Y')) xy.y = len(*y);
    if (!known(xy.x) || !known(xy.y)) return err("canned cycle position unknown");
    const double clear = std::max(pos_.z, cycleR_);
    const double retractZ = returnToInitial_ ? initialZ_ : cycleR_;
    auto at = [&](double z) { return Vec3{xy.x, xy.y, z}; };

    Vec3 p = pos_;
    auto rapid = [&](Vec3 to) { if (!(to == p)) emit(MotionKind::kRapid, p, to, 0.0, true); p = to; };
    auto feed = [&](Vec3 to) { emit(MotionKind::kLinear, p, to, feed_, true); p = to; };

    rapid(at(clear));          // move over the hole at the current (or R, if lower) level
    rapid(at(cycleR_));
    switch (motion_) {
      case 81: case 82: feed(at(cycleZ_)); rapid(at(retractZ)); break;
      case 85: feed(at(cycleZ_)); feed(at(cycleR_)); rapid(at(retractZ)); break;
      case 84: feed(at(cycleZ_)); feed(at(cycleR_)); rapid(at(retractZ)); break;  // reverse spindle at bottom
      case 83: {
        double depth = cycleR_;
        bool first = true;
        while (depth > cycleZ_ + 1e-12) {
          const double next = std::max(depth - cycleQ_, cycleZ_);
          if (!first) rapid(at(depth + opt_.peckClearance));
          feed(at(next));
          depth = next;
          first = false;
          if (depth > cycleZ_ + 1e-12) rapid(at(cycleR_ + opt_.peckRetractAboveR));
        }
        rapid(at(retractZ));
        break;
      }
      case 73: {
        double depth = cycleR_;
        while (depth > cycleZ_ + 1e-12) {
          const double next = std::max(depth - cycleQ_, cycleZ_);
          feed(at(next));
          depth = next;
          if (depth > cycleZ_ + 1e-12) rapid(at(depth + opt_.chipBreakRetract));
        }
        rapid(at(retractZ));
        break;
      }
      default: return err("unsupported cycle");
    }
    pos_ = p;
    return Status::Ok();
  }

  const InterpOptions& opt_;
  InterpResult* out_ = nullptr;
  int line_ = 0;
  std::string program_;
  Vec3 pos_{kNaN, kNaN, kNaN};
  Plane plane_ = Plane::kXY;
  double scale_;  // 25.4 while the program is in inch
  bool incremental_ = false;
  int motion_ = 0;
  double feed_ = 0.0;
  double rpm_ = 0.0;
  bool spindleOn_ = false;
  int tool_ = 0, selectedTool_ = 0;
  bool lengthComp_ = false;
  bool returnToInitial_ = true;
  std::string wcs_ = "G54";
  bool cycleActive_ = false;
  double initialZ_ = kNaN, cycleZ_ = kNaN, cycleR_ = kNaN, cycleQ_ = kNaN;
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

Result<ParsedProgram> parseProgram(std::string_view text, std::string name, const InterpOptions& options) {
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
    auto block = parseLine(raw, line, options, &skipped);
    if (!block.ok()) return detail::locatedError(prog.name, line, block.error().message.substr(block.error().message.find(": ") + 2));
    if (auto n = block.value().get('N'); n && isInteger(*n))
      prog.labels[std::llround(*n)].push_back(prog.lines.size());
    prog.lines.emplace_back(line, std::move(block).value());
    if (end == text.size()) break;
    start = end + 1;
  }
  return prog;
}

}  // namespace

Result<InterpResult> interpret(std::string_view program, const InterpOptions& options) {
  InterpResult out;
  Machine machine(options);

  auto mainProg = parseProgram(program, options.mainProgramName, options);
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

  while (!out.reachedEnd) {
    if (idx >= cur->lines.size()) {
      if (stack.empty()) break;  // end of the main program text
      int lastBlockLine = 0;
      for (const auto& [l, blk] : cur->lines)
        if (!blk.empty()) lastBlockLine = l;
      return withTrace(detail::locatedError(cur->name, lastBlockLine, "subprogram ends without M99"));
    }
    const auto& [line, block] = cur->lines[idx];
    lastLine = line;
    ++idx;
    if (block.empty()) continue;
    if (++executed > options.maxBlocks)
      return withTrace(detail::locatedError(cur->name, line, "more than " + std::to_string(options.maxBlocks) +
                                                              " blocks executed (runaway repeat count?)"));
    Block b = block;
    if (cur != &mainProg.value()) b.words.erase('O');  // a subprogram's O header is not the job's number
    Flow flow;
    if (auto st = machine.execute(b, cur->name, line, out, flow); !st.ok()) return withTrace(st.error());
    if (out.reachedEnd) break;
    switch (flow.kind) {
      case Flow::Kind::kNone: break;
      case Flow::Kind::kCallLocal:
      case Flow::Kind::kCallExternal: {
        if (static_cast<int>(stack.size()) >= options.maxSubprogramNesting)
          return withTrace(detail::locatedError(cur->name, line, "subprogram nesting deeper than " +
                                                                     std::to_string(options.maxSubprogramNesting) + " levels"));
        const ParsedProgram* callee = cur;
        std::size_t startIndex = 0;
        if (flow.kind == Flow::Kind::kCallLocal) {
          auto it = cur->labels.find(flow.target);
          if (it == cur->labels.end())
            return withTrace(detail::locatedError(cur->name, line, "M97: no block N" + std::to_string(flow.target) + " in this program"));
          if (it->second.size() > 1)
            return withTrace(detail::locatedError(cur->name, line, "M97: label N" + std::to_string(flow.target) +
                                                                       " appears more than once (cannot verify)"));
          startIndex = it->second.front();
        } else {
          auto pit = externals.find(flow.target);
          if (pit == externals.end()) {
            auto text = options.subprograms.find(flow.target);
            if (text == options.subprograms.end())
              return withTrace(detail::locatedError(cur->name, line, "M98: program O" + std::to_string(flow.target) +
                                                                         " was not supplied with the job"));
            auto parsed = parseProgram(text->second, "O" + std::to_string(flow.target), options);
            if (!parsed.ok()) return withTrace(parsed.error());
            // The O header, if present, must name the program it was supplied as.
            for (const auto& [l, blk] : parsed.value().lines) {
              if (blk.empty()) continue;
              if (auto o = blk.get('O'); o && std::llround(*o) != flow.target)
                return withTrace(detail::locatedError(parsed.value().name, l, "program header O" +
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
        if (stack.empty())
          return detail::locatedError(cur->name, line,
                                      "M99 in the main program (the control would loop back to the start; cannot verify)");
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
    if (auto st = machine.finish(lastLine); !st.ok()) return st.error();
  }
  if (!out.reachedEnd) out.warnings.push_back("program has no M30/M2");
  return out;
}

}  // namespace cam::sim
