// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/interp/gcode_interpreter.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>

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

Error lineError(int line, const std::string& msg) {
  return makeError(ErrorCode::kParse, "line " + std::to_string(line) + ": " + msg);
}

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
  static const std::string kLetters = "GMNOTSFHDXYZIJKRQP";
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

class Machine {
 public:
  explicit Machine(const InterpOptions& o) : opt_(o) {}

  Status execute(const Block& b, int line, InterpResult& out) {
    line_ = line;
    out_ = &out;
    if (auto o = b.get('O')) out.programNumber = std::to_string(static_cast<long long>(*o));

    // 1. Modal G codes.
    std::optional<int> motionG;
    bool home = false, dwell = false;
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
        case 200: scale_ = 25.4; break;
        case 210: scale_ = 1.0; break;
        case 280: home = true; break;
        case 400: break;                                    // cutter comp off
        case 410: case 420: return err("cutter compensation (G41/G42) is not supported");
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

    // 2. Feed, spindle, tool selection.
    if (auto f = b.get('F')) feed_ = *f * scale_;
    if (auto s = b.get('S')) rpm_ = *s;
    if (auto t = b.get('T')) selectedTool_ = static_cast<int>(*t);

    // 3. M codes.
    for (double m : b.m) {
      const int mi = static_cast<int>(std::lround(m));
      switch (mi) {
        case 0: case 1: break;
        case 2: case 30: out.reachedEnd = true; break;
        case 3: case 4: spindleOn_ = true; break;
        case 5: spindleOn_ = false; break;
        case 6: tool_ = selectedTool_; break;
        case 8: case 9: break;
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
    if (home) return doHome(b);
    if (!hasAxis) {
      if (motionG && (*motionG == 2 || *motionG == 3) && (b.get('I') || b.get('J') || b.get('K')))
        return err("arc without end point");
      return Status::Ok();
    }
    if (isCycle(motion_)) return doCycle(b);
    if (motion_ == 80) return err("axis words with G80 active and no motion mode");
    Vec3 target = targetOf(b);
    if (motion_ == 0) { emit(MotionKind::kRapid, pos_, target); pos_ = target; return Status::Ok(); }
    if (motion_ == 1) {
      if (feed_ <= 0.0) return err("G1 without feed rate");
      emit(MotionKind::kLinear, pos_, target, feed_);
      pos_ = target;
      return Status::Ok();
    }
    if (motion_ == 2 || motion_ == 3) return doArc(b, target, motion_ == 3);
    return err("no motion mode");
  }

 private:
  static bool isCycle(int g) { return g == 73 || g == 81 || g == 82 || g == 83 || g == 84 || g == 85; }
  static std::string fmt(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%g", v);
    return buf;
  }
  Error err(const std::string& msg) const { return lineError(line_, msg); }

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

  void emit(MotionKind k, Vec3 from, Vec3 to, double feed = 0.0, bool cycle = false) {
    Motion m;
    m.kind = k;
    m.from = from;
    m.to = to;
    m.feed = feed;
    m.line = line_;
    m.tool = tool_;
    m.spindleRpm = rpm_;
    m.spindleOn = spindleOn_;
    m.fromCycle = cycle;
    m.wcs = wcs_;
    out_->motions.push_back(m);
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
    emit(MotionKind::kArc, pos_, target, feed_);
    out_->motions.back().center = center;
    out_->motions.back().plane = plane_;
    out_->motions.back().ccw = ccw;
    (void)sw;
    (void)ew;
    pos_ = target;
    return Status::Ok();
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
          if (depth > cycleZ_ + 1e-12) rapid(at(cycleR_));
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
  Vec3 pos_{kNaN, kNaN, kNaN};
  Plane plane_ = Plane::kXY;
  double scale_ = 1.0;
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
};

}  // namespace

Result<InterpResult> interpret(std::string_view program, const InterpOptions& options) {
  InterpResult out;
  Machine machine(options);
  int line = 0;
  std::size_t start = 0;
  while (start <= program.size()) {
    std::size_t end = program.find('\n', start);
    if (end == std::string_view::npos) end = program.size();
    std::string_view raw = program.substr(start, end - start);
    if (!raw.empty() && raw.back() == '\r') raw.remove_suffix(1);
    ++line;
    bool skipped = false;
    auto block = parseLine(raw, line, options, &skipped);
    if (!block.ok()) return block.error();
    if (!block.value().empty() && !out.reachedEnd) {
      if (auto st = machine.execute(block.value(), line, out); !st.ok()) return st.error();
    }
    if (end == program.size()) break;
    start = end + 1;
  }
  if (!out.reachedEnd) out.warnings.push_back("program has no M30/M2");
  return out;
}

}  // namespace cam::sim
