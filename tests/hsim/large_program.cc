// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Generator of large Fusion-360-style Haas programs (large_program.h). Written from
// docs/hsim/fusion-sbhx-post.md only. Geometry is in inch, in the setup work coordinates of
// tests/hsim/jobs/vise_fusion_large.job.json: plate X 0..4, Y 0..2.5, Z -0.75..0, pocket
// X 0.5..3.5, Y 0.5..2.0 down to Z -0.3 (one level of 0.1 in per adaptive level).
#include "tests/hsim/large_program.h"

#include <algorithm>
#include <optional>
#include <string>
#include <vector>

namespace cam::hsim {
namespace {

constexpr double kPi = 3.14159265358979323846;

// sin and cos from a fixed Taylor series (only + and *), so the generated text does not depend on
// the platform's libm. |a| <= pi after reduction; 22 terms are far below the 1e-4 in output step.
void sinCos(double a, double& s, double& c) {
  while (a > kPi) a -= 2 * kPi;
  while (a < -kPi) a += 2 * kPi;
  double term = a, sum = a;  // sin
  for (int k = 1; k < 12; ++k) {
    term *= -a * a / ((2 * k) * (2 * k + 1));
    sum += term;
  }
  s = sum;
  term = 1;
  sum = 1;  // cos
  for (int k = 1; k < 12; ++k) {
    term *= -a * a / ((2 * k - 1) * (2 * k));
    sum += term;
  }
  c = sum;
}

// A number as the post writes an inch coordinate: rounded to 4 decimals, trailing zeros removed,
// always a decimal point ("0.", "1.25", "-0.0625"). Integer arithmetic after the rounding.
std::string fmt(double v) {
  const double scaled = v * 10000.0;
  long long n = static_cast<long long>(scaled < 0 ? scaled - 0.5 : scaled + 0.5);
  std::string s;
  if (n < 0) {
    s = "-";
    n = -n;
  }
  const long long whole = n / 10000, frac = n % 10000;
  s += std::to_string(whole) + ".";
  if (frac) {
    std::string f = std::to_string(frac);
    f.insert(0, 4 - f.size(), '0');
    while (!f.empty() && f.back() == '0') f.pop_back();
    s += f;
  }
  return s;
}

// Rounded value as the control will read it (to compare modal words).
long long q(double v) { return static_cast<long long>(v * 10000.0 < 0 ? v * 10000.0 - 0.5 : v * 10000.0 + 0.5); }

class Writer {
 public:
  explicit Writer(bool seq) : seq_(seq) { out_.reserve(1 << 20); }

  // A raw line (comments, DPRNT, '%', blank).
  void raw(const std::string& s) { out_ += s + "\n"; }
  // A block with a sequence number.
  void block(const std::string& s) {
    if (seq_) {
      out_ += "N" + std::to_string(n_) + " ";
      n_ += 5;
    }
    out_ += s + "\n";
  }
  void deleted(const std::string& s) {  // "/ N.. <s>"
    out_ += "/ ";
    block(s);
  }
  void dprnt(const std::string& text) {
    block("G103 P1");
    raw("DPRNT[" + text + "]");
    block("G103 P0");
  }

  // Modal state the post tracks: motion G code, axes, feed.
  void setPosition(double x, double y, double z) {
    x_ = q(x);
    y_ = q(y);
    z_ = q(z);
  }
  void forgetMotion() { motion_ = -1; }
  void forgetFeed() { feed_ = -1; }

  // A G0 or G1 move writing only the words that change; nothing is written when no axis changes.
  void move(int g, std::optional<double> x, std::optional<double> y, std::optional<double> z,
            std::optional<double> feed = std::nullopt, const std::string& prefix = "") {
    std::string s = prefix;
    auto add = [&](const std::string& w) {
      if (!s.empty()) s += ' ';
      s += w;
    };
    if (g != motion_) {
      add("G" + std::to_string(g));
      motion_ = g;
    }
    bool any = false;
    if (x && q(*x) != x_) { add("X" + fmt(*x)); x_ = q(*x); any = true; }
    if (y && q(*y) != y_) { add("Y" + fmt(*y)); y_ = q(*y); any = true; }
    if (z && q(*z) != z_) { add("Z" + fmt(*z)); z_ = q(*z); any = true; }
    if (!any) return;
    if (g == 1 && feed && q(*feed) != feed_) {
      add("F" + fmt(*feed));
      feed_ = q(*feed);
    }
    block(s);
  }
  // Arc in XY (helical with z), centre offsets I J.
  void arc(int g, double x, double y, double z, double i, double j, std::optional<double> feed) {
    std::string s;
    if (g != motion_) s = "G" + std::to_string(g) + " ";
    motion_ = g;
    s += "X" + fmt(x) + " Y" + fmt(y);
    if (q(z) != z_) s += " Z" + fmt(z);
    s += " I" + fmt(i) + " J" + fmt(j);
    if (feed && q(*feed) != feed_) {
      s += " F" + fmt(*feed);
      feed_ = q(*feed);
    }
    x_ = q(x);
    y_ = q(y);
    z_ = q(z);
    block(s);
  }

  std::string take() { return std::move(out_); }

 private:
  bool seq_;
  long long n_ = 10;
  std::string out_;
  int motion_ = -1;
  long long x_ = 0, y_ = 0, z_ = 0, feed_ = -1;
};

struct ToolDef {
  int number;
  const char* comment;
};

constexpr ToolDef kT2{2, "0.5 FLAT END MILL"};
constexpr ToolDef kT7{7, "0.25 BALL END MILL"};
constexpr ToolDef kT3{3, "0.5 SPOT DRILL 90DEG"};
constexpr ToolDef kT4{4, "0.201 DRILL 118DEG"};

// Pocket and stock (inch, setup work coordinates).
constexpr double kPx0 = 0.5, kPx1 = 3.5, kPy0 = 0.5, kPy1 = 2.0;
constexpr double kClear = 0.6, kRetract = 0.2;
constexpr double kPositioningFeed = 300.0;  // the post's multi-axis rapid as G1

// Start of an operation: optional M1, tool change, spindle, offset, coolant, approach, G43, preload.
void startOperation(Writer& w, const ToolDef& t, int rpm, const char* name, bool first, int next,
                    double x, double y) {
  w.raw("");
  w.dprnt(std::string("OP - ") + name + " T" + std::to_string(t.number));
  w.raw(std::string("(") + name + ")");
  if (!first) w.block("M1");
  w.block("T" + std::to_string(t.number) + " M6");
  w.raw(std::string("(") + t.comment + ")");
  w.block("S" + std::to_string(rpm) + " M3");
  w.block("G54");
  w.block("M8");
  w.forgetMotion();
  w.forgetFeed();
  w.move(0, x, y, std::nullopt);
  w.block("G43 Z" + fmt(kClear) + " H" + std::to_string(t.number));
  w.setPosition(x, y, kClear);
  if (next > 0) w.block("T" + std::to_string(next));
}

void endOperation(Writer& w) {
  w.move(0, std::nullopt, std::nullopt, kClear);
  w.block("M9");
  w.block("M5");
  w.block("G53 G0 Z0.");
  w.forgetMotion();
}

// Adaptive-style clearing: per level a helical ramp at the pocket centre (G3 half turns), then
// trochoidal loops (a circle of short G1 moves whose centre advances along X) row by row.
void adaptive(Writer& w, const LargeProgramOptions& o) {
  const double toolR = 0.25, r = o.trochoidRadius;
  const double cx = (kPx0 + kPx1) / 2, cy = (kPy0 + kPy1) / 2;
  const double helixR = 0.1;
  startOperation(w, kT2, 6000, "ADAPTIVE", true, kT7.number, cx + helixR, cy);
  w.move(0, std::nullopt, std::nullopt, kRetract);
  const double feed = 80.0, rampFeed = 30.0;
  const int segs = std::max(4, o.trochoidSegments);
  const double xa = kPx0 + toolR + r, xb = kPx1 - toolR - r;
  const double ya = kPy0 + toolR + r, yb = kPy1 - toolR - r;
  const double rowStep = 1.5 * r;
  for (int level = 1; level <= std::clamp(o.adaptiveLevels, 1, 3); ++level) {
    const double z = -0.1 * level, ztop = z + 0.1;
    // Helix down from 0.02 above the level top, 0.02 in per half turn.
    w.move(1, std::nullopt, std::nullopt, ztop + 0.02, rampFeed);
    double zz = ztop + 0.02;
    int side = 1;
    while (zz > z + 1e-9) {
      zz = std::max(z, zz - 0.02);
      w.arc(3, cx - side * helixR, cy, zz, -side * helixR, 0.0, rampFeed);
      side = -side;
    }
    // Full turn at the bottom.
    w.arc(3, cx - side * helixR, cy, z, -side * helixR, 0.0, rampFeed);
    side = -side;
    w.arc(3, cx - side * helixR, cy, z, -side * helixR, 0.0, rampFeed);
    // Trochoidal rows (inside the pocket, at cutting feed).
    bool forward = true;
    for (double y = ya; y <= yb + 1e-9; y += rowStep) {
      const double x0 = forward ? xa : xb, dir = forward ? 1.0 : -1.0;
      w.move(1, x0 + r, y, std::nullopt, feed);
      const int loops = static_cast<int>((xb - xa) / o.trochoidAdvance + 1e-9);
      for (int l = 0; l < loops; ++l) {
        for (int k = 1; k <= segs; ++k) {
          const double t = static_cast<double>(k) / segs;
          double s, c;
          sinCos(2 * kPi * t, s, c);
          const double centre = x0 + dir * o.trochoidAdvance * (l + t);
          w.move(1, centre + r * c, y + r * s, std::nullopt, feed);
        }
      }
      forward = !forward;
    }
    // Link to the helix start of the next level as the post writes it: single-axis retract as
    // G0, the multi-axis move above the stock as G1 at the positioning feed, then the descent.
    w.move(0, std::nullopt, std::nullopt, kRetract);
    w.move(1, cx + helixR, cy, std::nullopt, kPositioningFeed);
  }
  endOperation(w);
}

// Dome over the pocket (tool tip height), only + and *: highest in the middle, -0.35 at the edges.
double dome(double x, double y) {
  const double u = (x - 2.0) / 1.5, v = (y - 1.25) / 0.75;
  const double b = (1 - u * u) * (1 - v * v);
  return -0.35 + 0.2 * (b < 0 ? 0 : b);
}

// 3D parallel finish: zig-zag rows along X with points every finishStep, rows every
// finishStepover, joined by a feed move along Y on the surface.
void parallelFinish(Writer& w, const LargeProgramOptions& o) {
  const double ballR = 0.125;
  const double xa = kPx0 + ballR, xb = kPx1 - ballR, ya = kPy0 + ballR, yb = kPy1 - ballR;
  startOperation(w, kT7, 10000, "PARALLEL", false, kT3.number, xa, ya);
  w.move(0, std::nullopt, std::nullopt, kRetract);
  w.move(1, std::nullopt, std::nullopt, dome(xa, ya), 30.0);
  const double feed = o.finishFeed;
  const int n = static_cast<int>((xb - xa) / o.finishStep + 0.5);
  const int rows = static_cast<int>((yb - ya) / o.finishStepover + 1e-9);
  bool forward = true;
  for (int row = 0; row <= rows; ++row) {
    const double y = ya + row * o.finishStepover;
    w.move(1, std::nullopt, y, dome(forward ? xa : xb, y), feed);
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      const double x = forward ? xa + (xb - xa) * t : xb - (xb - xa) * t;
      w.move(1, x, y, dome(x, y), feed);
    }
    forward = !forward;
  }
  w.move(0, std::nullopt, std::nullopt, kRetract);
  endOperation(w);
}

// Holes along the front and back border of the plate (outside the pocket).
std::vector<std::pair<double, double>> holePositions(int count) {
  std::vector<std::pair<double, double>> p;
  const int perRow = (count + 1) / 2;
  for (int row = 0; row < 2 && static_cast<int>(p.size()) < count; ++row) {
    const double y = row == 0 ? 0.25 : 2.25;
    for (int k = 0; k < perRow && static_cast<int>(p.size()) < count; ++k) {
      const double x = 0.25 + (perRow == 1 ? 0.0 : 3.5 * k / (perRow - 1));
      p.push_back(row == 0 ? std::pair{x, y} : std::pair{4.0 - x, y});
    }
  }
  return p;
}

// A canned cycle over the holes: `G98 G8x X Y <cycleWords>` at the first, then X/Y blocks, G80.
void drill(Writer& w, const LargeProgramOptions& o, const ToolDef& t, int rpm, const char* name, int next,
           const std::string& cycle, const std::string& cycleWords) {
  const auto holes = holePositions(std::max(1, o.holes));
  startOperation(w, t, rpm, name, false, next, holes[0].first, holes[0].second);
  w.block("G98 " + cycle + " X" + fmt(holes[0].first) + " Y" + fmt(holes[0].second) + " " + cycleWords);
  for (std::size_t k = 1; k < holes.size(); ++k) {
    std::string s;
    if (q(holes[k].first) != q(holes[k - 1].first)) s += "X" + fmt(holes[k].first);
    if (q(holes[k].second) != q(holes[k - 1].second)) s += std::string(s.empty() ? "" : " ") + "Y" + fmt(holes[k].second);
    if (!s.empty()) w.block(s);
  }
  w.block("G80");
  w.setPosition(holes.back().first, holes.back().second, kClear);
  w.forgetMotion();
  endOperation(w);
}

}  // namespace

LargeProgramOptions largeProgramPreset(std::string_view name) {
  LargeProgramOptions o;
  if (name == "1k") {
    o.trochoidAdvance = 0.1;
    o.trochoidSegments = 12;
    o.finishStep = 0.05;
    o.finishStepover = 0.25;
    o.holes = 6;
  } else if (name == "100k") {
    o.adaptiveLevels = 2;
    o.trochoidAdvance = 0.02;
    o.trochoidSegments = 24;
    o.finishStep = 0.002;
    o.finishStepover = 0.025;
    o.holes = 60;
  } else if (name == "300k") {
    o.adaptiveLevels = 3;
    o.trochoidAdvance = 0.015;
    o.trochoidSegments = 32;
    o.finishStep = 0.002;
    o.finishStepover = 0.008;
    o.holes = 120;
  }
  return o;
}

std::string fusionStyleLargeProgram(const LargeProgramOptions& o) {
  Writer w(o.sequenceNumbers);
  w.raw("%");
  w.dprnt("FILE - PLATE 1002 - LARGE");
  w.raw("O01002 (PLATE 1002 LARGE)");
  w.raw("(SPDX-License-Identifier: AGPL-3.0-or-later)");
  w.raw("(COPYRIGHT 2026 THE CAM CONTRIBUTORS)");
  w.raw("(GENERATED BY TESTS/HSIM/LARGE_PROGRAM.CC IN THE STYLE OF THE SHOP FUSION 360 HAAS POST)");
  w.raw("(NOT POST OUTPUT - NOT VERIFIED ON A MACHINE - DO NOT RUN)");
  w.dprnt("PROGRAM 1002 PLATE - BEGIN");
  w.raw("(RAPIDS ON MORE THAN ONE AXIS ARE WRITTEN AS G1 F300.)");
  for (const ToolDef* t : {&kT2, &kT7, &kT3, &kT4})
    w.raw("(T" + std::to_string(t->number) + " " + t->comment + ")");
  w.raw("");
  w.dprnt("TOOLS - CHECK - BEGIN");
  w.deleted("M0");
  for (const ToolDef* t : {&kT2, &kT7, &kT3, &kT4}) {
    w.raw(std::string("(T") + std::to_string(t->number) + " " + t->comment + ")");
    w.dprnt("TOOLS - CHECK - T" + std::to_string(t->number));
    w.deleted("T" + std::to_string(t->number) + " M6");
    w.deleted("M0");
  }
  w.dprnt("TOOLS - CHECK - END");
  w.raw("");
  w.block("G90 G94 G17");
  w.block("G20");
  w.block("G53 G0 Z0.");

  adaptive(w, o);
  parallelFinish(w, o);
  drill(w, o, kT3, 4000, "SPOT", kT4.number, "G81", "Z-0.1 R0.2 F12.");
  drill(w, o, kT4, 3000, "DRILL", kT2.number, "G83", "Z-0.6 R0.2 Q0.15 F9.");

  w.raw("");
  w.dprnt("PROGRAM 1002 PLATE - END");
  w.block("M5");
  w.block("M9");
  w.block("G53 G0 Z0.");
  w.block("X2.");
  w.block("G53 G0 Y0.");
  w.block("M30");
  w.raw("");
  w.raw("%");
  return w.take();
}

}  // namespace cam::hsim
