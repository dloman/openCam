// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Arc fitting: exact circles and helices recovered, property tests on random smooth curves
// (both directions of the tolerance contract), bounds, determinism, and bad input.
// Random inputs come from a fixed-seed SplitMix64, so every run sees the same cases.
#include "engine/geometry/arcs/arc_fit.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "engine/testing/cam_test.h"

namespace cam::geometry {
namespace {

constexpr double kSlack = 1e-9;  // floating-point slack on top of the fit tolerance

class Rng {
 public:
  explicit Rng(std::uint64_t seed) : s_(seed) {}
  double uniform(double lo, double hi) {
    s_ += 0x9E3779B97F4A7C15ull;
    std::uint64_t z = s_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z ^= z >> 31;
    return lo + (hi - lo) * static_cast<double>(z >> 11) * 0x1.0p-53;
  }
  bool coin() { return uniform(0.0, 1.0) < 0.5; }

 private:
  std::uint64_t s_;
};

// Largest angular step whose chord sags `sag` from a circle of radius r.
double stepForSag(double r, double sag) { return 2.0 * std::acos(1.0 - sag / r); }

double segmentDistance(Vec2 p, Vec2 a, Vec2 b) {
  const Vec2 d = b - a;
  const double l2 = dot(d, d);
  const double t = l2 > 0.0 ? std::clamp(dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
  return distance(p, a + d * t);
}

// Angle of q from the arc's start, in its direction, in [0, 2π).
double arcAngle(const ArcSeg2& a, Vec2 q) {
  const Vec2 s = a.start - a.center, v = q - a.center;
  double t = std::atan2(cross(s, v), dot(s, v));
  if (!a.ccw) t = -t;
  return t < 0.0 ? t + kTwoPi : t;
}

double curveDistance(Vec2 p, const CurveSeg2& seg) {
  if (const auto* l = std::get_if<LineSeg2>(&seg)) return segmentDistance(p, l->start, l->end);
  const auto& a = std::get<ArcSeg2>(seg);
  if (arcAngle(a, p) <= std::fabs(sweep(a))) return std::fabs(distance(p, a.center) - radius(a));
  return std::min(distance(p, a.start), distance(p, a.end));
}

double polylineDistance(Vec2 p, const std::vector<Vec2>& pts) {
  double best = distance(p, pts[0]);
  for (std::size_t k = 1; k < pts.size(); ++k)
    best = std::min(best, segmentDistance(p, pts[k - 1], pts[k]));
  return best;
}

// Contiguity, endpoints copied from the input, and both directions of the tolerance.
void expectWithinTolerance(const std::vector<Vec2>& pts, const std::vector<CurveSeg2>& out,
                           const ArcFitOptions& o, int line) {
  auto fail = [&](const std::string& what) {
    ::cam::testing::reportFailure(__FILE__, line, what);
  };
  if (out.empty()) return fail("no output");
  if (!(startPoint(out.front()) == pts.front())) fail("does not start at the first point");
  if (!(endPoint(out.back()) == pts.back())) fail("does not end at the last point");
  for (std::size_t s = 1; s < out.size(); ++s)
    if (!(startPoint(out[s]) == endPoint(out[s - 1]))) fail("gap before segment " + std::to_string(s));
  for (const auto& seg : out) {
    if (const auto* a = std::get_if<ArcSeg2>(&seg)) {
      if (std::fabs(sweep(*a)) > o.maxSweep + 1e-12) fail("sweep over maxSweep");
      if (radius(*a) < o.minRadius || radius(*a) > o.maxRadius) fail("radius out of bounds");
      if (std::fabs(distance(a->end, a->center) - radius(*a)) > 1e-9) fail("arc ends off circle");
    }
  }
  double worstIn = 0.0;
  for (Vec2 p : pts) {
    double d = curveDistance(p, out[0]);
    for (const auto& seg : out) d = std::min(d, curveDistance(p, seg));
    worstIn = std::max(worstIn, d);
  }
  if (worstIn > o.tolerance + kSlack) fail("input point " + std::to_string(worstIn) + " from output");
  double worstOut = 0.0;
  for (const auto& seg : out)
    for (int k = 0; k <= 64; ++k)
      worstOut = std::max(worstOut, polylineDistance(pointAt(seg, k / 64.0), pts));
  if (worstOut > o.tolerance + kSlack) fail("output point " + std::to_string(worstOut) + " from input");
}

int countArcs(const std::vector<CurveSeg2>& out) {
  return static_cast<int>(std::count_if(out.begin(), out.end(), [](const CurveSeg2& s) {
    return std::holds_alternative<ArcSeg2>(s);
  }));
}

struct CircleSample {
  std::vector<Vec2> points;
  std::vector<double> angles;  // swept angle of each point from the first
  Vec2 center;
  double r = 0.0;
  bool ccw = true;
};

// Exact points on a circle with random spacing, each chord sagging at most maxSag.
CircleSample sampleCircle(Rng& rng, double maxSag, double totalSweep) {
  CircleSample c;
  c.center = {rng.uniform(-100, 100), rng.uniform(-100, 100)};
  c.r = rng.uniform(1.0, 50.0);
  c.ccw = rng.coin();
  const double a0 = rng.uniform(-kPi, kPi);
  const double maxStep = stepForSag(c.r, maxSag);
  for (double t = 0.0;; t += rng.uniform(0.1, 1.0) * maxStep) {
    const double tt = std::min(t, totalSweep);
    const double a = a0 + (c.ccw ? tt : -tt);
    c.points.push_back(c.center + Vec2{c.r * std::cos(a), c.r * std::sin(a)});
    c.angles.push_back(tt);
    if (tt == totalSweep) break;
  }
  return c;
}

CAM_TEST(ArcFit, ExactCirclesAtRandomSpacingBecomeArcs) {
  Rng rng(1);
  const ArcFitOptions o;  // tolerance 0.01, maxSweep π
  for (int round = 0; round < 40; ++round) {
    const CircleSample c = sampleCircle(rng, 0.9 * o.tolerance, rng.uniform(0.3, 6.0));
    auto r = fitArcs(c.points, o);
    CAM_ASSERT(r.ok());
    expectWithinTolerance(c.points, *r, o, __LINE__);
    // Greedy over exact points takes the farthest point within maxSweep each time. Each
    // piece is an arc on the sampled circle, or a line only where the chord itself is
    // within tolerance (lines win ties, e.g. a short tail).
    std::size_t i = 0, piece = 0;
    while (i + 1 < c.points.size()) {
      std::size_t j = i + 1;
      while (j + 1 < c.points.size() && c.angles[j + 1] - c.angles[i] <= o.maxSweep) ++j;
      CAM_ASSERT(piece < r->size());
      const CurveSeg2& seg = (*r)[piece];
      CAM_EXPECT(endPoint(seg) == c.points[j]);
      if (const auto* a = std::get_if<ArcSeg2>(&seg)) {
        CAM_EXPECT(nearlyEqual(a->center, c.center, 1e-6));
        CAM_EXPECT_NEAR(radius(*a), c.r, 1e-6);
        CAM_EXPECT(a->ccw == c.ccw);
      } else {
        CAM_EXPECT(c.r * (1.0 - std::cos(0.5 * (c.angles[j] - c.angles[i]))) <= o.tolerance);
      }
      i = j;
      ++piece;
    }
    CAM_EXPECT(piece == r->size());
    CAM_EXPECT(countArcs(*r) + 1 >= static_cast<int>(r->size()));
  }
}

CAM_TEST(ArcFit, MaxSweepSplitsArcs) {
  Rng rng(2);
  ArcFitOptions o;
  o.maxSweep = kPi / 3.0;
  const CircleSample c = sampleCircle(rng, 0.5 * o.tolerance, degToRad(300.0));
  auto r = fitArcs(c.points, o);
  CAM_ASSERT(r.ok());
  expectWithinTolerance(c.points, *r, o, __LINE__);
  CAM_EXPECT(countArcs(*r) == static_cast<int>(r->size()));
  CAM_EXPECT(r->size() >= 5);
}

// A smooth random path: tangent-continuous lines and arcs, sampled with random spacing and
// jittered by up to `noise` in x and y.
std::vector<Vec2> randomPath(Rng& rng, double tol, double noise) {
  std::vector<Vec2> pts;
  Vec2 p{rng.uniform(-50, 50), rng.uniform(-50, 50)};
  double heading = rng.uniform(-kPi, kPi);
  auto emit = [&](Vec2 q) {
    pts.push_back(q + Vec2{rng.uniform(-noise, noise), rng.uniform(-noise, noise)});
  };
  emit(p);
  for (int piece = 0; piece < 12; ++piece) {
    if (rng.uniform(0.0, 1.0) < 0.3) {
      const double len = rng.uniform(1.0, 30.0);
      const Vec2 dir{std::cos(heading), std::sin(heading)};
      for (double s = 0.0; s < len;) {
        s = std::min(len, s + rng.uniform(0.2, 3.0));
        emit(p + dir * s);
      }
      p = p + dir * len;
    } else {
      const double r = rng.uniform(0.5, 40.0);
      const double sw = rng.uniform(0.2, 4.0) * (rng.coin() ? 1.0 : -1.0);
      const Vec2 n{-std::sin(heading), std::cos(heading)};
      const Vec2 c = p + n * (sw > 0 ? r : -r);
      const double a0 = std::atan2(p.y - c.y, p.x - c.x);
      const double maxStep = stepForSag(r, 0.5 * tol);
      for (double t = 0.0; t < std::fabs(sw);) {
        t = std::min(std::fabs(sw), t + rng.uniform(0.05, 1.0) * maxStep);
        const double a = a0 + (sw > 0 ? t : -t);
        emit(c + Vec2{r * std::cos(a), r * std::sin(a)});
      }
      const double a = a0 + sw;
      p = c + Vec2{r * std::cos(a), r * std::sin(a)};
      heading += sw;
    }
  }
  return pts;
}

CAM_TEST(ArcFit, PropertyRandomSmoothPaths) {
  Rng rng(3);
  int arcs = 0, segments = 0;
  std::size_t points = 0;
  for (int round = 0; round < 60; ++round) {
    ArcFitOptions o;
    o.tolerance = rng.uniform(0.002, 0.05);
    o.maxSweep = rng.uniform(0.5, 6.0);
    const auto pts = randomPath(rng, o.tolerance, round % 2 ? 0.2 * o.tolerance : 0.0);
    auto r = fitArcs(pts, o);
    CAM_ASSERT(r.ok());
    expectWithinTolerance(pts, *r, o, __LINE__);
    arcs += countArcs(*r);
    segments += static_cast<int>(r->size());
    points += pts.size();
  }
  // Mostly arcs, and far fewer segments than points.
  CAM_EXPECT(arcs * 2 > segments);
  CAM_EXPECT(static_cast<std::size_t>(segments) * 10 < points);
}

CAM_TEST(ArcFit, PropertyRandomPoints) {
  // Rough input (a random walk): nothing smooth to find, but the contract still holds.
  Rng rng(4);
  for (int round = 0; round < 30; ++round) {
    ArcFitOptions o;
    o.tolerance = rng.uniform(0.01, 1.0);
    std::vector<Vec2> pts{{0.0, 0.0}};
    for (int k = 0; k < 200; ++k)
      pts.push_back(pts.back() + Vec2{rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0)});
    auto r = fitArcs(pts, o);
    CAM_ASSERT(r.ok());
    expectWithinTolerance(pts, *r, o, __LINE__);
  }
}

CAM_TEST(ArcFit, StraightAndCornersStayLines) {
  const ArcFitOptions o;
  Rng rng(5);
  std::vector<Vec2> line;
  for (double x = 0.0; x <= 100.0; x += rng.uniform(0.1, 2.0))
    line.push_back({x, 3.0 + rng.uniform(-0.004, 0.004)});
  auto r = fitArcs(line, o);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->size() == 1);
  CAM_EXPECT(std::holds_alternative<LineSeg2>((*r)[0]));

  // The corners of a square lie on a circle; the chord check keeps them lines.
  const std::vector<Vec2> square{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}};
  auto sq = fitArcs(square, o);
  CAM_ASSERT(sq.ok());
  CAM_EXPECT(sq->size() == 4);
  CAM_EXPECT(countArcs(*sq) == 0);

  // A coarsely sampled circle (chords sag 0.5 mm) is not an arc at 0.01 mm.
  std::vector<Vec2> coarse;
  const double step = stepForSag(10.0, 0.5);
  for (int k = 0; k * step < kPi; ++k) coarse.push_back({10 * std::cos(k * step), 10 * std::sin(k * step)});
  auto co = fitArcs(coarse, o);
  CAM_ASSERT(co.ok());
  CAM_EXPECT(countArcs(*co) == 0);
}

CAM_TEST(ArcFit, RadiusBounds) {
  // R 5000 over 100 mm sags 0.25 mm: one arc by default, lines when maxRadius is 1000.
  std::vector<Vec2> big;
  const double R = 5000.0, half = 0.01;
  for (int k = -100; k <= 100; ++k) {
    const double a = kPi / 2 + half * k / 100.0;
    big.push_back({R * std::cos(a), R * std::sin(a) - R});
  }
  ArcFitOptions o;
  auto r = fitArcs(big, o);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->size() == 1 && countArcs(*r) == 1);
  o.maxRadius = 1000.0;
  r = fitArcs(big, o);
  CAM_ASSERT(r.ok());
  expectWithinTolerance(big, *r, o, __LINE__);
  CAM_EXPECT(countArcs(*r) == 0);
  CAM_EXPECT(r->size() > 1);

  Rng rng(6);
  ArcFitOptions small;
  small.minRadius = 60.0;  // above every radius sampleCircle makes
  const CircleSample c = sampleCircle(rng, 0.005, kPi);
  auto s = fitArcs(c.points, small);
  CAM_ASSERT(s.ok());
  expectWithinTolerance(c.points, *s, small, __LINE__);
  CAM_EXPECT(countArcs(*s) == 0);
}

CAM_TEST(ArcFit, Deterministic) {
  Rng rng(7);
  const ArcFitOptions o;
  const auto pts = randomPath(rng, o.tolerance, 0.002);
  auto a = fitArcs(pts, o);
  auto b = fitArcs(pts, o);
  CAM_ASSERT(a.ok() && b.ok());
  CAM_ASSERT(a->size() == b->size());
  for (std::size_t k = 0; k < a->size(); ++k) {
    CAM_EXPECT((*a)[k].index() == (*b)[k].index());
    CAM_EXPECT(startPoint((*a)[k]) == startPoint((*b)[k]));
    CAM_EXPECT(endPoint((*a)[k]) == endPoint((*b)[k]));
    if (const auto* x = std::get_if<ArcSeg2>(&(*a)[k])) {
      const auto& y = std::get<ArcSeg2>((*b)[k]);
      CAM_EXPECT(x->center == y.center && x->ccw == y.ccw);
    }
  }
}

CAM_TEST(ArcFit, DegenerateAndInvalidInput) {
  const ArcFitOptions o;
  auto empty = fitArcs(std::vector<Vec2>{}, o);
  CAM_ASSERT(empty.ok());
  CAM_EXPECT(empty->empty());
  auto dup = fitArcs(std::vector<Vec2>{{1, 1}, {1, 1}, {1, 1 + 1e-12}}, o);
  CAM_ASSERT(dup.ok());
  CAM_EXPECT(dup->empty());
  auto two = fitArcs(std::vector<Vec2>{{0, 0}, {0, 0}, {3, 4}}, o);
  CAM_ASSERT(two.ok());
  CAM_ASSERT(two->size() == 1);
  CAM_EXPECT(endPoint((*two)[0]) == (Vec2{3, 4}));

  auto bad = [](const ArcFitOptions& opt, std::vector<Vec2> pts = {{0, 0}, {1, 0}}) {
    auto r = fitArcs(pts, opt);
    return !r.ok() && r.error().code == ErrorCode::kInvalidArgument;
  };
  ArcFitOptions t = o;
  t.tolerance = 0.0;
  CAM_EXPECT(bad(t));
  t = o;
  t.maxSweep = kTwoPi;
  CAM_EXPECT(bad(t));
  t.maxSweep = 0.0;
  CAM_EXPECT(bad(t));
  t = o;
  t.minRadius = 5.0;
  t.maxRadius = 5.0;
  CAM_EXPECT(bad(t));
  CAM_EXPECT(bad(o, {{0, 0}, {std::nan(""), 1}}));
}

// Upper bound on the distance from p to a helical move: the helix point at p's angle.
double helixDistance(Vec3 p, Vec3 from, const ArcMove& m) {
  const ArcSeg2 a{xy(from), xy(m.to), xy(m.center), m.ccw};
  const double total = std::fabs(sweep(a));
  const double t = arcAngle(a, xy(p));
  if (t > total) return std::min(distance(p, from), distance(p, m.to));
  const Vec2 q = pointAt(CurveSeg2{a}, t / total);
  return norm(Vec3{p.x - q.x, p.y - q.y, p.z - (from.z + (m.to.z - from.z) * t / total)});
}

double segment3Distance(Vec3 p, Vec3 a, Vec3 b) {
  const Vec3 d = b - a;
  const double l2 = dot(d, d);
  const double t = l2 > 0.0 ? std::clamp(dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
  return distance(p, a + d * t);
}

void expectMovesWithinTolerance(const std::vector<Vec3>& pts, const std::vector<Move>& moves,
                                double tol, int line) {
  double worst = 0.0;
  for (Vec3 p : pts) {
    double best = 1e300;
    Vec3 from = pts.front();
    for (const Move& mv : moves) {
      if (const auto* l = std::get_if<LinearMove>(&mv)) {
        best = std::min(best, segment3Distance(p, from, l->to));
        from = l->to;
      } else {
        const auto& m = std::get<ArcMove>(mv);
        best = std::min(best, helixDistance(p, from, m));
        from = m.to;
      }
    }
    worst = std::max(worst, best);
  }
  if (worst > tol + kSlack)
    ::cam::testing::reportFailure(__FILE__, line, "input point " + std::to_string(worst) + " from moves");
}

CAM_TEST(ArcFit, ExactHelixBecomesHelicalMoves) {
  Rng rng(8);
  for (bool ccw : {true, false}) {
    // R 5 around (10, -3), 2 mm per turn downward, 1.5 turns, random spacing.
    const double r = 5.0, pitch = -2.0, turns = 1.5;
    const Vec2 c{10.0, -3.0};
    std::vector<Vec3> pts;
    std::vector<double> angles;
    const double total = turns * kTwoPi, maxStep = stepForSag(r, 0.008);
    for (double t = 0.0;; t += rng.uniform(0.1, 1.0) * maxStep) {
      const double tt = std::min(t, total);
      const double a = ccw ? tt : -tt;
      pts.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a), 4.0 + pitch * tt / kTwoPi});
      angles.push_back(tt);
      if (tt == total) break;
    }
    const ArcFitOptions o;
    auto m = fitMoves(pts, o, 600.0, MoveType::kRamp);
    CAM_ASSERT(m.ok());
    expectMovesWithinTolerance(pts, *m, o.tolerance, __LINE__);
    std::size_t i = 0;
    for (const Move& mv : *m) {
      std::size_t j = i + 1;
      while (j + 1 < pts.size() && angles[j + 1] - angles[i] <= o.maxSweep) ++j;
      const auto* arc = std::get_if<ArcMove>(&mv);
      if (!arc) {  // a line only where the chord is within tolerance of the helix
        CAM_EXPECT(std::get<LinearMove>(mv).to == pts[j]);
        CAM_EXPECT(r * (1.0 - std::cos(0.5 * (angles[j] - angles[i]))) <= o.tolerance);
        i = j;
        continue;
      }
      CAM_EXPECT(arc->to == pts[j]);
      CAM_EXPECT(nearlyEqual(xy(arc->center), c, 1e-6));
      CAM_EXPECT(arc->center.z == pts[i].z);
      CAM_EXPECT(arc->ccw == ccw);
      CAM_EXPECT(arc->plane == Plane::kXY && arc->turns == 0);
      CAM_EXPECT(arc->feed == 600.0 && arc->type == MoveType::kRamp);
      i = j;
    }
    CAM_EXPECT(i == pts.size() - 1);
  }
}

CAM_TEST(ArcFit, NonLinearZOnACircleStaysWithinTolerance) {
  // Points on a circle whose Z waves: an arc's Z must be linear, so the fit splits it.
  std::vector<Vec3> pts;
  for (int k = 0; k <= 720; ++k) {
    const double a = degToRad(k * 0.5);
    pts.push_back({20 * std::cos(a), 20 * std::sin(a), 0.5 * std::sin(3 * a)});
  }
  ArcFitOptions o;
  o.tolerance = 0.005;
  auto m = fitMoves(pts, o);
  CAM_ASSERT(m.ok());
  expectMovesWithinTolerance(pts, *m, o.tolerance, __LINE__);
  CAM_EXPECT(m->size() > 4);
  CAM_EXPECT(std::get_if<LinearMove>(&m->back()) || std::get_if<ArcMove>(&m->back()));
  const Vec3 last = std::visit([](const auto& mv) { return mv.to; }, m->back());
  CAM_EXPECT(last == pts.back());
}

CAM_TEST(Simplify, DouglasPeucker) {
  const std::vector<Vec2> zigzag{{0, 0}, {1, 0.004}, {2, -0.004}, {3, 0.003}, {4, 0}};
  const auto flat = simplifyPolyline(zigzag, 0.01);
  CAM_ASSERT(flat.size() == 2);
  CAM_EXPECT(flat[0] == zigzag[0] && flat[1] == zigzag[4]);

  const std::vector<Vec2> corner{{0, 0}, {1, 0}, {2, 0}, {2, 1}, {2, 2}};
  const auto c = simplifyPolyline(corner, 0.01);
  CAM_ASSERT(c.size() == 3);
  CAM_EXPECT(c[1] == (Vec2{2, 0}));

  Rng rng(9);
  std::vector<Vec3> walk{{0, 0, 0}};
  for (int k = 0; k < 500; ++k)
    walk.push_back(walk.back() + Vec3{rng.uniform(0, 1), rng.uniform(-0.2, 0.2), rng.uniform(-0.1, 0.1)});
  const double tol = 0.3;
  const auto kept = simplifyPolyline(walk, tol);
  CAM_EXPECT(kept.size() < walk.size() / 2);
  CAM_EXPECT(kept.front() == walk.front() && kept.back() == walk.back());
  for (Vec3 p : walk) {
    double best = 1e300;
    for (std::size_t k = 1; k < kept.size(); ++k)
      best = std::min(best, segment3Distance(p, kept[k - 1], kept[k]));
    CAM_EXPECT(best <= tol + kSlack);
  }
  CAM_EXPECT(simplifyPolyline(std::vector<Vec2>{}, 0.1).empty());
}

}  // namespace
}  // namespace cam::geometry
