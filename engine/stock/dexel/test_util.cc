// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/stock/dexel/test_util.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "engine/types/units.h"

namespace cam::stock::dexel::testutil {

ToolAssembly flat(double diameter, double flute) {
  ToolAssembly t;
  t.cutter.shape = CutterShape::kFlat;
  t.cutter.diameter = diameter;
  t.cutter.fluteLength = flute;
  return t;
}

ToolAssembly ball(double diameter, double flute) {
  ToolAssembly t = flat(diameter, flute);
  t.cutter.shape = CutterShape::kBall;
  return t;
}

ToolAssembly bull(double diameter, double corner, double flute) {
  ToolAssembly t = flat(diameter, flute);
  t.cutter.shape = CutterShape::kBull;
  t.cutter.cornerRadius = corner;
  return t;
}

ToolAssembly chamfer(double diameter, double tipDiameter, double tipAngleDeg, double flute) {
  ToolAssembly t = flat(diameter, flute);
  t.cutter.shape = CutterShape::kChamfer;
  t.cutter.tipDiameter = tipDiameter;
  t.cutter.tipAngle = degToRad(tipAngleDeg);
  return t;
}

ToolAssembly withHolder(ToolAssembly t, double stickOut, double holderRadius, double holderLength) {
  t.stickOut = stickOut;
  t.holder.profile = {{holderRadius, 0.0}, {holderRadius, holderLength}};
  return t;
}

Toolpath line(Vec3 a, Vec3 b, MoveType type) {
  Toolpath tp;
  tp.start = a;
  tp.moves.push_back(LinearMove{b, type == MoveType::kRapid ? 0.0 : 1000.0, type});
  return tp;
}

double top(const DexelStock& s, SnapshotId id, Vec2 p) {
  auto r = s.topAt(id, p);
  return r.ok() ? r.value() : std::nan("");
}

std::uint64_t Rng::next() {
  std::uint64_t z = (state += 0x9e3779b97f4a7c15ull);
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
  return z ^ (z >> 31);
}

double Rng::uniform(double lo, double hi) {
  return lo + (hi - lo) * (static_cast<double>(next() >> 11) / 9007199254740992.0);
}

bool insideBody(const ProfileBody& b, Vec3 tip, Vec3 a, Vec3 x) {
  const Vec3 Y = x - tip;
  const double h = dot(Y, a);
  const double r2 = std::max(0.0, dot(Y, Y) - h * h);
  return b.contains(h, r2);
}

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

double reach(const ProfileBody& b) {
  double hmax = 0.0, rmax = 0.0;
  for (const Ring& r : b.rings) {
    hmax = std::max(hmax, r.h);
    rmax = std::max(rmax, r.rho);
  }
  if (b.hasSphere) {
    hmax = std::max(hmax, b.sphereH + b.sphereR);
    rmax = std::max(rmax, b.sphereR);
  }
  return std::sqrt(hmax * hmax + rmax * rmax) + 0.1;
}

// Static interval at tip P: scan, then bisect both ends.
bool staticInterval(const ProfileBody& b, Vec3 P, Vec3 a, double x, double y, double& lo, double& hi) {
  const double R = reach(b);
  const double step = 0.01;
  const int n = static_cast<int>(std::ceil(2.0 * R / step));
  int first = -1, last = -1;
  for (int k = 0; k <= n; ++k) {
    if (insideBody(b, P, a, {x, y, P.z - R + k * step})) {
      if (first < 0) first = k;
      last = k;
    }
  }
  if (first < 0) return false;
  auto bisect = [&](double in, double out) {
    for (int it = 0; it < 80; ++it) {
      const double m = 0.5 * (in + out);
      if (insideBody(b, P, a, {x, y, m})) in = m; else out = m;
    }
    return in;
  };
  lo = bisect(P.z - R + first * step, P.z - R + (first - 1) * step);
  hi = bisect(P.z - R + last * step, P.z - R + (last + 1) * step);
  return true;
}

}  // namespace

double sweptViolation(const ProfileBody& b, Vec3 p0, Vec3 d, Vec3 a, Vec3 x) {
  auto stack = [&](double t) {
    const Vec3 Y = x - (p0 + d * t);
    const double h = dot(Y, a);
    const double rad = std::sqrt(std::max(0.0, dot(Y, Y) - h * h));
    const auto& R = b.rings;
    std::size_t i = 0;
    while (i + 2 < R.size() && h > R[i + 1].h) ++i;
    const double rho = R[i].rho + (h - R[i].h) * (R[i + 1].rho - R[i].rho) / (R[i + 1].h - R[i].h);
    return std::max({R.front().h - h, h - R.back().h, rad - rho});
  };
  auto sphere = [&](double t) {
    const Vec3 Y = x - (p0 + d * t) - a * b.sphereH;
    return std::sqrt(dot(Y, Y)) - b.sphereR;
  };
  auto minimise = [](auto f) {
    double lo = 0.0, hi = 1.0;
    const double g = 0.6180339887498949;
    double c = hi - g * (hi - lo), e = lo + g * (hi - lo);
    double fc = f(c), fe = f(e);
    double best = std::min({f(0.0), f(1.0), fc, fe});
    for (int it = 0; it < 120; ++it) {
      if (fc < fe) { hi = e; e = c; fe = fc; c = hi - g * (hi - lo); fc = f(c); }
      else { lo = c; c = e; fc = fe; e = lo + g * (hi - lo); fe = f(e); }
      best = std::min({best, fc, fe});
    }
    return best;
  };
  double v = std::numeric_limits<double>::infinity();
  if (b.rings.size() >= 2) v = minimise(stack);
  if (b.hasSphere) v = std::min(v, minimise(sphere));
  return v;
}

bool bruteInterval(const ProfileBody& b, Vec3 p0, Vec3 d, Vec3 a, double x, double y, double& lo, double& hi) {
  auto loAt = [&](double t) {
    double l, h;
    return staticInterval(b, p0 + d * t, a, x, y, l, h) ? l : kInf;
  };
  auto hiAt = [&](double t) {
    double l, h;
    return staticInterval(b, p0 + d * t, a, x, y, l, h) ? h : -kInf;
  };
  const int N = 40;
  int bl = -1, bh = -1;
  double vl = kInf, vh = -kInf;
  for (int k = 0; k <= N; ++k) {
    const double t = static_cast<double>(k) / N;
    double l, h;
    if (!staticInterval(b, p0 + d * t, a, x, y, l, h)) continue;
    if (l < vl) { vl = l; bl = k; }
    if (h > vh) { vh = h; bh = k; }
  }
  if (bl < 0) return false;
  // Golden-section refinement in the neighbouring sample intervals (convex / concave).
  auto golden = [&](auto f, int k, double best, bool minimise) {
    double a0 = std::max(0.0, (k - 1.0) / N), b0 = std::min(1.0, (k + 1.0) / N);
    const double g = 0.6180339887498949;
    double c = b0 - g * (b0 - a0), e = a0 + g * (b0 - a0);
    double fc = f(c), fe = f(e);
    for (int it = 0; it < 60; ++it) {
      const bool left = minimise ? fc < fe : fc > fe;
      if (left) { b0 = e; e = c; fe = fc; c = b0 - g * (b0 - a0); fc = f(c); }
      else { a0 = c; c = e; fc = fe; e = a0 + g * (b0 - a0); fe = f(e); }
      best = minimise ? std::min({best, fc, fe}) : std::max({best, fc, fe});
    }
    return best;
  };
  lo = golden(loAt, bl, vl, true);
  hi = golden(hiAt, bh, vh, false);
  return true;
}

}  // namespace cam::stock::dexel::testutil
