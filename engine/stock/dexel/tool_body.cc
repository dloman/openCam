// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/stock/dexel/tool_body.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "engine/stock/dexel/det_math.h"

namespace cam::stock::dexel {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

double cross2(double ax, double ay, double bx, double by) { return ax * by - ay * bx; }

// Real roots of A z^2 + B z + C = 0 (numerically stable form). Returns the count (0..2).
int solveQuadratic(double A, double B, double C, double r[2]) {
  if (A == 0.0) {
    if (B == 0.0) return 0;
    r[0] = -C / B;
    return 1;
  }
  double disc = B * B - 4.0 * A * C;
  // A tangent line (e.g. a ray through a drill's apex, a common grid-aligned plunge) gives a
  // discriminant of zero that rounding may push slightly negative: treat it as a double root.
  // Safe either way: every root is verified against the body by the caller.
  if (disc < 0.0 && disc >= -1e-12 * (B * B + std::fabs(4.0 * A * C))) disc = 0.0;
  if (!(disc >= 0.0)) return 0;
  const double q = -0.5 * (B + std::copysign(std::sqrt(disc), B));
  if (q == 0.0) {
    r[0] = 0.0;
    return 1;
  }
  r[0] = q / A;
  r[1] = C / q;
  return 2;
}

ProfileBody cylinder(double rho, double h0, double h1) {
  ProfileBody b;
  b.rings = {{rho, h0}, {rho, h1}};
  return b;
}

}  // namespace

bool ProfileBody::contains(double h, double radial2) const {
  if (hasSphere) {
    const double dh = h - sphereH;
    if (dh * dh + radial2 <= sphereR * sphereR) return true;
  }
  if (rings.size() < 2) return false;
  if (!(h >= rings.front().h && h <= rings.back().h)) return false;
  std::size_t i = 0;
  while (i + 2 < rings.size() && h > rings[i + 1].h) ++i;
  const Ring& p = rings[i];
  const Ring& q = rings[i + 1];
  const double rho = p.rho + (h - p.h) * ((q.rho - p.rho) / (q.h - p.h));
  return rho >= 0.0 && radial2 <= rho * rho;
}

Result<CutterBodies> cutterBodies(const ToolAssembly& tool, double cornerTolerance) {
  const Cutter& c = tool.cutter;
  if (!(c.diameter > 0.0)) return makeError(ErrorCode::kInvalidArgument, "dexel: tool diameter must be > 0");
  const double R = 0.5 * c.diameter;
  const double L = c.fluteLength > 0.0 ? c.fluteLength : (tool.stickOut > 0.0 ? tool.stickOut : 4.0 * c.diameter);
  CutterBodies out;
  out.cuttingLength = L;
  ProfileBody& b = out.cutter;
  CutterShape shape = c.shape;
  double corner = c.cornerRadius;
  if (shape == CutterShape::kBull && corner >= R) shape = CutterShape::kBall;
  if (shape == CutterShape::kBull && !(corner > 0.0)) shape = CutterShape::kFlat;
  switch (shape) {
    case CutterShape::kBall:
      if (!(L > R)) return makeError(ErrorCode::kInvalidArgument, "dexel: ball cutting length must exceed its radius");
      b.rings = {{R, R}, {R, L}};
      b.hasSphere = true;
      b.sphereH = R;
      b.sphereR = R;
      break;
    case CutterShape::kBull: {
      if (!(L > corner)) return makeError(ErrorCode::kInvalidArgument, "dexel: bull cutting length must exceed its corner radius");
      // Corner arc centre (R - r, r) in (rho, h); points (R - r + r sin th, r - r cos th),
      // th in [0, pi/2], as an inscribed polyline of M chords. Sagitta r (1 - cos(pi / 4M)) is
      // at most r (pi / 4M)^2 / 2; M doubles until that is within the tolerance.
      int M = 1;
      while (M < 1024) {
        const double x = detmath::kPi / (4.0 * M);
        if (corner * x * x * 0.5 <= cornerTolerance) break;
        M *= 2;
      }
      // Unit directions (sin th, cos th) by bisection: no trig.
      std::vector<Vec2> dirs = {{0.0, 1.0}, {1.0, 0.0}};
      while (static_cast<int>(dirs.size()) - 1 < M) {
        std::vector<Vec2> next;
        next.reserve(dirs.size() * 2);
        for (std::size_t i = 0; i + 1 < dirs.size(); ++i) {
          next.push_back(dirs[i]);
          const Vec2 m{dirs[i].x + dirs[i + 1].x, dirs[i].y + dirs[i + 1].y};
          const double n = std::sqrt(m.x * m.x + m.y * m.y);
          next.push_back({m.x / n, m.y / n});
        }
        next.push_back(dirs.back());
        dirs = std::move(next);
      }
      const double flat = R - corner;
      for (const Vec2& u : dirs) b.rings.push_back({flat + corner * u.x, corner - corner * u.y});
      b.rings.front() = {flat, 0.0};
      b.rings.back() = {R, corner};
      b.fineEnd = static_cast<int>(b.rings.size()) - 1;
      b.rings.push_back({R, L});
      break;
    }
    case CutterShape::kChamfer:
    case CutterShape::kSpotDrill:
    case CutterShape::kDrill: {
      if (!(c.tipAngle > 0.0 && c.tipAngle < detmath::kPi))
        return makeError(ErrorCode::kInvalidArgument, "dexel: cone tool needs a tip angle in (0, pi)");
      const double slope = detmath::tan(0.5 * c.tipAngle);  // radius gained per unit height
      const double tipR = std::clamp(0.5 * c.tipDiameter, 0.0, R);
      if (tipR >= R) {
        b.rings = {{R, 0.0}, {R, L}};
        break;
      }
      const double hc = (R - tipR) / slope;
      if (L > hc)
        b.rings = {{tipR, 0.0}, {R, hc}, {R, L}};
      else
        b.rings = {{tipR, 0.0}, {tipR + L * slope, L}};
      break;
    }
    case CutterShape::kTap:
    case CutterShape::kThreadMill: {
      const double core = c.threadPitch > 0.0 ? R - 0.541266 * c.threadPitch : 0.75 * R;
      if (!(core > 0.0)) return makeError(ErrorCode::kInvalidArgument, "dexel: thread pitch too large for the diameter");
      b.rings = {{core, 0.0}, {core, L}};
      break;
    }
    default:
      b.rings = {{R, 0.0}, {R, L}};
      break;
  }
  if (tool.stickOut > L) {
    const double rs = c.shankDiameter > 0.0 ? 0.5 * c.shankDiameter : R;
    out.shank = cylinder(rs, L, tool.stickOut);
  }
  double hr = 0.0, hl = 0.0;
  for (const Vec2& q : tool.holder.profile) {
    hr = std::max(hr, q.x);
    hl = std::max(hl, q.y);
  }
  if (hr > 0.0 && hl > 0.0 && tool.stickOut > 0.0) out.holder = cylinder(hr, tool.stickOut, tool.stickOut + hl);
  return out;
}

ProfileBody truncate(const ProfileBody& body, double h) {
  ProfileBody out = body;  // the sphere stays whole (it is part of the body either way)
  if (body.rings.size() < 2 || h >= body.rings.back().h) return out;
  out.rings.clear();
  for (std::size_t i = 0; i < body.rings.size(); ++i) {
    const Ring& r = body.rings[i];
    if (r.h < h) {
      out.rings.push_back(r);
      continue;
    }
    if (i > 0) {
      const Ring& p = body.rings[i - 1];
      out.rings.push_back({p.rho + (h - p.h) * ((r.rho - p.rho) / (r.h - p.h)), h});
    }
    break;
  }
  if (out.rings.size() < 2) out.rings.clear();
  if (out.fineEnd >= static_cast<int>(out.rings.size())) out.fineEnd = 0;
  return out;
}

ProfileBody erode(const ProfileBody& body, double radial, double axial) {
  ProfileBody out;
  if (body.hasSphere && body.sphereR - (radial + axial) > 0.0) {
    out.hasSphere = true;
    out.sphereH = body.sphereH;
    out.sphereR = body.sphereR - (radial + axial);
  }
  if (body.rings.size() < 2) return out;
  const double top = body.rings.back().h - axial;
  std::vector<Ring> s;
  s.reserve(body.rings.size());
  for (const Ring& r : body.rings) s.push_back({r.rho - radial, r.h + axial});
  // Lower clip at rho = 0 (rho is non-decreasing along the polyline).
  std::size_t i = 0;
  while (i < s.size() && s[i].rho < 0.0) ++i;
  if (i == s.size()) return out;
  std::vector<Ring> pts;
  const std::size_t i0 = i;
  const bool startAdded = i > 0 && s[i].rho > 0.0;
  if (startAdded) {
    const Ring& p = s[i - 1];
    const Ring& q = s[i];
    const double f = -p.rho / (q.rho - p.rho);
    pts.push_back({0.0, p.h + f * (q.h - p.h)});
  }
  // Upper clip at h = top.
  for (; i < s.size(); ++i) {
    if (s[i].h < top) {
      if (pts.empty() || s[i].h > pts.back().h) pts.push_back(s[i]);
      continue;
    }
    if (!pts.empty() && pts.back().h < top) {
      const Ring& p = pts.back();
      const Ring& q = s[i];
      const double f = (top - p.h) / (q.h - p.h);
      pts.push_back({p.rho + f * (q.rho - p.rho), top});
    }
    break;
  }
  if (pts.size() >= 2) {
    // Ring k of the input is ring k - i + (interpolated start ? 1 : 0) here.
    const int shift = static_cast<int>(i0) - (startAdded ? 1 : 0);
    const int fe = body.fineEnd - shift;
    out.fineEnd = (body.fineEnd >= 2 && fe >= 2 && fe < static_cast<int>(pts.size())) ? fe : 0;
    out.rings = std::move(pts);
  }
  return out;
}

SweptBody::SweptBody(const ProfileBody& compute, const ProfileBody& verify, Vec3 tipStart, Vec3 move, Vec3 axis)
    : verify_(verify), p0_(tipStart), d_(move), a_(axis) {
  if (compute.empty() || verify.empty()) {
    empty_ = true;
    return;
  }
  // A deterministic orthonormal pair perpendicular to the axis.
  const double ax = std::fabs(a_.x), ay = std::fabs(a_.y), az = std::fabs(a_.z);
  const Vec3 helper = (ax <= ay && ax <= az) ? Vec3{1, 0, 0} : (ay <= az ? Vec3{0, 1, 0} : Vec3{0, 0, 1});
  e1_ = normalized(cross(a_, helper));
  e2_ = cross(a_, e1_);
  const double Dx = d_.x, Dy = d_.y;
  dxy2_ = Dx * Dx + Dy * Dy;

  for (const Ring& r : compute.rings) {
    RingData rd;
    rd.centre = p0_ + a_ * r.h;
    rd.rho = r.rho;
    rd.A = r.rho * cross2(Dx, Dy, e1_.x, e1_.y);
    rd.B = r.rho * cross2(Dx, Dy, e2_.x, e2_.y);
    rd.M2 = rd.A * rd.A + rd.B * rd.B;
    rings_.push_back(rd);
  }
  const double ad = dot(a_, d_);
  const Vec3 dperp = d_ - a_ * ad;
  const double L2 = dot(dperp, dperp);
  for (std::size_t i = 0; i + 1 < compute.rings.size(); ++i) {
    const Ring& r0 = compute.rings[i];
    const Ring& r1 = compute.rings[i + 1];
    Frustum f;
    f.h0 = r0.h;
    f.h1 = r1.h;
    f.rho0 = r0.rho;
    f.k = (r1.rho - r0.rho) / (r1.h - r0.h);
    if (L2 > 0.0) {
      // Silhouette generators: radial direction u with u . d = k (a . d).
      const double L = std::sqrt(L2);
      const Vec3 u1 = dperp / L;
      const Vec3 u2 = cross(a_, u1);
      const double alpha = f.k * ad / L;
      if (alpha >= -1.0 && alpha <= 1.0) {
        const double beta = std::sqrt(1.0 - alpha * alpha);
        for (int s = 0; s < 2; ++s) {
          const Vec3 u = u1 * alpha + u2 * (s == 0 ? beta : -beta);
          Generator& g = f.gen[s];
          g.g = a_ + u * f.k;
          g.g0 = p0_ + u * (f.rho0 - f.k * f.h0);
          g.h0 = f.h0;
          g.h1 = f.h1;
          g.det = cross2(g.g.x, g.g.y, Dx, Dy);
          g.valid = g.det != 0.0;
        }
      }
    }
    frusta_.push_back(f);
  }
  if (!compute.rings.empty()) {
    const Ring& b = compute.rings.front();
    const Ring& t = compute.rings.back();
    if (b.rho > 0.0) caps_.push_back({p0_ + a_ * b.h, b.rho});
    if (t.rho > 0.0 && compute.rings.size() >= 2) caps_.push_back({p0_ + a_ * t.h, t.rho});
  }
  if (compute.hasSphere) {
    sphere_ = true;
    sphereC0_ = p0_ + a_ * compute.sphereH;
    sphereR_ = compute.sphereR;
  }
  // Bounds of the swept compute body: rings as tilted circles and the sphere, at both ends.
  const Vec3 ext{std::sqrt(std::max(0.0, a_.y * a_.y + a_.z * a_.z)), std::sqrt(std::max(0.0, a_.x * a_.x + a_.z * a_.z)),
                 std::sqrt(std::max(0.0, a_.x * a_.x + a_.y * a_.y))};
  for (int e = 0; e < 2; ++e) {
    const Vec3 shift = e == 0 ? Vec3{} : d_;
    for (const RingData& r : rings_) {
      const Vec3 c = r.centre + shift;
      bounds_.expand(c - ext * r.rho);
      bounds_.expand(c + ext * r.rho);
    }
    if (sphere_) {
      const Vec3 c = sphereC0_ + shift;
      bounds_.expand(c - Vec3{sphereR_, sphereR_, sphereR_});
      bounds_.expand(c + Vec3{sphereR_, sphereR_, sphereR_});
    }
  }
  // A fine polyline (bull corner): an outer cylinder around it bounds its candidates.
  if (compute.fineEnd >= 2 && static_cast<std::size_t>(compute.fineEnd) < compute.rings.size()) {
    fine_ = static_cast<std::size_t>(compute.fineEnd);
    ProfileBody cyl;
    const double rho = compute.rings[fine_].rho;
    cyl.rings = {{rho, compute.rings.front().h}, {rho, compute.rings[fine_].h}};
    outer_ = std::make_shared<const SweptBody>(cyl, erode(cyl, -1e-6, -1e-6), tipStart, move, axis);
  }
  // Axis parallelogram for mayHit(): every body point is within parReach_ of the axis segment
  // [hmin, hmax] (padded) at some t.
  double hmin = compute.rings.empty() ? compute.sphereH : compute.rings.front().h;
  double hmax = compute.rings.empty() ? compute.sphereH : compute.rings.back().h;
  double reach = 0.0;
  for (const Ring& r : compute.rings) reach = std::max(reach, r.rho);
  if (compute.hasSphere) {
    hmin = std::min(hmin, compute.sphereH);
    hmax = std::max(hmax, compute.sphereH);
    reach = std::max(reach, compute.sphereR);
  }
  const Vec3 o = p0_ + a_ * hmin;
  par0_ = {o.x, o.y};
  paru_ = {a_.x * (hmax - hmin), a_.y * (hmax - hmin)};
  parv_ = {Dx, Dy};
  parReach_ = reach + 1e-6;
  // Lowest axis height of any body point (the sphere reaches below its centre).
  hMin_ = compute.rings.empty() ? compute.sphereH - compute.sphereR : compute.rings.front().h;
  if (compute.hasSphere) hMin_ = std::min(hMin_, compute.sphereH - compute.sphereR);
  side_ = std::sqrt(a_.x * a_.x + a_.y * a_.y);
  sideDir_ = side_ > 0.0 ? Vec2{a_.x / side_, a_.y / side_} : Vec2{};
  const Vec3 pad{1e-6, 1e-6, 1e-6};
  bounds_.min = bounds_.min - pad;
  bounds_.max = bounds_.max + pad;
}

void SweptBody::consider(double x, double y, double z, double t, double& lo, double& hi, bool& any) const {
  if (!(t >= 0.0 && t <= 1.0)) return;
  if (any && z >= lo && z <= hi) return;  // cannot widen the interval: skip the verification
  const Vec3 Y{x - p0_.x - t * d_.x, y - p0_.y - t * d_.y, z - p0_.z - t * d_.z};
  const double h = dot(Y, a_);
  const double r1 = dot(Y, e1_), r2 = dot(Y, e2_);
  if (!verify_.contains(h, r1 * r1 + r2 * r2)) return;
  lo = std::min(lo, z);
  hi = std::max(hi, z);
  any = true;
}

void SweptBody::staticFrustum(const Frustum& f, Vec3 tip, double t, double x, double y, double& lo, double& hi,
                              bool& any) const {
  // Line Y(z') = (x - tip.x, y - tip.y, z'), z' = z - tip.z; side: radial(Y) = rho(h(Y)).
  const double Yx = x - tip.x, Yy = y - tip.y;
  const double hb = Yx * a_.x + Yy * a_.y;
  const double q0 = f.rho0 + f.k * (hb - f.h0);
  const double q1 = f.k * a_.z;
  const double A = (a_.x * a_.x + a_.y * a_.y) - q1 * q1;
  const double B = -2.0 * (hb * a_.z + q0 * q1);
  const double C = (Yx * Yx + Yy * Yy) - hb * hb - q0 * q0;
  double r[2];
  const int n = solveQuadratic(A, B, C, r);
  for (int i = 0; i < n; ++i) consider(x, y, tip.z + r[i], t, lo, hi, any);
}

bool SweptBody::mayHit(double x, double y) const {
  // Distance in XY from (x, y) to the parallelogram O + h u + t v (h in [0, hspan], t in [0, 1])
  // swept by the axis, against the largest radius: a quick, conservative miss test.
  const double px = x - par0_.x, py = y - par0_.y;
  const double det = cross2(paru_.x, paru_.y, parv_.x, parv_.y);
  if (det != 0.0) {
    const double h = cross2(px, py, parv_.x, parv_.y) / det;
    const double t = cross2(paru_.x, paru_.y, px, py) / det;
    if (h >= 0.0 && h <= 1.0 && t >= 0.0 && t <= 1.0) return true;
  }
  auto segDist2 = [&](double ox, double oy, double ux, double uy) {
    const double l2 = ux * ux + uy * uy;
    double f = l2 > 0.0 ? ((px - ox) * ux + (py - oy) * uy) / l2 : 0.0;
    f = std::clamp(f, 0.0, 1.0);
    const double dx = px - ox - f * ux, dy = py - oy - f * uy;
    return dx * dx + dy * dy;
  };
  const double r2 = parReach_ * parReach_;
  return segDist2(0.0, 0.0, paru_.x, paru_.y) <= r2 || segDist2(parv_.x, parv_.y, paru_.x, paru_.y) <= r2 ||
         segDist2(0.0, 0.0, parv_.x, parv_.y) <= r2 || segDist2(paru_.x, paru_.y, parv_.x, parv_.y) <= r2;
}

double SweptBody::zLowerBound(double x, double y) const {
  // A body point at axis height h with radial distance <= reach lies within reach (in XY) of the
  // axis point P0 + h w + t D (w = axis XY, |w| = side), so along w: h side >= (p - P0).w^ -
  // max(0, D.w^) - reach. Its z is at least min tip z + h a_z - reach * side.
  if (!(side_ > 1e-9) || !(a_.z > 0.0)) return bounds_.min.z;
  const double along = (x - p0_.x) * sideDir_.x + (y - p0_.y) * sideDir_.y;  // from the tip
  const double dAlong = d_.x * sideDir_.x + d_.y * sideDir_.y;
  const double h = std::max(hMin_, (along - std::max(0.0, dAlong) - parReach_) / side_);
  const double tipZ = std::min(p0_.z, p0_.z + d_.z);
  return std::max(bounds_.min.z, tipZ + h * a_.z - parReach_ * side_ - 1e-6);
}

void SweptBody::pieces(double x, double y, std::size_t f0, std::size_t f1, std::size_t r0, std::size_t r1, double& lo,
                       double& hi, bool& any) const {
  const double Dx = d_.x, Dy = d_.y;
  // (a) frustum sides at both ends.
  for (int e = 0; e < 2; ++e) {
    const Vec3 tip = e == 0 ? p0_ : p0_ + d_;
    for (std::size_t k = f0; k < f1; ++k) staticFrustum(frusta_[k], tip, e, x, y, lo, hi, any);
  }
  // (b) sweeps of the shadow boundary (need horizontal motion; a vertical move is covered by (a)).
  if (!(dxy2_ > 0.0)) return;
  for (std::size_t k = r0; k < r1; ++k) {
    const RingData& r = rings_[k];
    if (!(r.M2 > 0.0)) continue;
    const double C = cross2(Dx, Dy, x - r.centre.x, y - r.centre.y);
    const double disc = r.M2 - C * C;
    if (!(disc >= 0.0)) continue;
    const double sq = std::sqrt(disc);
    for (int s = 0; s < 2; ++s) {
      const double sg = s == 0 ? 1.0 : -1.0;
      const double cs = (r.A * C - sg * r.B * sq) / r.M2;
      const double sn = (r.B * C + sg * r.A * sq) / r.M2;
      const Vec3 P = r.centre + (e1_ * cs + e2_ * sn) * r.rho;
      const double t = (Dx * (x - P.x) + Dy * (y - P.y)) / dxy2_;
      consider(x, y, P.z + t * d_.z, t, lo, hi, any);
    }
  }
  for (std::size_t k = f0; k < f1; ++k) {
    for (const Generator& g : frusta_[k].gen) {
      if (!g.valid) continue;
      const double wx = x - g.g0.x, wy = y - g.g0.y;
      const double h = cross2(wx, wy, Dx, Dy) / g.det;
      const double t = cross2(g.g.x, g.g.y, wx, wy) / g.det;
      // No range test on h: the extension of a generator lies outside the convex body, so
      // verification rejects it, and a point at an end (a drill's apex) survives rounding.
      consider(x, y, g.g0.z + h * g.g.z + t * d_.z, t, lo, hi, any);
    }
  }
}

void SweptBody::sphereAndCaps(double x, double y, double& lo, double& hi, bool& any) const {
  const double Dx = d_.x, Dy = d_.y;
  if (sphere_) {
    for (int e = 0; e < 2; ++e) {
      const Vec3 c = e == 0 ? sphereC0_ : sphereC0_ + d_;
      const double dx = x - c.x, dy = y - c.y;
      const double q = sphereR_ * sphereR_ - (dx * dx + dy * dy);
      if (q >= 0.0) {
        const double s = std::sqrt(q);
        consider(x, y, c.z - s, e, lo, hi, any);
        consider(x, y, c.z + s, e, lo, hi, any);
      }
    }
    if (dxy2_ > 0.0) {
      // The cylinder of the centre path (the swept great circle).
      const double W0x = x - sphereC0_.x, W0y = y - sphereC0_.y;
      const double dd = dot(d_, d_);
      const double WD = W0x * Dx + W0y * Dy;
      double r[2];
      const int n = solveQuadratic(dxy2_, -2.0 * WD * d_.z,
                                   (W0x * W0x + W0y * W0y) * dd - WD * WD - sphereR_ * sphereR_ * dd, r);
      for (int i = 0; i < n; ++i) consider(x, y, sphereC0_.z + r[i], (WD + r[i] * d_.z) / dd, lo, hi, any);
    }
  }
  // Caps swept along d (also covers the static caps at t = 0 and 1).
  if (a_.z == 0.0) return;
  const double iz2 = 1.0 / (a_.z * a_.z);
  for (const Cap& cap : caps_) {
    const double w0x = x - cap.centre.x, w0y = y - cap.centre.y;
    const double wA = w0x * a_.x + w0y * a_.y;
    const double DA = Dx * a_.x + Dy * a_.y;
    const double a2 = dxy2_ + DA * DA * iz2;
    const double a1 = -2.0 * (w0x * Dx + w0y * Dy + wA * DA * iz2);
    const double a0 = w0x * w0x + w0y * w0y + wA * wA * iz2 - cap.rho * cap.rho;
    double tlo = 0.0, thi = 1.0;
    if (a2 == 0.0) {
      if (a0 > 0.0) continue;
    } else {
      double r[2];
      const int n = solveQuadratic(a2, a1, a0, r);
      if (n < 2) continue;
      tlo = std::max(0.0, std::min(r[0], r[1]));
      thi = std::min(1.0, std::max(r[0], r[1]));
      if (!(tlo <= thi)) continue;
    }
    for (int e = 0; e < 2; ++e) {
      const double t = e == 0 ? tlo : thi;
      const double wx = w0x - t * Dx, wy = w0y - t * Dy;
      consider(x, y, cap.centre.z + t * d_.z - (wx * a_.x + wy * a_.y) / a_.z, t, lo, hi, any);
    }
  }
}

bool SweptBody::rayInterval(double x, double y, double& lo, double& hi) const {
  if (empty_ || !mayHit(x, y)) return false;
  lo = kInf;
  hi = -kInf;
  bool any = false;
  sphereAndCaps(x, y, lo, hi, any);
  if (!outer_) {
    pieces(x, y, 0, frusta_.size(), 0, rings_.size(), lo, hi, any);
    return any;
  }
  // Fine polyline (a bull corner, frusta [0, fine_)): first everything else, then the fine
  // pieces only if the outer cylinder around them could still widen [lo, hi]. Skipping is always
  // conservative; it loses nothing when the outer bound holds, since the fine pieces lie inside
  // that cylinder.
  pieces(x, y, fine_, frusta_.size(), fine_, rings_.size(), lo, hi, any);
  pieces(x, y, 0, 0, 0, 1, lo, hi, any);
  double olo, ohi;
  if (outer_->rayInterval(x, y, olo, ohi) && !(any && lo <= olo + 1e-6 && hi >= ohi - 1e-6))
    pieces(x, y, 0, fine_, 1, fine_, lo, hi, any);
  return any;
}

}  // namespace cam::stock::dexel
