// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/interp/cutter_comp.h"

#include <algorithm>
#include <cmath>

namespace cam::sim::detail {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLenTol = 1e-9;        // mm: XY motion smaller than this is "no XY motion"
constexpr double kTangentAngle = 1e-4;  // rad: corners turning less than this are tangent
constexpr double kReverseTol = 1e-7;    // mm / rad: allowed backwards motion from round-off
constexpr double kOnCircleTol = 1e-6;   // mm: internal consistency of compensated arcs

bool knownPoint(Vec3 p) { return !std::isnan(p.x) && !std::isnan(p.y) && !std::isnan(p.z); }

std::string where(const Motion& m) {
  return (m.program.empty() ? "" : m.program + " ") + "line " + std::to_string(m.line);
}

std::string fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.6g", v);
  return buf;
}

// Programmed element in the XY plane.
struct Ent {
  bool arc = false;
  Vec2 a, b, c;
  bool ccw = false;
  double radius = 0.0;
};

Ent entOf(const Motion& m) {
  Ent e;
  e.arc = m.kind == MotionKind::kArc;
  e.a = xy(m.from);
  e.b = xy(m.to);
  if (e.arc) {
    e.c = xy(m.center);
    e.ccw = m.ccw;
    e.radius = distance(e.a, e.c);
  }
  return e;
}

Vec2 unit(Vec2 v) { return v / norm(v); }

Vec2 tangentAt(const Ent& e, Vec2 p) {
  if (!e.arc) return unit(e.b - e.a);
  const Vec2 d = unit(p - e.c);
  return e.ccw ? perpCcw(d) : -perpCcw(d);
}

// Offset element (infinite line or full circle). sr = side * radius.
struct Off {
  bool arc = false;
  Vec2 p0, d;      // line: point and unit direction
  Vec2 c;          // circle centre
  double radius = 0.0;
};

double offsetRadius(const Ent& e, double sr) { return e.radius - sr * (e.ccw ? 1.0 : -1.0); }

Off offsetOf(const Ent& e, double sr) {
  Off o;
  o.arc = e.arc;
  if (!e.arc) {
    o.d = unit(e.b - e.a);
    o.p0 = e.a + perpCcw(o.d) * sr;
  } else {
    o.c = e.c;
    o.radius = offsetRadius(e, sr);
  }
  return o;
}

std::vector<Vec2> lineCircle(const Off& l, const Off& c) {
  const Vec2 f = l.p0 - c.c;
  const double b = dot(f, l.d);
  const double disc = b * b - (dot(f, f) - c.radius * c.radius);
  if (disc < -1e-10) return {};
  const double s = std::sqrt(std::max(0.0, disc));
  return {l.p0 + l.d * (-b - s), l.p0 + l.d * (-b + s)};
}

std::vector<Vec2> intersect(const Off& p, const Off& q) {
  if (!p.arc && !q.arc) {
    const double den = cross(p.d, q.d);
    if (std::fabs(den) < 1e-12) return {};
    const double u = cross(q.p0 - p.p0, q.d) / den;
    return {p.p0 + p.d * u};
  }
  if (!p.arc) return lineCircle(p, q);
  if (!q.arc) return lineCircle(q, p);
  const Vec2 dc = q.c - p.c;
  const double d = norm(dc);
  if (d < 1e-12) return {};
  const Vec2 u = dc / d;
  const double a = (p.radius * p.radius - q.radius * q.radius + d * d) / (2 * d);
  const double h2 = p.radius * p.radius - a * a;
  if (h2 < -1e-10) return {};
  const double h = std::sqrt(std::max(0.0, h2));
  const Vec2 m = p.c + u * a;
  return {m + perpCcw(u) * h, m - perpCcw(u) * h};
}

std::optional<Vec2> nearest(const std::vector<Vec2>& cands, Vec2 ref) {
  std::optional<Vec2> best;
  for (Vec2 c : cands)
    if (!best || distance(c, ref) < distance(*best, ref)) best = c;
  return best;
}

double wrapPi(double a) {  // (-pi, pi]
  while (a > kPi) a -= 2 * kPi;
  while (a <= -kPi) a += 2 * kPi;
  return a;
}

double angleOf(Vec2 v) { return std::atan2(v.y, v.x); }

enum class CornerMode { kSteady, kStartupB, kCancelB };

// Corner points between e1 and e2 (meeting at e1.b): e1's tool path ends at front(), e2's
// starts at back(); consecutive points are joined by straight connecting moves.
Result<std::vector<Vec2>> corner(const Ent& e1, const Ent& e2, double sr, CornerMode mode,
                                 const Motion& m1, const Motion& m2, bool& interference) {
  const Vec2 e = e1.b;
  const double r = std::fabs(sr);
  const Vec2 t1 = tangentAt(e1, e), t2 = tangentAt(e2, e);
  const Vec2 p1 = e + perpCcw(t1) * sr, p2 = e + perpCcw(t2) * sr;
  const double theta = std::atan2(cross(t1, t2), dot(t1, t2));
  auto fail = [&](const std::string& msg) {
    return locatedError(m1.program, m1.line, msg + " (corner with " + where(m2) + ")");
  };
  if (std::fabs(theta) < kTangentAngle) {
    std::vector<Vec2> pts{p1};
    if (distance(p1, p2) > kLenTol) pts.push_back(p2);
    return pts;
  }
  if (std::fabs(theta) > kPi - kTangentAngle)
    return fail("cutter compensation: path reverses direction by 180 degrees (cannot verify)");
  const Off o1 = offsetOf(e1, sr), o2 = offsetOf(e2, sr);
  const Vec2 mid = (p1 + p2) * 0.5;
  const bool inside = sr * theta > 0;
  if (inside) {
    auto x = nearest(intersect(o1, o2), mid);
    if (!x) {
      interference = true;
      return fail("cutter compensation interference: offset elements do not meet at an inside corner");
    }
    return std::vector<Vec2>{*x};
  }
  if (mode != CornerMode::kSteady && std::fabs(theta) <= kPi / 2) return std::vector<Vec2>{p1, p2};
  if (mode == CornerMode::kSteady && std::fabs(theta) <= kPi / 2) {
    auto x = nearest(intersect(o1, o2), mid);
    if (x && distance(*x, e) <= 2 * r) return std::vector<Vec2>{*x};
  }
  std::vector<Vec2> pts;
  if (e1.arc) pts.push_back(p1);
  pts.push_back(p1 + t1 * r);
  pts.push_back(p2 - t2 * r);
  if (e2.arc) pts.push_back(p2);
  return pts;
}

}  // namespace

Error locatedError(const std::string& program, int line, const std::string& msg) {
  return makeError(ErrorCode::kParse,
                   (program.empty() ? "" : program + " ") + "line " + std::to_string(line) + ": " + msg);
}

Status CutterComp::start(const CompSettings& settings, const Motion& startup) {
  interference_ = false;
  if (active_) return locatedError(startup.program, startup.line, "cutter compensation is already active");
  if (startup.kind == MotionKind::kArc)
    return locatedError(startup.program, startup.line, "cutter compensation cannot start on an arc");
  if (!knownPoint(startup.from) || !knownPoint(startup.to))
    return locatedError(startup.program, startup.line, "cutter compensation start-up from an unknown position");
  if (distance(xy(startup.from), xy(startup.to)) <= kLenTol)
    return locatedError(startup.program, startup.line, "cutter compensation start-up block needs an XY move");
  if (!(settings.radius >= 0.0))
    return locatedError(startup.program, startup.line, "negative cutter compensation radius (cannot verify)");
  s_ = settings;
  pending_ = Element{startup, true};
  tool_ = startup.from;
  held_.clear();
  nonPlaneBlocks_ = 0;
  active_ = true;
  return Status::Ok();
}

Status CutterComp::add(const Motion& m, std::vector<Motion>& out) {
  interference_ = false;
  if (!active_) return locatedError(m.program, m.line, "internal: cutter compensation not active");
  if (!knownPoint(m.from) || !knownPoint(m.to))
    return locatedError(m.program, m.line, "move from or to an unknown position in cutter compensation");
  const bool inPlane = m.kind == MotionKind::kArc || distance(xy(m.from), xy(m.to)) > kLenTol;
  if (!inPlane) {
    held_.push_back(m);
    return countNonPlaneBlock(m.program, m.line);
  }
  if (m.kind == MotionKind::kArc) {
    if (m.plane != Plane::kXY)
      return locatedError(m.program, m.line, "cutter compensation outside G17 (cannot verify)");
    const Ent e = entOf(m);
    const double rp = offsetRadius(e, s_.side * s_.radius);
    if (rp <= kLenTol) {
      // The tool cannot follow an inside arc whose radius is not larger than the comp radius
      // without cutting past it (a gouge). Fanuc-style controls stop with the interference
      // ("overcutting") alarm at the start of this block; Haas runs Fanuc-style comp (Setting
      // 58), so it is classed as the interference alarm (RefusalKind kCutterCompInterference).
      // ASSUMPTION for the machinist: the classic control's alarm number and text for this case.
      interference_ = true;
      return locatedError(m.program, m.line,
                          "arc radius " + fmt(e.radius) + " is not larger than the cutter compensation radius " +
                              fmt(s_.radius) + " on the inside of the arc");
    }
  }
  Element next{m, false};
  if (auto st = resolve(next, false, out); !st.ok()) return st;
  pending_ = next;
  return Status::Ok();
}

Status CutterComp::blockWithoutMotion(const std::string& program, int line) {
  interference_ = false;
  if (!active_) return locatedError(program, line, "internal: cutter compensation not active");
  return countNonPlaneBlock(program, line);
}

// Review finding 4: the control's look-ahead sees every block, not just the ones that move, so a
// block with no XY motion (a Z-only move, or no motion at all: M08, G04, S/F only) counts the same.
Status CutterComp::countNonPlaneBlock(const std::string& program, int line) {
  ++nonPlaneBlocks_;
  if (nonPlaneBlocks_ > s_.maxNonPlaneBlocks)
    return locatedError(program, line,
                        "more than " + std::to_string(s_.maxNonPlaneBlocks) +
                            " consecutive block(s) without XY motion in cutter compensation "
                            "(control look-ahead not modelled; cannot verify)");
  return Status::Ok();
}

Status CutterComp::cancel(const Motion& m, std::vector<Motion>& out) {
  interference_ = false;
  if (!active_) return locatedError(m.program, m.line, "internal: cutter compensation not active");
  if (m.kind == MotionKind::kArc)
    return locatedError(m.program, m.line, "cutter compensation cannot be cancelled on an arc");
  if (!knownPoint(m.from) || !knownPoint(m.to) || distance(xy(m.from), xy(m.to)) <= kLenTol)
    return locatedError(m.program, m.line, "G40 must be on a block with an XY move (lead-out)");
  if (pending_->startup)
    return locatedError(m.program, m.line, "cutter compensation cancelled with no contour move after start-up");
  if (auto st = resolve(Element{m, false}, true, out); !st.ok()) return st;
  Motion lead = m;
  lead.from = tool_;
  lead.cutterComp = true;
  out.push_back(lead);
  tool_ = lead.to;
  pending_.reset();
  held_.clear();
  nonPlaneBlocks_ = 0;
  active_ = false;
  return Status::Ok();
}

Status CutterComp::resolve(const Element& next, bool cancelling, std::vector<Motion>& out) {
  const Element& prev = *pending_;
  const Ent e1 = entOf(prev.m), e2 = entOf(next.m);
  const double sr = s_.side * s_.radius;
  std::vector<Vec2> pts;
  if (s_.radius <= 0.0) {
    pts = {e1.b};
  } else if (prev.startup && s_.style == CompStartup::kTypeA) {
    pts = {e1.b + perpCcw(tangentAt(e2, e1.b)) * sr};
  } else if (cancelling && s_.style == CompStartup::kTypeA) {
    pts = {e1.b + perpCcw(tangentAt(e1, e1.b)) * sr};
  } else {
    const CornerMode mode = prev.startup ? CornerMode::kStartupB
                            : cancelling ? CornerMode::kCancelB
                                         : CornerMode::kSteady;
    auto c = corner(e1, e2, sr, mode, prev.m, next.m, interference_);
    if (!c.ok()) return c.error();
    pts = c.value();
  }
  if (auto st = emitElement(prev, pts.front(), out); !st.ok()) return st;
  const Motion& connectorMeta = cancelling ? next.m : prev.m;
  for (std::size_t i = 1; i < pts.size(); ++i) emitLine(connectorMeta, pts[i], prev.m.to.z, out);
  flushHeld(out);
  return Status::Ok();
}

Status CutterComp::emitElement(const Element& el, Vec2 endXY, std::vector<Motion>& out) {
  const Motion& p = el.m;
  const Ent e = entOf(p);
  const Vec3 from = tool_;
  const Vec3 to{endXY.x, endXY.y, p.to.z};
  auto interference = [&]() {
    interference_ = true;
    return locatedError(p.program, p.line,
                        "cutter compensation interference: the offset path runs backwards on this block "
                        "(gouge; tool too large for the feature)");
  };
  if (!e.arc) {
    if (dot(xy(to) - xy(from), unit(e.b - e.a)) < -kReverseTol) return interference();
    emitLine(p, endXY, p.to.z, out);
    return Status::Ok();
  }
  const double rp = offsetRadius(e, s_.side * s_.radius);
  if (std::fabs(distance(xy(from), e.c) - rp) > kOnCircleTol || std::fabs(distance(endXY, e.c) - rp) > kOnCircleTol)
    return locatedError(p.program, p.line, "internal: compensated arc end points off the offset circle (cannot verify)");
  const double dir = e.ccw ? 1.0 : -1.0;
  const double a0 = angleOf(e.a - e.c), a1 = angleOf(e.b - e.c);
  double sweep = std::fmod(dir * (a1 - a0) + 4 * kPi, 2 * kPi);
  if (sweep < 1e-12) sweep = 2 * kPi;  // full circle
  const double sh0 = wrapPi(dir * (angleOf(xy(from) - e.c) - a0));
  const double sh1 = wrapPi(dir * (angleOf(endXY - e.c) - a1));
  const double sweepTool = sweep - sh0 + sh1;
  if (sweepTool < -kReverseTol) return interference();
  if (sweepTool < 1e-9)
    return locatedError(p.program, p.line, "compensated arc collapses to nothing (cannot verify)");
  if (sweepTool > 2 * kPi + 1e-9)
    return locatedError(p.program, p.line, "compensated arc sweeps more than a full circle (cannot verify)");
  Motion m = p;
  m.from = from;
  m.to = to;
  m.center = Vec3{e.c.x, e.c.y, from.z};
  m.cutterComp = true;
  out.push_back(m);
  tool_ = to;
  return Status::Ok();
}

void CutterComp::emitLine(const Motion& meta, Vec2 toXY, double z, std::vector<Motion>& out) {
  const Vec3 to{toXY.x, toXY.y, z};
  if (distance(to, tool_) < 1e-12) return;
  Motion m = meta;
  if (m.kind == MotionKind::kArc) m.kind = MotionKind::kLinear;
  m.from = tool_;
  m.to = to;
  m.center = {};
  m.cutterComp = true;
  out.push_back(m);
  tool_ = to;
}

void CutterComp::flushHeld(std::vector<Motion>& out) {
  for (const Motion& h : held_) {
    Motion m = h;
    m.from = tool_;
    m.to = Vec3{tool_.x, tool_.y, h.to.z};
    m.cutterComp = true;
    out.push_back(m);
    tool_ = m.to;
  }
  held_.clear();
  nonPlaneBlocks_ = 0;  // an XY element follows: the run of blocks without XY motion ends here
}

}  // namespace cam::sim::detail
