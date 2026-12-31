// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Cycle-time estimate (see cycle_time.h and docs/hsim/cycle-time.md for the model).
#include "engine/sim/cycle_time/cycle_time.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

#include "engine/sim/setup/v3_dialect.h"

namespace cam::sim::cycle_time {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kLengthEps = 1e-9;  // mm: shorter moves take no time
constexpr const char* kAxisName[kAxes] = {"x", "y", "z"};

bool finite(double v) { return std::isfinite(v); }

double comp(const Vec3& v, int axis) { return axis == 0 ? v.x : axis == 1 ? v.y : v.z; }

Error invalid(std::string msg) { return makeError(ErrorCode::kInvalidArgument, std::move(msg)); }

// Time to travel d (> 0) from rest to rest with speed limit v (mm/s) and acceleration a (mm/s^2,
// +inf: ideal). Symmetric trapezoid, or triangle when the move is too short to reach v.
double restToRest(double d, double v, double a) {
  if (std::isinf(a)) return d / v;
  if (d >= v * v / a) return d / v + v / a;
  return 2.0 * std::sqrt(d / a);
}

// Time along a segment of length L entering at v0, leaving at v1, cruising at most at vc, with
// acceleration a. Requires v0, v1 <= vc and both reachable (|v1^2 - v0^2| <= 2 a L).
double segmentTime(double L, double v0, double v1, double vc, double a) {
  if (std::isinf(a)) return L / vc;
  const double vp2 = (2.0 * a * L + v0 * v0 + v1 * v1) / 2.0;
  const double vp = std::sqrt(vp2);
  if (vp <= vc) return std::max(0.0, vp - v0) / a + std::max(0.0, vp - v1) / a;
  const double dAcc = (vc * vc - v0 * v0) / (2.0 * a);
  const double dDec = (vc * vc - v1 * v1) / (2.0 * a);
  return (vc - v0) / a + (vc - v1) / a + std::max(0.0, L - dAcc - dDec) / vc;
}

// Applies stub defaults and records each stub the estimate consults.
class Params {
 public:
  explicit Params(const CycleTimeModel& m) : m_(m) {}

  double rapid(int a) { return axis(a, m_.axes[a].rapidRate, "rapid_rate", kDefaultRapidRate, "mm/min"); }
  double maxFeed(int a) { return axis(a, m_.axes[a].maxFeed, "max_feed", kDefaultMaxFeed, "mm/min"); }
  double accel(int a) { return axis(a, m_.axes[a].accel, "accel", kDefaultAccel, "mm/s^2"); }
  double unknownDistance(int a) {
    return axis(a, m_.axes[a].unknownDistance, "unknown_distance", kDefaultUnknownAxisDistance, "mm");
  }
  double value(const std::optional<double>& v, const char* field, double def, const char* note) {
    if (v) return *v;
    record(field, def, "s", note);
    return def;
  }
  void record(const std::string& field, double value, const std::string& unit, const std::string& note) {
    used_.try_emplace(field, StubUse{field, value, unit, note});
  }
  std::vector<StubUse> used() const {
    std::vector<StubUse> out;
    for (const auto& [k, v] : used_) out.push_back(v);  // std::map: sorted by field
    return out;
  }

 private:
  double axis(int a, const std::optional<double>& v, const char* what, double def, const char* unit) {
    if (v) return *v;
    record(std::string("axes.") + kAxisName[a] + "." + what, def, unit,
          std::string(kAxisName[a]) + " " + what + " not measured");
    return def;
  }
  const CycleTimeModel& m_;
  std::map<std::string, StubUse> used_;
};

// Geometry and limits of one feed move (linear or arc), for planning.
struct FeedSeg {
  std::size_t motion = 0;
  double length = 0.0;    // mm
  double vmax = 0.0;      // mm/s
  double accel = 0.0;     // mm/s^2 along the path
  Vec3 startDir, endDir;  // unit tangents
};

bool derivedKind(EventKind k) {
  return k == EventKind::kToolChange || k == EventKind::kSpindleStart ||
         k == EventKind::kSpindleStop || k == EventKind::kSpindleSpeedChange;
}

// In-plane (u, v) and helical (w) axis indices of an arc plane, as the interpreter maps them.
std::array<int, 3> planeAxes(Plane p) {
  switch (p) {
    case Plane::kXY: return {0, 1, 2};
    case Plane::kXZ: return {2, 0, 1};  // G18: u = Z, v = X, w = Y
    case Plane::kYZ: return {1, 2, 0};
  }
  return {0, 1, 2};
}

Vec3 fromAxes(const std::array<int, 3>& ax, double u, double v, double w) {
  double c[3] = {0, 0, 0};
  c[ax[0]] = u;
  c[ax[1]] = v;
  c[ax[2]] = w;
  return {c[0], c[1], c[2]};
}

// Tracks the per-axis displacement of each move, in the machine frame when one is given.
class Positions {
 public:
  explicit Positions(const std::optional<MachineFrame>& frame) : frame_(frame) {
    if (frame_) pos_ = {frame_->start.x, frame_->start.y, frame_->start.z};
  }

  // Signed displacement per axis; unknown[a] set when the move's length on axis a is unknown.
  Status displacement(const Motion& m, std::array<double, 3>& d, std::array<bool, 3>& unknown) {
    unknown = {false, false, false};
    if (frame_) {
      auto wcs = frame_->workOffsets.find(m.wcs);
      if (wcs == frame_->workOffsets.end())
        return invalid("line " + std::to_string(m.line) + ": work offset " + m.wcs + " not in the machine frame");
      double h = 0.0;
      if (m.tool != 0) {
        auto t = frame_->toolLengths.find(m.tool);
        if (t == frame_->toolLengths.end())
          return invalid("line " + std::to_string(m.line) + ": no tool length for T" + std::to_string(m.tool));
        h = t->second;
      }
      for (int a = 0; a < kAxes; ++a) {
        const double to = comp(m.to, a);
        double target = pos_[a];
        if (finite(to)) target = to + comp(wcs->second, a) + (a == 2 ? h : 0.0);
        else if (m.kind == MotionKind::kHome) target = 0.0;  // G28: machine zero
        d[a] = target - pos_[a];
        pos_[a] = target;
      }
      return Status::Ok();
    }
    for (int a = 0; a < kAxes; ++a) {
      const double f = comp(m.from, a), t = comp(m.to, a);
      d[a] = 0.0;
      if (finite(f) && finite(t)) d[a] = t - f;
      else if (finite(f) != finite(t)) unknown[a] = true;  // first move on the axis, or G28
    }
    return Status::Ok();
  }

 private:
  const std::optional<MachineFrame>& frame_;
  std::array<double, 3> pos_{0, 0, 0};
};

}  // namespace

const char* eventKindName(EventKind kind) {
  switch (kind) {
    case EventKind::kDwell: return "dwell";
    case EventKind::kProgramStop: return "program_stop";
    case EventKind::kOptionalStop: return "optional_stop";
    case EventKind::kCoolantOn: return "coolant_on";
    case EventKind::kSpindleReverse: return "spindle_reverse";
    case EventKind::kSameToolChange: return "same_tool_change";
    case EventKind::kToolChange: return "tool_change";
    case EventKind::kSpindleStart: return "spindle_start";
    case EventKind::kSpindleStop: return "spindle_stop";
    case EventKind::kSpindleSpeedChange: return "spindle_speed_change";
  }
  return "unknown";
}

Status validate(const CycleTimeModel& m) {
  for (int a = 0; a < kAxes; ++a) {
    const AxisModel& ax = m.axes[a];
    const std::string n = std::string("axes.") + kAxisName[a] + ".";
    if (ax.rapidRate && !(finite(*ax.rapidRate) && *ax.rapidRate > 0)) return invalid(n + "rapid_rate must be > 0");
    if (ax.maxFeed && !(finite(*ax.maxFeed) && *ax.maxFeed > 0)) return invalid(n + "max_feed must be > 0");
    if (ax.accel && !(*ax.accel > 0)) return invalid(n + "accel must be > 0 (or +inf)");
    if (ax.unknownDistance && !(finite(*ax.unknownDistance) && *ax.unknownDistance >= 0))
      return invalid(n + "unknown_distance must be >= 0");
  }
  const std::pair<const std::optional<double>*, const char*> times[] = {
      {&m.toolChangeSeconds, "tool_change_seconds"},
      {&m.spindleStartSeconds, "spindle_start_seconds"},
      {&m.spindleStopSeconds, "spindle_stop_seconds"},
      {&m.spindleSpeedChangeSeconds, "spindle_speed_change_seconds"},
      {&m.spindleReverseSeconds, "spindle_reverse_seconds"},
      {&m.coolantOnSeconds, "coolant_on_seconds"},
      {&m.stopSeconds, "stop_seconds"},
  };
  for (const auto& [v, name] : times)
    if (*v && !(finite(**v) && **v >= 0)) return invalid(std::string(name) + " must be >= 0");
  if (!(m.rapidOverride > 0 && m.rapidOverride <= 1)) return invalid("rapid_override must be in (0, 1]");
  if (!(m.feedOverride > 0 && m.feedOverride <= 2)) return invalid("feed_override must be in (0, 2]");
  if (!(finite(m.setting85MaxCornerRounding) && m.setting85MaxCornerRounding >= 0))
    return invalid("setting 85 (max corner rounding) must be >= 0");
  if (!(m.setting44MinFeedRadiusComp > 0 && m.setting44MinFeedRadiusComp <= 1))
    return invalid("setting 44 (min feed in radius comp) must be in (0, 1]");
  return Status::Ok();
}

Result<CycleTimeModel> modelFromMachine(const setup::MachineFile& file) {
  auto isPlaceholder = [&](const std::string& field) {
    for (const auto& p : file.placeholders)
      if (p.field == field) return true;
    return false;
  };
  CycleTimeModel m;
  const char* letters[kAxes] = {"X", "Y", "Z"};
  for (int a = 0; a < kAxes; ++a) {
    std::size_t index = file.machine.links.size();
    for (std::size_t i = 0; i < file.machine.links.size(); ++i)
      if (file.machine.links[i].address == letters[a]) index = i;
    if (index == file.machine.links.size())
      return invalid(std::string("machine has no joint addressed ") + letters[a]);
    const Joint& j = file.machine.links[index].joint;
    if (j.type != JointType::kLinear) return invalid(std::string("joint ") + letters[a] + " is not linear");
    const std::string base = "links[" + std::to_string(index) + "].joint.";
    if (j.rapidRate > 0 && !isPlaceholder(base + "rapid_rate")) m.axes[a].rapidRate = j.rapidRate;
    if (j.maxFeed > 0 && !isPlaceholder(base + "max_feed")) m.axes[a].maxFeed = j.maxFeed;
    if (j.max > j.min && !isPlaceholder(base + "min") && !isPlaceholder(base + "max"))
      m.axes[a].unknownDistance = (j.max - j.min) / 2.0;
    // Machine file "timing" (format 3): 0 = not given.
    const double accel = a == 0 ? file.timing.axisAcceleration.x
                         : a == 1 ? file.timing.axisAcceleration.y
                                  : file.timing.axisAcceleration.z;
    if (finite(accel) && accel > 0 && !isPlaceholder("timing.axis_acceleration") &&
        !isPlaceholder("timing.axis_acceleration[" + std::to_string(a) + "]"))
      m.axes[a].accel = accel;
  }
  auto timing = [&](double v, const char* key) -> std::optional<double> {
    if (!(finite(v) && v > 0) || isPlaceholder(std::string("timing.") + key)) return std::nullopt;
    return v;
  };
  m.toolChangeSeconds = timing(file.timing.toolChangeSeconds, "tool_change_seconds");
  m.spindleStartSeconds = timing(file.timing.spindleStartSeconds, "spindle_start_seconds");
  m.spindleStopSeconds = timing(file.timing.spindleStopSeconds, "spindle_stop_seconds");
  // Settings the control's codes act on, from the dialect the file means (RFC 0011 card C6): the
  // dwell's p_without_decimal, the tool change's skip_same_tool (the same value V4 follows at a
  // same-tool M06) and the optional stop's switch (M01 as the shop runs it). A value whose
  // setting is a placeholder is not a confirmed value: unset. No dialect: all unset.
  auto dialect = setup::machineDialect(file);
  auto setting = [&](std::string_view behaviour, std::string_view param) -> std::string {
    if (!dialect.ok()) return {};
    const controller::Resolved* r = setup::codeParam(*dialect.value(), behaviour, param);
    if (!r || r->value.kind != controller::ParamValue::Kind::kText) return {};
    if (!r->setting.empty() && isPlaceholder(setup::settingField(file, r->setting))) return {};
    return r->value.text;
  };
  auto onOff = [](const std::string& v) {
    return v == "on" ? setup::OnOffSetting::kOn : v == "off" ? setup::OnOffSetting::kOff : setup::OnOffSetting::kUnset;
  };
  const std::string dwellP = setting("dwell", "p_without_decimal");
  m.dwellPWithoutDecimal = dwellP == "milliseconds" ? setup::DwellPWithoutDecimal::kMilliseconds
                           : dwellP == "seconds"    ? setup::DwellPWithoutDecimal::kSeconds
                                                    : setup::DwellPWithoutDecimal::kUnset;
  m.skipSameToolChange = onOff(setting("tool.change", "skip_same_tool"));
  m.optionalStop = onOff(setting("program.optional_stop", "switch"));
  // Settings 10, 44, 57, 85: no keys in the machine file (format 3); shop defaults, as stubs.
  m.settingsAreStubs = true;
  return m;
}

MachineFrame machineFrameFromJob(const setup::JobFile& job) {
  MachineFrame f;
  for (const auto& w : job.workOffsets) f.workOffsets[w.code] = w.value;
  for (const auto& [h, reg] : job.lengthOffsets) f.toolLengths[h] = reg.total();
  return f;
}

Result<CycleTimeEstimate> estimateCycleTime(const std::vector<Motion>& motions,
                                            const CycleTimeModel& model,
                                            const CycleTimeInputs& inputs) {
  if (Status s = validate(model); !s.ok()) return s.error();
  const std::size_t n = motions.size();

  // 1. Events per gap: derived ones (tool, spindle) first, then the given ones.
  for (std::size_t i = 0; i < inputs.events.size(); ++i) {
    const TimedEvent& e = inputs.events[i];
    if (derivedKind(e.kind))
      return invalid(std::string("event ") + eventKindName(e.kind) + " is derived from the motions; do not pass it");
    if (e.beforeMotion > n) return invalid("event beforeMotion past the end of the motions");
    if (i > 0 && e.beforeMotion < inputs.events[i - 1].beforeMotion) return invalid("events not sorted by beforeMotion");
    if (e.kind == EventKind::kDwell && !(finite(e.dwellP) && e.dwellP >= 0))
      return invalid("line " + std::to_string(e.line) + ": dwell P must be >= 0");
  }
  std::vector<std::vector<TimedEvent>> gaps(n + 1);
  // Same-tool M06 (kSameToolChange) per gap. With skip_same_tool_change on the control skips it
  // (no time); off or unset (the longer estimate) it is a full tool change.
  const bool sameToolInFull = model.skipSameToolChange != setup::OnOffSetting::kOn;
  std::vector<std::vector<TimedEvent>> sameTool(n + 1);
  int sameToolSeen = 0;
  for (const TimedEvent& e : inputs.events)
    if (e.kind == EventKind::kSameToolChange) {
      ++sameToolSeen;
      if (sameToolInFull) {
        TimedEvent full = e;
        full.kind = EventKind::kToolChange;
        sameTool[e.beforeMotion].push_back(full);
      }
    }
  {
    int prevTool = inputs.initialTool;
    bool prevOn = false;
    double prevRpm = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const Motion& m = motions[i];
      auto add = [&](EventKind k) {
        TimedEvent e;
        e.kind = k;
        e.beforeMotion = i;
        e.line = m.line;
        e.program = m.program;
        gaps[i].push_back(e);
      };
      if (m.tool != prevTool) {
        add(EventKind::kToolChange);
        gaps[i].insert(gaps[i].end(), sameTool[i].begin(), sameTool[i].end());
        if (m.spindleOn) add(EventKind::kSpindleStart);  // M06 stops the spindle
      } else if (!sameTool[i].empty()) {
        // A same-tool M06 the control runs in full: a tool change, as above.
        gaps[i].insert(gaps[i].end(), sameTool[i].begin(), sameTool[i].end());
        if (m.spindleOn) add(EventKind::kSpindleStart);
      } else if (!prevOn && m.spindleOn) {
        add(EventKind::kSpindleStart);
      } else if (prevOn && !m.spindleOn) {
        add(EventKind::kSpindleStop);
      } else if (prevOn && m.spindleOn && m.spindleRpm != prevRpm) {
        add(EventKind::kSpindleSpeedChange);
      }
      prevTool = m.tool;
      prevOn = m.spindleOn;
      prevRpm = m.spindleRpm;
    }
    gaps[n].insert(gaps[n].end(), sameTool[n].begin(), sameTool[n].end());  // after the last motion
    for (const TimedEvent& e : inputs.events)
      if (e.kind != EventKind::kSameToolChange) gaps[e.beforeMotion].push_back(e);
  }

  Params p(model);
  if (sameToolSeen > 0 && model.skipSameToolChange == setup::OnOffSetting::kUnset)
    p.record("skip_same_tool_change", 0.0, "on/off",
             "skip_same_tool_change is unset in the machine file: an M06 of the tool already in the spindle is "
             "timed as a full tool change (the longer estimate)");
  const double rapidScale = std::min(model.rapidOverride, model.setting10LimitRapid50 ? 0.5 : 1.0);

  // 2. Per-motion geometry: rapid times now, feed segments for planning.
  std::vector<double> duration(n, 0.0);
  std::vector<int> feedIndex(n, -1);  // index into segs, -1 for rapids and zero-length moves
  std::vector<FeedSeg> segs;
  Positions positions(inputs.machineFrame);
  for (std::size_t i = 0; i < n; ++i) {
    const Motion& m = motions[i];
    std::array<double, 3> d{};
    std::array<bool, 3> unknown{};
    if (Status s = positions.displacement(m, d, unknown); !s.ok()) return s.error();
    for (int a = 0; a < kAxes; ++a)
      if (unknown[a]) d[a] = p.unknownDistance(a);

    if (m.kind == MotionKind::kRapid || m.kind == MotionKind::kHome) {
      double t = 0.0;
      for (int a = 0; a < kAxes; ++a) {
        const double da = std::fabs(d[a]);
        if (da <= kLengthEps) continue;
        t = std::max(t, restToRest(da, p.rapid(a) * rapidScale / 60.0, p.accel(a)));
      }
      if (t > 0 && model.settingsAreStubs)
        p.record("setting_10_limit_rapid_50", model.setting10LimitRapid50 ? 1.0 : 0.0, "on/off",
                 "Setting 10 (limit rapid to 50 %) is not in the machine file: the shop value is assumed");
      duration[i] = t;
      continue;
    }

    if (!(m.feed > 0) || !finite(m.feed))
      return invalid("line " + std::to_string(m.line) + ": feed move without a feed rate");
    double feed = m.feed * model.feedOverride / 60.0;  // mm/s
    FeedSeg seg;
    seg.motion = i;
    if (m.kind == MotionKind::kLinear) {
      const Vec3 dv{d[0], d[1], d[2]};
      seg.length = norm(dv);
      if (seg.length <= kLengthEps) continue;
      const Vec3 u = dv / seg.length;
      seg.vmax = feed;
      seg.accel = kInf;
      for (int a = 0; a < kAxes; ++a) {
        const double ua = std::fabs(comp(u, a));
        if (ua <= 1e-12) continue;
        seg.vmax = std::min(seg.vmax, p.maxFeed(a) / 60.0 / ua);
        seg.accel = std::min(seg.accel, p.accel(a) / ua);
      }
      seg.startDir = seg.endDir = u;
    } else {  // arc, in program coordinates
      const auto ax = planeAxes(m.plane);
      const double su = comp(m.from, ax[0]), sv = comp(m.from, ax[1]);
      const double eu = comp(m.to, ax[0]), ev = comp(m.to, ax[1]);
      const double cu = comp(m.center, ax[0]), cv = comp(m.center, ax[1]);
      const double sw = comp(m.from, ax[2]), ew = comp(m.to, ax[2]);
      if (!finite(su) || !finite(sv) || !finite(eu) || !finite(ev) || !finite(cu) || !finite(cv))
        return invalid("line " + std::to_string(m.line) + ": arc with unknown geometry");
      const double r = std::hypot(su - cu, sv - cv);
      const double a0 = std::atan2(sv - cv, su - cu), a1 = std::atan2(ev - cv, eu - cu);
      double sweep = m.ccw ? a1 - a0 : a0 - a1;
      if (sweep <= 0.0) sweep += 2.0 * std::numbers::pi;  // equal ends: full circle
      const double dw = (finite(sw) && finite(ew)) ? ew - sw : 0.0;
      const double arcLen = r * sweep;
      seg.length = std::hypot(arcLen, dw);
      if (seg.length <= kLengthEps) continue;
      // Setting 44: in cutter comp the programmed F holds on the programmed contour, so the
      // tool centre on an inside arc slows by r_centre / r_programmed, but not below the floor.
      if (m.cutterComp) {
        const double rp = std::hypot(comp(m.programmedTo, ax[0]) - cu, comp(m.programmedTo, ax[1]) - cv);
        if (finite(rp) && rp > kLengthEps && r < rp) {
          feed *= std::max(r / rp, model.setting44MinFeedRadiusComp);
          if (model.settingsAreStubs)
            p.record("setting_44_min_feed_radius_comp", model.setting44MinFeedRadiusComp, "fraction",
                     "Setting 44 (min feed in radius comp) is not in the machine file: the shop value is assumed");
        }
      }
      const double aLat = std::min(p.accel(ax[0]), p.accel(ax[1]));
      seg.vmax = std::min({feed, p.maxFeed(ax[0]) / 60.0, p.maxFeed(ax[1]) / 60.0, std::sqrt(aLat * r)});
      seg.accel = aLat;
      if (std::fabs(dw) > kLengthEps) {
        const double k = seg.length / std::fabs(dw);
        seg.vmax = std::min(seg.vmax, p.maxFeed(ax[2]) / 60.0 * k);
        seg.accel = std::min(seg.accel, p.accel(ax[2]) * k);
      }
      auto tangent = [&](double ang) {
        const double tu = m.ccw ? -std::sin(ang) : std::sin(ang);
        const double tv = m.ccw ? std::cos(ang) : -std::cos(ang);
        return normalized(fromAxes(ax, tu * arcLen, tv * arcLen, dw));
      };
      seg.startDir = tangent(a0);
      seg.endDir = tangent(a1);
    }
    if (!(seg.vmax > 0) || !finite(seg.length))
      return invalid("line " + std::to_string(m.line) + ": feed move with no usable speed");
    feedIndex[i] = static_cast<int>(segs.size());
    segs.push_back(seg);
  }

  // 3. Junction speeds between consecutive feed segments (chains), then a backward and a
  //    forward pass so every segment can reach its exit speed.
  //    junction[k] = speed entering segs[k]; exitSpeed[k] = speed leaving segs[k].
  const std::size_t ns = segs.size();
  std::vector<double> entry(ns, 0.0), exitV(ns, 0.0);
  for (std::size_t k = 1; k < ns; ++k) {
    const FeedSeg& a = segs[k - 1];
    const FeedSeg& b = segs[k];
    // Same chain only if nothing but zero-length feed moves lies between and no events.
    bool chained = true;
    for (std::size_t i = a.motion + 1; i <= b.motion && chained; ++i) {
      if (!gaps[i].empty()) chained = false;
      if (i < b.motion && (motions[i].kind == MotionKind::kRapid || motions[i].kind == MotionKind::kHome))
        chained = false;
    }
    if (!chained) continue;
    const double c = std::clamp(dot(a.endDir, b.startDir), -1.0, 1.0);
    double vj;
    if (c >= 1.0 - 1e-12) {
      vj = kInf;  // tangent: no corner
    } else {
      // Junction deviation (as in grbl) with Setting 85 as the allowed deviation.
      const double s = std::sqrt(0.5 * (1.0 + c));  // sin of half the interior angle
      const double aj = std::min(a.accel, b.accel);
      const double delta = model.setting85MaxCornerRounding;
      if (model.settingsAreStubs)
        p.record("setting_85_max_corner_rounding", delta, "mm",
                 "Setting 85 (max corner rounding) is not in the machine file: the shop value is assumed");
      if (s <= 0.0 || delta <= 0.0) vj = 0.0;
      else if (std::isinf(aj)) vj = kInf;
      else vj = std::sqrt(aj * delta * s / (1.0 - s));
    }
    const double v = std::min({vj, a.vmax, b.vmax});
    exitV[k - 1] = v;
    entry[k] = v;
  }
  auto reach = [](double v, double a, double L) { return std::isinf(a) ? kInf : std::sqrt(v * v + 2.0 * a * L); };
  for (std::size_t k = ns; k-- > 0;) {  // backward: can decelerate to the exit speed
    entry[k] = std::min(entry[k], reach(exitV[k], segs[k].accel, segs[k].length));
    if (k > 0) exitV[k - 1] = std::min(exitV[k - 1], entry[k]);
  }
  for (std::size_t k = 0; k < ns; ++k) {  // forward: can accelerate to the exit speed
    exitV[k] = std::min(exitV[k], reach(entry[k], segs[k].accel, segs[k].length));
    if (k + 1 < ns) entry[k + 1] = std::min(entry[k + 1], exitV[k]);
  }
  for (std::size_t k = 0; k < ns; ++k)
    duration[segs[k].motion] = segmentTime(segs[k].length, entry[k], exitV[k], segs[k].vmax, segs[k].accel);

  // 4. Timeline.
  CycleTimeEstimate out;
  out.motions.resize(n);
  std::map<int, std::size_t> toolSlot;
  auto toolTime = [&](int tool) -> TimeBreakdown& {
    auto [it, inserted] = toolSlot.try_emplace(tool, out.perTool.size());
    if (inserted) out.perTool.push_back(ToolTime{tool, {}});
    return out.perTool[it->second].breakdown;
  };
  auto eventSeconds = [&](const TimedEvent& e) -> double {
    switch (e.kind) {
      case EventKind::kToolChange:
        return p.value(model.toolChangeSeconds, "tool_change_seconds", kDefaultToolChangeSeconds, "M06 time not measured");
      case EventKind::kSpindleStart:
        return p.value(model.spindleStartSeconds, "spindle_start_seconds", kDefaultSpindleStartSeconds, "spindle run-up not measured");
      case EventKind::kSpindleStop:
        return p.value(model.spindleStopSeconds, "spindle_stop_seconds", kDefaultSpindleStopSeconds, "spindle stop not measured");
      case EventKind::kSpindleSpeedChange:
        return p.value(model.spindleSpeedChangeSeconds, "spindle_speed_change_seconds",
                       kDefaultSpindleSpeedChangeSeconds, "spindle speed change not measured");
      case EventKind::kSpindleReverse:
        return p.value(model.spindleReverseSeconds, "spindle_reverse_seconds", kDefaultSpindleReverseSeconds,
                       "spindle reversal not measured");
      case EventKind::kCoolantOn:
        return p.value(model.coolantOnSeconds, "coolant_on_seconds", kDefaultCoolantOnSeconds, "coolant delay not measured");
      case EventKind::kDwell: {
        if (e.dwellPHasDecimal) return e.dwellP;
        switch (model.dwellPWithoutDecimal) {
          case setup::DwellPWithoutDecimal::kMilliseconds: return e.dwellP / 1000.0;
          case setup::DwellPWithoutDecimal::kSeconds: return e.dwellP;
          case setup::DwellPWithoutDecimal::kUnset:
            p.record("dwell_p_without_decimal", 0.001, "s per P unit",
                    "G04 P without a decimal point read as milliseconds (control setting not confirmed)");
            return e.dwellP / 1000.0;
        }
        return e.dwellP / 1000.0;
      }
      case EventKind::kSameToolChange:  // never in gaps: converted above
        return 0.0;
      case EventKind::kProgramStop:
      case EventKind::kOptionalStop:
        if (e.kind == EventKind::kOptionalStop) {
          if (model.optionalStop == setup::OnOffSetting::kOff) return 0.0;
          // Listed only where the switch changes the number (stops not counted as zero).
          if (model.optionalStop == setup::OnOffSetting::kUnset && model.stopHandling != StopHandling::kCountZero)
            p.record("optional_stop", 1.0, "on/off",
                     "the Optional Stop switch is unset in the machine file: M01 is timed as a stop (the longer "
                     "estimate)");
        }
        if (model.stopHandling == StopHandling::kCountZero) return 0.0;
        return p.value(model.stopSeconds, "stop_seconds", kDefaultStopSeconds, "operator time at M00/M01 not measured");
    }
    return 0.0;
  };
  auto category = [](TimeBreakdown& b, EventKind k) -> double& {
    if (k == EventKind::kToolChange) return b.toolChange;
    if (k == EventKind::kDwell) return b.dwell;
    return b.other;
  };

  double clock = 0.0;
  for (std::size_t i = 0; i <= n; ++i) {
    const int tool = i < n ? motions[i].tool : (n > 0 ? motions[n - 1].tool : inputs.initialTool);
    for (const TimedEvent& e : gaps[i]) {
      const double t = eventSeconds(e);
      if (e.kind == EventKind::kToolChange) ++out.toolChanges;
      if (e.kind == EventKind::kProgramStop) ++out.programStops;
      if (e.kind == EventKind::kOptionalStop) ++out.optionalStops;
      out.events.push_back(EventTiming{e.kind, i, clock, t, tool, e.line, e.program});
      category(out.breakdown, e.kind) += t;
      category(toolTime(tool), e.kind) += t;
      clock += t;
    }
    if (i == n) break;
    const bool cutting = motions[i].kind == MotionKind::kLinear || motions[i].kind == MotionKind::kArc;
    out.motions[i] = MotionTiming{clock, duration[i]};
    (cutting ? out.breakdown.cutting : out.breakdown.rapid) += duration[i];
    TimeBreakdown& tb = toolTime(tool);
    (cutting ? tb.cutting : tb.rapid) += duration[i];
    clock += duration[i];
  }
  out.totalSeconds = clock;
  out.stubsUsed = p.used();
  if (!sameToolInFull) out.sameToolChangesSkipped = sameToolSeen;
  if (out.sameToolChangesSkipped > 0)
    out.notes.push_back(std::to_string(out.sameToolChangesSkipped) +
                        " M06 of the tool already in the spindle take no time (skip_same_tool_change is on)");

  const bool stopsZero = model.stopHandling == StopHandling::kCountZero;
  if (out.programStops > 0 && stopsZero)
    out.notes.push_back(std::to_string(out.programStops) + " M00 program stop(s) counted as zero seconds");
  if (out.optionalStops > 0 && (model.optionalStop == setup::OnOffSetting::kOff || stopsZero))
    out.notes.push_back(std::to_string(out.optionalStops) + " M01 optional stop(s) counted as zero seconds");
  bool unknownUsed = false;
  for (const auto& s : out.stubsUsed)
    if (s.field.ends_with(".unknown_distance")) unknownUsed = true;
  if (unknownUsed)
    out.notes.push_back("moves from or to an unknown position (first move, G28) use an assumed distance; "
                        "give a machine frame (work offsets, tool lengths) for their true length");
  return out;
}

double timeAt(const CycleTimeEstimate& e, std::size_t index, double fraction) {
  if (index >= e.motions.size()) return e.totalSeconds;
  const double f = std::clamp(fraction, 0.0, 1.0);
  return e.motions[index].start + f * e.motions[index].duration;
}

}  // namespace cam::sim::cycle_time
