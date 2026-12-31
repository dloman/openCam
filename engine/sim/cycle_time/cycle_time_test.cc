// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Tests for the V8 cycle-time estimate. Analytic cases use exact formulas (tolerance 1e-9 s);
// the corpus cases run the V6 interpreter on fixtures/gcode/haas_corpus end to end.
#include <cmath>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "engine/sim/cycle_time/calibration.h"
#include "engine/sim/cycle_time/cycle_time.h"
#include "engine/sim/cycle_time/program_events.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace cam::sim::cycle_time {
namespace {

using namespace ::cam::sim::testdialect;

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTol = 1e-9;

// Every rate set (mm/min), accelerations as given, every timing value set to zero: no stubs.
CycleTimeModel model(double rapid = 6000.0, double maxFeed = 6000.0, double accel = kInf) {
  CycleTimeModel m;
  for (auto& a : m.axes) {
    a.rapidRate = rapid;
    a.maxFeed = maxFeed;
    a.accel = accel;
    a.unknownDistance = 0.0;
  }
  m.toolChangeSeconds = 0.0;
  m.spindleStartSeconds = 0.0;
  m.spindleStopSeconds = 0.0;
  m.spindleSpeedChangeSeconds = 0.0;
  m.spindleReverseSeconds = 0.0;
  m.coolantOnSeconds = 0.0;
  m.stopSeconds = 0.0;
  m.dwellPWithoutDecimal = setup::DwellPWithoutDecimal::kMilliseconds;
  return m;
}

Motion rapid(Vec3 a, Vec3 b, int tool = 1) {
  Motion m;
  m.kind = MotionKind::kRapid;
  m.from = a;
  m.to = b;
  m.programmedTo = b;
  m.tool = tool;
  return m;
}

Motion line(Vec3 a, Vec3 b, double feed, int tool = 1) {
  Motion m = rapid(a, b, tool);
  m.kind = MotionKind::kLinear;
  m.feed = feed;
  return m;
}

Motion arc(Vec3 a, Vec3 b, Vec3 c, bool ccw, double feed) {
  Motion m = line(a, b, feed);
  m.kind = MotionKind::kArc;
  m.center = c;
  m.ccw = ccw;
  return m;
}

double total(const std::vector<Motion>& ms, const CycleTimeModel& m, const CycleTimeInputs& in = {}) {
  auto r = estimateCycleTime(ms, m, in);
  if (!r.ok()) return -1.0;
  return r.value().totalSeconds;
}

bool hasStub(const CycleTimeEstimate& e, const std::string& field) {
  for (const auto& s : e.stubsUsed)
    if (s.field == field) return true;
  return false;
}

// ------------------------------------------------------------------ rapids

CAM_TEST(CycleTime, RapidWithoutAccel) {
  // 100 mm at 6000 mm/min = 100 mm/s: 1 s.
  CAM_EXPECT_NEAR(total({rapid({0, 0, 0}, {100, 0, 0})}, model()), 1.0, kTol);
}

CAM_TEST(CycleTime, RapidWithAccel) {
  // v = 100 mm/s, a = 1000 mm/s^2: reaches v (needs v^2/a = 10 mm): t = d/v + v/a = 1.1 s.
  CAM_EXPECT_NEAR(total({rapid({0, 0, 0}, {100, 0, 0})}, model(6000, 6000, 1000)), 1.1, kTol);
  // 4 mm never reaches v: triangle, t = 2 sqrt(d/a).
  CAM_EXPECT_NEAR(total({rapid({0, 0, 0}, {4, 0, 0})}, model(6000, 6000, 1000)), 2 * std::sqrt(0.004), kTol);
}

CAM_TEST(CycleTime, DogLegRapidIsSlowestAxis) {
  // Axes move independently: (100, 50) takes as long as the 100 mm X move alone, not the
  // straight-line 111.8 mm at 100 mm/s.
  const CycleTimeModel m = model();
  CAM_EXPECT_NEAR(total({rapid({0, 0, 0}, {100, 50, 0})}, m), 1.0, kTol);
  CAM_EXPECT_NEAR(total({rapid({0, 0, 0}, {100, 50, 0})}, m), total({rapid({0, 0, 0}, {100, 0, 0})}, m), kTol);
  const double straight = total({line({0, 0, 0}, {100, 50, 0}, 6000)}, m);
  CAM_EXPECT_NEAR(straight, std::hypot(100.0, 50.0) / 100.0, kTol);
  // Slower Y (50 mm/s) now limits: 80 mm on Y takes 1.6 s.
  CycleTimeModel slowY = m;
  slowY.axes[1].rapidRate = 3000.0;
  CAM_EXPECT_NEAR(total({rapid({0, 0, 0}, {100, 80, 0})}, slowY), 1.6, kTol);
}

CAM_TEST(CycleTime, RapidOverrideAndSetting10) {
  const std::vector<Motion> ms{rapid({0, 0, 0}, {100, 0, 0})};
  CycleTimeModel m = model();
  m.rapidOverride = 0.25;
  CAM_EXPECT_NEAR(total(ms, m), 4.0, kTol);
  m.rapidOverride = 1.0;
  m.setting10LimitRapid50 = true;  // limit at 50 %
  CAM_EXPECT_NEAR(total(ms, m), 2.0, kTol);
  m.rapidOverride = 0.25;          // below the limit: override wins
  CAM_EXPECT_NEAR(total(ms, m), 4.0, kTol);
}

// ------------------------------------------------------------------ feeds

CAM_TEST(CycleTime, FeedSegmentThatNeverReachesFeed) {
  // 1 mm at F6000 (100 mm/s), a = 1000: peak sqrt(a L) = 31.6 mm/s < 100: t = 2 sqrt(L/a).
  CAM_EXPECT_NEAR(total({line({0, 0, 0}, {1, 0, 0}, 6000)}, model(6000, 6000, 1000)), 2 * std::sqrt(0.001), kTol);
}

CAM_TEST(CycleTime, FeedLimitedByAxisMaxFeed) {
  // F6000 along X with X max feed 3000 mm/min: 50 mm/s, 100 mm takes 2 s.
  CAM_EXPECT_NEAR(total({line({0, 0, 0}, {100, 0, 0}, 6000)}, model(6000, 3000)), 2.0, kTol);
  // Diagonal at 45 degrees: each axis sees v / sqrt(2), so v may reach 50 sqrt(2) mm/s.
  const double d = 100.0;
  CAM_EXPECT_NEAR(total({line({0, 0, 0}, {d, d, 0}, 6000)}, model(6000, 3000)),
                  std::hypot(d, d) / (50.0 * std::sqrt(2.0)), kTol);
}

CAM_TEST(CycleTime, FeedOverride) {
  const std::vector<Motion> ms{line({0, 0, 0}, {10, 0, 0}, 600)};
  CycleTimeModel m = model();
  CAM_EXPECT_NEAR(total(ms, m), 1.0, kTol);
  m.feedOverride = 0.5;
  CAM_EXPECT_NEAR(total(ms, m), 2.0, kTol);
  m.feedOverride = 2.0;
  CAM_EXPECT_NEAR(total(ms, m), 0.5, kTol);
}

CAM_TEST(CycleTime, ArcLengthOverFeed) {
  // Quarter circle r = 10 at F600 (10 mm/s): 5 pi mm, pi/2 s.
  const std::vector<Motion> ms{arc({10, 0, 0}, {0, 10, 0}, {0, 0, 0}, true, 600)};
  CAM_EXPECT_NEAR(total(ms, model()), std::numbers::pi / 2, kTol);
  // The same quarter the other way round (cw) is three quarters long.
  CAM_EXPECT_NEAR(total({arc({10, 0, 0}, {0, 10, 0}, {0, 0, 0}, false, 600)}, model()), 1.5 * std::numbers::pi, kTol);
  // Full circle (same start and end).
  CAM_EXPECT_NEAR(total({arc({10, 0, 0}, {10, 0, 0}, {0, 0, 0}, true, 600)}, model()), 2 * std::numbers::pi, kTol);
  // a = 5 mm/s^2: centripetal limit sqrt(a r) = sqrt(50) < 10 mm/s; trapezoid at that speed.
  const double v = std::sqrt(50.0), L = 5 * std::numbers::pi;
  CAM_EXPECT_NEAR(total(ms, model(6000, 6000, 5)), L / v + v / 5.0, kTol);
}

CAM_TEST(CycleTime, HelicalArc) {
  // Full turn r = 10 in XY rising 10 mm in Z at F600: length hypot(20 pi, 10).
  const std::vector<Motion> ms{arc({10, 0, 0}, {10, 0, 10}, {0, 0, 0}, true, 600)};
  CAM_EXPECT_NEAR(total(ms, model()), std::hypot(20 * std::numbers::pi, 10.0) / 10.0, kTol);
}

CAM_TEST(CycleTime, ArcInXZPlane) {
  // G18 quarter circle r = 5 about the origin: 2.5 pi mm at F300 (5 mm/s).
  Motion m = arc({5, 0, 0}, {0, 0, 5}, {0, 0, 0}, false, 300);
  m.plane = Plane::kXZ;
  CAM_EXPECT_NEAR(total({m}, model()), std::numbers::pi / 2, kTol);
}

CAM_TEST(CycleTime, Setting44InsideArcInComp) {
  // Programmed R10 arc, tool-centre R4 (inside): centre feed F * 4/10 = 0.4 F, floored at 50 %.
  Motion m = arc({4, 0, 0}, {0, 4, 0}, {0, 0, 0}, true, 600);
  m.cutterComp = true;
  m.programmedTo = {0, 10, 0};
  const double L = 2 * std::numbers::pi;  // quarter of r = 4
  CycleTimeModel md = model();
  CAM_EXPECT_NEAR(total({m}, md), L / 5.0, kTol);  // 50 % of 10 mm/s
  md.setting44MinFeedRadiusComp = 0.1;
  CAM_EXPECT_NEAR(total({m}, md), L / 4.0, kTol);  // 40 %
  // Outside arc (centre radius larger than programmed): F unchanged.
  m.programmedTo = {0, 2, 0};
  CAM_EXPECT_NEAR(total({m}, md), L / 10.0, kTol);
}

// ------------------------------------------------------------------ junctions

CAM_TEST(CycleTime, CollinearSegmentsCarrySpeed) {
  const CycleTimeModel m = model(6000, 6000, 1000);
  const double one = total({line({0, 0, 0}, {100, 0, 0}, 6000)}, m);
  const double two = total({line({0, 0, 0}, {50, 0, 0}, 6000), line({50, 0, 0}, {100, 0, 0}, 6000)}, m);
  CAM_EXPECT_NEAR(one, 1.1, kTol);
  CAM_EXPECT_NEAR(two, one, kTol);
}

CAM_TEST(CycleTime, CornerSpeedFromSetting85) {
  const std::vector<Motion> ms{line({0, 0, 0}, {100, 0, 0}, 6000), line({100, 0, 0}, {100, 100, 0}, 6000)};
  CycleTimeModel m = model(6000, 6000, 1000);
  // Setting 85 = 0: full stop at the corner: two rest-to-rest moves.
  m.setting85MaxCornerRounding = 0.0;
  const double stop = total(ms, m);
  CAM_EXPECT_NEAR(stop, 2.2, kTol);
  // 90 degree corner, delta = 0.254: v_j = sqrt(a delta s / (1 - s)), s = sin 45.
  m.setting85MaxCornerRounding = 0.254;
  const double s = std::sqrt(0.5);
  const double vj = std::sqrt(1000 * 0.254 * s / (1 - s));
  // Each leg: accelerate 0 -> 100 mm/s, cruise, decelerate 100 -> vj (or the mirror image).
  const double leg = 100.0 / 1000 + (100.0 - vj) / 1000 + (100.0 - 5.0 - (1e4 - vj * vj) / 2000) / 100.0;
  CAM_EXPECT_NEAR(total(ms, m), 2 * leg, kTol);
  CAM_EXPECT(total(ms, m) < stop);
  // A reversal always stops.
  const std::vector<Motion> back{line({0, 0, 0}, {100, 0, 0}, 6000), line({100, 0, 0}, {0, 0, 0}, 6000)};
  CAM_EXPECT_NEAR(total(back, m), 2.2, kTol);
}

CAM_TEST(CycleTime, RapidBetweenFeedsStops) {
  const CycleTimeModel m = model(6000, 6000, 1000);
  const std::vector<Motion> ms{line({0, 0, 0}, {50, 0, 0}, 6000), rapid({50, 0, 0}, {50, 0, 0}),
                               line({50, 0, 0}, {100, 0, 0}, 6000)};
  CAM_EXPECT_NEAR(total(ms, m), 2 * (0.5 + 0.1), kTol);
}

// ------------------------------------------------------------------ events

CAM_TEST(CycleTime, ToolChangesCountedFromMotions) {
  CycleTimeModel m = model();
  m.toolChangeSeconds.reset();  // stub
  std::vector<Motion> ms;
  for (int t : {1, 1, 2, 2, 1}) ms.push_back(rapid({0, 0, 0}, {0, 0, 0}, t));
  auto r = estimateCycleTime(ms, m);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().toolChanges == 3);
  CAM_EXPECT_NEAR(r.value().totalSeconds, 3 * kDefaultToolChangeSeconds, kTol);
  CAM_EXPECT_NEAR(r.value().breakdown.toolChange, 3 * kDefaultToolChangeSeconds, kTol);
  CAM_EXPECT(hasStub(r.value(), "tool_change_seconds"));
  // Tool 1 already in the spindle: the first M06 is skipped (Setting 49).
  m.toolChangeSeconds = 5.0;
  CycleTimeInputs in;
  in.initialTool = 1;
  auto r2 = estimateCycleTime(ms, m, in);
  CAM_ASSERT(r2.ok());
  CAM_EXPECT(r2.value().toolChanges == 2);
  CAM_EXPECT_NEAR(r2.value().totalSeconds, 10.0, kTol);
  CAM_EXPECT(!hasStub(r2.value(), "tool_change_seconds"));
  // Per tool, in order of first use; a tool change belongs to the incoming tool.
  CAM_ASSERT(r2.value().perTool.size() == 2);
  CAM_EXPECT(r2.value().perTool[0].tool == 1 && r2.value().perTool[1].tool == 2);
  CAM_EXPECT_NEAR(r2.value().perTool[0].breakdown.toolChange, 5.0, kTol);
  CAM_EXPECT_NEAR(r2.value().perTool[1].breakdown.toolChange, 5.0, kTol);
}

// Inventory gap 1: a same-tool M06 (kSameToolChange) follows skip_same_tool_change, as V4 does:
// on -> no time; off -> a full tool change (plus the spindle start after it); unset -> as off
// (the longer estimate) and listed as a stub.
CAM_TEST(CycleTime, SameToolChangeFollowsSkipSetting) {
  std::vector<Motion> ms{rapid({0, 0, 0}, {60, 0, 0}, 1), rapid({60, 0, 0}, {0, 0, 0}, 1)};
  for (auto& mo : ms) {
    mo.spindleOn = true;
    mo.spindleRpm = 1000;
  }
  CycleTimeInputs in;
  in.initialTool = 1;
  TimedEvent same;
  same.kind = EventKind::kSameToolChange;
  same.beforeMotion = 1;
  same.line = 7;
  in.events = {same};
  // Rapids 6000 mm/min, no accel: each rapid 0.6 s; the spindle start before motion 0 is 2 s.
  CycleTimeModel m = model();
  m.toolChangeSeconds = 4.0;
  m.spindleStartSeconds = 2.0;

  m.skipSameToolChange = setup::OnOffSetting::kOn;
  auto on = estimateCycleTime(ms, m, in);
  CAM_ASSERT(on.ok());
  CAM_EXPECT_NEAR(on.value().totalSeconds, 1.2 + 2.0, kTol);
  CAM_EXPECT(on.value().toolChanges == 0 && on.value().sameToolChangesSkipped == 1);
  CAM_EXPECT(on.value().events.size() == 1);  // the first spindle start only
  CAM_EXPECT(!hasStub(on.value(), "skip_same_tool_change"));
  bool noted = false;
  for (const auto& n : on.value().notes) noted = noted || n.find("skip_same_tool_change is on") != std::string::npos;
  CAM_EXPECT(noted);

  m.skipSameToolChange = setup::OnOffSetting::kOff;
  auto off = estimateCycleTime(ms, m, in);
  CAM_ASSERT(off.ok());
  CAM_EXPECT_NEAR(off.value().totalSeconds, 1.2 + 2.0 + 4.0 + 2.0, kTol);
  CAM_EXPECT(off.value().toolChanges == 1 && off.value().sameToolChangesSkipped == 0);
  CAM_EXPECT_NEAR(off.value().breakdown.toolChange, 4.0, kTol);
  CAM_EXPECT_NEAR(off.value().breakdown.other, 4.0, kTol);
  CAM_ASSERT(off.value().events.size() == 3);
  CAM_EXPECT(off.value().events[1].kind == EventKind::kToolChange && off.value().events[1].line == 7);
  CAM_EXPECT(off.value().events[1].beforeMotion == 1);
  CAM_EXPECT(off.value().events[2].kind == EventKind::kSpindleStart);
  CAM_EXPECT(!hasStub(off.value(), "skip_same_tool_change"));

  m.skipSameToolChange = setup::OnOffSetting::kUnset;
  auto unset = estimateCycleTime(ms, m, in);
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(unset.value().totalSeconds == off.value().totalSeconds);
  CAM_EXPECT(hasStub(unset.value(), "skip_same_tool_change"));
  CAM_EXPECT(CycleTimeModel{}.skipSameToolChange == setup::OnOffSetting::kUnset);

  // After the last motion, and together with a real change in the same gap.
  in.events[0].beforeMotion = 2;
  m.skipSameToolChange = setup::OnOffSetting::kOff;
  CAM_EXPECT_NEAR(total(ms, m, in), 1.2 + 2.0 + 4.0, kTol);  // no motion after it: no spindle start
  ms[1].tool = 2;
  in.events[0].beforeMotion = 1;
  auto both = estimateCycleTime(ms, m, in);
  CAM_ASSERT(both.ok());
  CAM_EXPECT(both.value().toolChanges == 2);
  CAM_EXPECT_NEAR(both.value().totalSeconds, 1.2 + 2.0 + 8.0 + 2.0, kTol);
}

CAM_TEST(CycleTime, SpindleEvents) {
  CycleTimeModel m = model();
  m.spindleStartSeconds = 2.0;
  m.spindleStopSeconds = 1.0;
  m.spindleSpeedChangeSeconds = 0.5;
  m.toolChangeSeconds = 4.0;
  auto mk = [](int tool, bool on, double rpm) {
    Motion x = rapid({0, 0, 0}, {0, 0, 0}, tool);
    x.spindleOn = on;
    x.spindleRpm = rpm;
    return x;
  };
  // start, speed change, stop, tool change (+ start, the spindle was on at M06), nothing.
  const std::vector<Motion> ms{mk(1, true, 1000), mk(1, true, 2000), mk(1, false, 2000), mk(2, true, 3000),
                               mk(2, true, 3000)};
  CycleTimeInputs in;
  in.initialTool = 1;
  auto r = estimateCycleTime(ms, m, in);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r.value().totalSeconds, 2.0 + 0.5 + 1.0 + 4.0 + 2.0, kTol);
  CAM_EXPECT_NEAR(r.value().breakdown.other, 5.5, kTol);
  CAM_EXPECT(r.value().stubsUsed.empty());
}

CAM_TEST(CycleTime, Dwell) {
  const std::vector<Motion> ms{rapid({0, 0, 0}, {100, 0, 0})};
  CycleTimeModel m = model();
  CycleTimeInputs in;
  in.initialTool = 1;  // no tool change
  TimedEvent d;
  d.kind = EventKind::kDwell;
  d.beforeMotion = 1;
  d.dwellP = 1.5;
  in.events = {d};
  CAM_EXPECT_NEAR(total(ms, m, in), 2.5, kTol);
  // P1500 without a decimal point: milliseconds, or seconds per the control.
  in.events[0].dwellP = 1500;
  in.events[0].dwellPHasDecimal = false;
  CAM_EXPECT_NEAR(total(ms, m, in), 2.5, kTol);
  m.dwellPWithoutDecimal = setup::DwellPWithoutDecimal::kSeconds;
  CAM_EXPECT_NEAR(total(ms, m, in), 1501.0, kTol);
  // Unset: read as milliseconds and reported as a stub.
  m.dwellPWithoutDecimal = setup::DwellPWithoutDecimal::kUnset;
  auto r = estimateCycleTime(ms, m, in);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r.value().breakdown.dwell, 1.5, kTol);
  CAM_EXPECT(hasStub(r.value(), "dwell_p_without_decimal"));
  // The dwell after the rapid starts when the rapid ends.
  CAM_ASSERT(r.value().events.size() == 1);
  CAM_EXPECT_NEAR(r.value().events[0].start, 1.0, kTol);
}

CAM_TEST(CycleTime, ProgramAndOptionalStops) {
  const std::vector<Motion> ms{rapid({0, 0, 0}, {100, 0, 0})};
  CycleTimeModel m = model();
  CycleTimeInputs in;
  TimedEvent s0, s1;
  s0.kind = EventKind::kProgramStop;
  s1.kind = EventKind::kOptionalStop;
  in.events = {s0, s1};
  auto r = estimateCycleTime(ms, m, in);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r.value().totalSeconds, 1.0, kTol);
  CAM_EXPECT(r.value().programStops == 1 && r.value().optionalStops == 1);
  CAM_EXPECT(r.value().notes.size() == 2);
  // Switch unset (the default) but stops count as zero: the switch changes nothing, not listed.
  CAM_EXPECT(!hasStub(r.value(), "optional_stop"));
  m.stopHandling = StopHandling::kFixedSeconds;
  m.stopSeconds = 30.0;
  m.optionalStop = setup::OnOffSetting::kOff;
  auto off = estimateCycleTime(ms, m, in);
  CAM_ASSERT(off.ok());
  CAM_EXPECT_NEAR(off.value().totalSeconds, 31.0, kTol);  // M01 switch off: no time
  CAM_EXPECT(!hasStub(off.value(), "optional_stop"));
  m.optionalStop = setup::OnOffSetting::kOn;
  auto on = estimateCycleTime(ms, m, in);
  CAM_ASSERT(on.ok());
  CAM_EXPECT_NEAR(on.value().totalSeconds, 61.0, kTol);
  CAM_EXPECT(!hasStub(on.value(), "optional_stop"));
  // Unset: the longer estimate (as on), stated.
  m.optionalStop = setup::OnOffSetting::kUnset;
  auto unset = estimateCycleTime(ms, m, in);
  CAM_ASSERT(unset.ok());
  CAM_EXPECT_NEAR(unset.value().totalSeconds, 61.0, kTol);
  CAM_EXPECT(hasStub(unset.value(), "optional_stop"));
  // No M01 in the program: nothing listed.
  in.events.pop_back();
  auto none = estimateCycleTime(ms, m, in);
  CAM_ASSERT(none.ok());
  CAM_EXPECT(!hasStub(none.value(), "optional_stop"));
}

CAM_TEST(CycleTime, RejectsBadInputs) {
  CycleTimeModel m = model();
  CycleTimeInputs in;
  TimedEvent e;
  e.kind = EventKind::kToolChange;  // derived kinds are not inputs
  in.events = {e};
  CAM_EXPECT(!estimateCycleTime({}, m, in).ok());
  in.events[0].kind = EventKind::kDwell;
  in.events[0].beforeMotion = 2;  // past the end
  CAM_EXPECT(!estimateCycleTime({rapid({0, 0, 0}, {1, 0, 0})}, m, in).ok());
  m.rapidOverride = 0.0;
  CAM_EXPECT(!validate(m).ok());
  m = model();
  m.axes[0].accel = 0.0;
  CAM_EXPECT(!validate(m).ok());
  m = model();
  CAM_EXPECT(!estimateCycleTime({line({0, 0, 0}, {1, 0, 0}, 0.0)}, m).ok());
}

// ------------------------------------------------------------------ stubs and machine frame

CAM_TEST(CycleTime, StubsListedOnlyWhenUsed) {
  CycleTimeModel m;  // everything unset
  CycleTimeInputs in;
  in.initialTool = 1;  // no tool change
  auto r = estimateCycleTime({rapid({0, 0, 0}, {100, 0, 0})}, m, in);
  CAM_ASSERT(r.ok());
  // Only X moved, no events: X rapid rate and acceleration.
  CAM_ASSERT(r.value().stubsUsed.size() == 2);
  CAM_EXPECT(r.value().stubsUsed[0].field == "axes.x.accel");
  CAM_EXPECT(r.value().stubsUsed[1].field == "axes.x.rapid_rate");
  CAM_EXPECT_NEAR(r.value().totalSeconds,
                  100.0 / (kDefaultRapidRate / 60) + (kDefaultRapidRate / 60) / kDefaultAccel, kTol);
}

CAM_TEST(CycleTime, UnknownPositionsUseMachineFrame) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  // First move from an unknown position, then G28 Z.
  Motion first = rapid({nan, nan, nan}, {10, 20, nan});
  Motion down = rapid({10, 20, nan}, {10, 20, 5});
  Motion home = rapid({10, 20, 5}, {10, 20, nan});
  home.kind = MotionKind::kHome;
  const std::vector<Motion> ms{first, down, home};
  CycleTimeModel m = model();
  // Without a frame: unknown axes use unknown_distance (set to 50 mm here).
  for (auto& a : m.axes) a.unknownDistance = 50.0;
  CAM_EXPECT_NEAR(total(ms, m), 0.5 + 0.5 + 0.5, kTol);
  // With a frame: G54 at (-300, -200, -400), H1 = 100; start at machine zero.
  MachineFrame f;
  f.workOffsets["G54"] = {-300, -200, -400};
  f.toolLengths[1] = 100;
  CycleTimeInputs in;
  in.machineFrame = f;
  // first: X 0 -> -290 (2.9 s), Y 0 -> -180; down: Z 0 -> 5 - 400 + 100 = -295 (2.95 s); home: back (2.95 s).
  CAM_EXPECT_NEAR(total(ms, m, in), 2.9 + 2.95 + 2.95, kTol);
  in.machineFrame->toolLengths.clear();
  CAM_EXPECT(!estimateCycleTime(ms, m, in).ok());  // H for T1 missing
}

// ------------------------------------------------------------------ properties

CAM_TEST(CycleTimeProperty, MonotonicInLengthAndFeed) {
  const CycleTimeModel m = model(25400, 12700, 2500);
  double prev = 0.0;
  for (int i = 1; i <= 200; ++i) {
    const double L = 0.05 * i * i;
    const double t = total({line({0, 0, 0}, {L, L / 3, -L / 7}, 2000)}, m);
    CAM_EXPECT(t > prev);
    prev = t;
  }
  prev = kInf;
  for (int i = 1; i <= 100; ++i) {
    const double f = 50.0 * i;
    const double t = total({line({0, 0, 0}, {30, 10, 0}, f), line({30, 10, 0}, {30, 40, 0}, f),
                            arc({30, 40, 0}, {20, 50, 0}, {20, 40, 0}, true, f)}, m);
    CAM_EXPECT(t <= prev);
    prev = t;
  }
}

CAM_TEST(CycleTimeProperty, MotionStartsAreCumulative) {
  const CycleTimeModel m = model(25400, 12700, 2500);
  const std::vector<Motion> ms{rapid({0, 0, 50}, {10, 0, 5}), line({10, 0, 5}, {10, 0, -2}, 300),
                               line({10, 0, -2}, {40, 0, -2}, 800), arc({40, 0, -2}, {50, 10, -2}, {40, 10, -2}, true, 800),
                               rapid({50, 10, -2}, {50, 10, 50})};
  auto r = estimateCycleTime(ms, m);
  CAM_ASSERT(r.ok());
  const auto& e = r.value();
  double clock = 0.0;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    CAM_EXPECT_NEAR(e.motions[i].start, clock, 1e-12);
    clock += e.motions[i].duration;
  }
  CAM_EXPECT_NEAR(e.totalSeconds, clock, 1e-12);
  CAM_EXPECT_NEAR(e.breakdown.total(), e.totalSeconds, 1e-9);
  CAM_EXPECT_NEAR(timeAt(e, ms.size() - 1, 1.0), e.totalSeconds, 1e-12);
  CAM_EXPECT_NEAR(timeAt(e, 1, 0.5), e.motions[1].start + 0.5 * e.motions[1].duration, 1e-12);
}

// ------------------------------------------------------------------ machine file

CAM_TEST(CycleTimeMachine, ModelFromShopMachineFile) {
  const std::string text = ::cam::testing::readDataFile("fixtures/hsim/machines/shop_haas_vmc.machine.json");
  CAM_ASSERT(!text.empty());
  auto file = setup::parseMachineFile(text);
  CAM_ASSERT(file.ok());
  // Version 4 files: the settings are read through the profile they name (attached by the caller).
  const std::string profile = ::cam::testing::readDataFile("controllers/haas_classic.controller.json");
  CAM_ASSERT(setup::attachControllerProfile(file.value(), profile).ok());
  auto m = modelFromMachine(file.value());
  CAM_ASSERT(m.ok());
  // Rates and travels are placeholders in the shop file: they stay stubs.
  CAM_EXPECT(!m.value().axes[0].rapidRate && !m.value().axes[2].maxFeed && !m.value().axes[1].unknownDistance);
  CAM_EXPECT(m.value().dwellPWithoutDecimal == setup::DwellPWithoutDecimal::kUnset);
  // Its timing values are placeholders too: every one stays a stub.
  CAM_EXPECT(!m.value().axes[0].accel && !m.value().axes[2].accel);
  CAM_EXPECT(!m.value().toolChangeSeconds && !m.value().spindleStartSeconds && !m.value().spindleStopSeconds);
  CAM_EXPECT(m.value().settingsAreStubs);
  CAM_EXPECT(m.value().skipSameToolChange == setup::OnOffSetting::kOn);  // shop Setting 49
  CAM_EXPECT(m.value().optionalStop == setup::OnOffSetting::kUnset);      // shop file: not confirmed

  const std::string test = ::cam::testing::readDataFile("fixtures/hsim/machines/test_vmc.machine.json");
  auto tf = setup::parseMachineFile(test);
  CAM_ASSERT(tf.ok());
  CAM_ASSERT(setup::attachControllerProfile(tf.value(), profile).ok());
  auto tm = modelFromMachine(tf.value());
  CAM_ASSERT(tm.ok());
  CAM_EXPECT(tm.value().axes[0].rapidRate.has_value() && *tm.value().axes[0].rapidRate > 0);
  CAM_EXPECT(tm.value().axes[0].unknownDistance.has_value());
  CAM_EXPECT(tm.value().dwellPWithoutDecimal == setup::DwellPWithoutDecimal::kMilliseconds);
  // "timing" (since format 3) is read when it is not a placeholder.
  CAM_EXPECT(tm.value().axes[0].accel && *tm.value().axes[0].accel == 2500.0);
  CAM_EXPECT(tm.value().axes[2].accel && *tm.value().axes[2].accel == 2500.0);
  CAM_EXPECT(tm.value().toolChangeSeconds && *tm.value().toolChangeSeconds == 4.2);
  CAM_EXPECT(tm.value().spindleStartSeconds && *tm.value().spindleStartSeconds == 2.0);
  CAM_EXPECT(tm.value().spindleStopSeconds && *tm.value().spindleStopSeconds == 1.5);
  CAM_EXPECT(!tm.value().spindleReverseSeconds && !tm.value().coolantOnSeconds);  // no key: stubs
  CAM_EXPECT(tm.value().settingsAreStubs);
  CAM_EXPECT(tm.value().skipSameToolChange == setup::OnOffSetting::kOff);
  CAM_EXPECT(tm.value().optionalStop == setup::OnOffSetting::kOn);

  // One axis placeholder, 0 = not given, and a placeholder timing value.
  setup::MachineFile edited = tf.value();
  edited.placeholders.push_back({"timing.axis_acceleration[1]", "Y not measured"});
  edited.placeholders.push_back({"timing.spindle_stop_seconds", "not timed"});
  edited.timing.axisAcceleration.z = 0.0;
  edited.timing.toolChangeSeconds = 0.0;
  auto em = modelFromMachine(edited);
  CAM_ASSERT(em.ok());
  CAM_EXPECT(em.value().axes[0].accel && !em.value().axes[1].accel && !em.value().axes[2].accel);
  CAM_EXPECT(!em.value().toolChangeSeconds && !em.value().spindleStopSeconds && em.value().spindleStartSeconds);
  // A placeholder skip_same_tool_change is not a confirmed value: unset (the longer estimate).
  // (version 4 file: the settings are controller_settings.<name>)
  edited.placeholders.push_back({"controller_settings.skip_same_tool_change", "not confirmed"});
  edited.placeholders.push_back({"controller_settings.optional_stop", "not confirmed"});
  auto pm = modelFromMachine(edited);
  CAM_ASSERT(pm.ok());
  CAM_EXPECT(pm.value().skipSameToolChange == setup::OnOffSetting::kUnset);
  CAM_EXPECT(pm.value().optionalStop == setup::OnOffSetting::kUnset);
  // The settings come through the dialect (card C6): a version 4 file whose profile was not
  // attached has none, so every one is unset.
  auto bare = setup::parseMachineFile(test);
  CAM_ASSERT(bare.ok());
  auto bm = modelFromMachine(bare.value());
  CAM_ASSERT(bm.ok());
  CAM_EXPECT(bm.value().skipSameToolChange == setup::OnOffSetting::kUnset &&
             bm.value().optionalStop == setup::OnOffSetting::kUnset &&
             bm.value().dwellPWithoutDecimal == setup::DwellPWithoutDecimal::kUnset);
}

// Settings the machine file does not give are listed as stubs when the estimate uses them.
CAM_TEST(CycleTimeMachine, SettingsListedAsStubsWhenNotInTheFile) {
  CycleTimeModel m = model(6000, 6000, 1000);
  // A rapid and two feed moves with a 90 degree corner between them.
  const std::vector<Motion> ms{rapid({0, 0, 10}, {0, 0, 0}), line({0, 0, 0}, {10, 0, 0}, 600),
                               line({10, 0, 0}, {10, 10, 0}, 600)};
  auto shop = estimateCycleTime(ms, m);
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(!hasStub(shop.value(), "setting_10_limit_rapid_50") && !hasStub(shop.value(), "setting_85_max_corner_rounding"));
  m.settingsAreStubs = true;
  auto stub = estimateCycleTime(ms, m);
  CAM_ASSERT(stub.ok());
  CAM_EXPECT(hasStub(stub.value(), "setting_10_limit_rapid_50") && hasStub(stub.value(), "setting_85_max_corner_rounding"));
  CAM_EXPECT(!hasStub(stub.value(), "setting_44_min_feed_radius_comp"));  // no comp arc
  CAM_EXPECT(stub.value().totalSeconds == shop.value().totalSeconds);    // same values, only listed
}

// ------------------------------------------------------------------ program scan and corpus

CAM_TEST(ProgramEvents, InterpreterEventsPlacedBetweenMotions) {
  const std::string prog =
      "%\nO1\nG21 G90 G54 G17\nT1 M06\nG00 X0 Y0 S1000 M03\nG43 H01 Z10. M08\nG01 Z-1. F100.\n"
      "G04 P1.5\nM01\nG04 P250\nG00 Z10.\nM04\nG01 X5. F100.\nM00\nM30\n%\n";
  InterpOptions opt = haasTestOptions();
  opt.mainProgramName = "O1";
  // Switch off: M01 does not stop the spindle, so M04 reverses it (with the switch on or unknown
  // the interpreter stops the spindle at M01 and M04 is a start, not a reversal).
  changeSettings(opt, {{"optional_stop", setting("off")}});
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const auto& ms = r.value().motions;
  const EventScan scan = eventsFromInterpreter(r.value());
  CAM_ASSERT(scan.events.size() == 6);
  CAM_EXPECT(scan.warnings.empty());
  // M08 shares its line with the Z10 rapid (motion 1); M codes act after the motion (Haas), so
  // the coolant comes on before motion 2.
  CAM_EXPECT(scan.events[0].kind == EventKind::kCoolantOn && scan.events[0].beforeMotion == 2);
  CAM_EXPECT(scan.events[1].kind == EventKind::kDwell && scan.events[1].dwellP == 1.5 && scan.events[1].dwellPHasDecimal);
  CAM_EXPECT(scan.events[1].beforeMotion == 3);
  CAM_EXPECT(scan.events[2].kind == EventKind::kOptionalStop);
  CAM_EXPECT(scan.events[3].kind == EventKind::kDwell && !scan.events[3].dwellPHasDecimal);
  CAM_EXPECT(scan.events[4].kind == EventKind::kSpindleReverse && scan.events[4].beforeMotion == 4);
  CAM_EXPECT(scan.events[5].kind == EventKind::kProgramStop && scan.events[5].beforeMotion == ms.size());

  CycleTimeModel m = model();
  auto est = estimateProgram(prog, opt, m);
  CAM_ASSERT(est.ok());
  CAM_EXPECT_NEAR(est.value().estimate.breakdown.dwell, 1.75, kTol);
  CAM_EXPECT(est.value().estimate.programStops == 1);
}

// eventsFromInterpreter passes an M06 of the tool already in the spindle (spindle tool known) as
// kSameToolChange, by V4's rule; other M06 stay derived from the motions.
CAM_TEST(ProgramEvents, SameToolM06) {
  const std::string prog =
      "O1\nG21 G90 G54 G17\nT1 M06\nG00 X0 Y0 Z10. S1000 M03\nT1 M06\nS1000 M03\nG00 X10.\n"
      "T2 M06\nS1000 M03\nG00 X0.\nM30\n";
  InterpOptions opt = haasTestOptions();
  opt.mainProgramName = "O1";
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  EventScan scan = eventsFromInterpreter(r.value());
  int same = 0;
  for (const auto& e : scan.events)
    if (e.kind == EventKind::kSameToolChange) {
      ++same;
      CAM_EXPECT(e.line == 5 && e.beforeMotion == 1);
    }
  CAM_EXPECT(same == 1);
  // With T1 already in the spindle at the start the first M06 is a same-tool change too.
  scan = eventsFromInterpreter(r.value(), 1);
  same = 0;
  for (const auto& e : scan.events) same += e.kind == EventKind::kSameToolChange;
  CAM_EXPECT(same == 2);

  CycleTimeModel m = model();
  m.toolChangeSeconds = 4.0;
  m.skipSameToolChange = setup::OnOffSetting::kOn;
  auto skipped = estimateProgram(prog, opt, m);
  CAM_ASSERT(skipped.ok());
  CAM_EXPECT(skipped.value().estimate.toolChanges == 2);  // T1 and T2 loaded
  m.skipSameToolChange = setup::OnOffSetting::kOff;
  auto full = estimateProgram(prog, opt, m);
  CAM_ASSERT(full.ok());
  CAM_EXPECT(full.value().estimate.toolChanges == 3);
  CAM_EXPECT_NEAR(full.value().estimate.totalSeconds - skipped.value().estimate.totalSeconds, 4.0, kTol);
}

InterpOptions corpusOptions(const std::string& name) {
  InterpOptions o = haasTestOptions();
  o.mainProgramName = name;
  o.dOffsets[1] = 10.0;
  changeSettings(o, {{"d_offset_measure", setting("diameter")}});
  changeSettings(o, {{"comp_startup", setting("type_a")}, {"comp_style", setting("fanuc")}});
  return o;
}

void expectConsistent(const CycleTimeEstimate& e, std::size_t motions) {
  CAM_EXPECT(e.motions.size() == motions);
  CAM_EXPECT(std::isfinite(e.totalSeconds) && e.totalSeconds > 0);
  CAM_EXPECT_NEAR(e.breakdown.total(), e.totalSeconds, 1e-9);
  double perTool = 0.0;
  for (const auto& t : e.perTool) perTool += t.breakdown.total();
  CAM_EXPECT_NEAR(perTool, e.totalSeconds, 1e-9);
  for (std::size_t i = 1; i < e.motions.size(); ++i) CAM_EXPECT(e.motions[i].start >= e.motions[i - 1].start);
}

CAM_TEST(CycleTimeCorpus, PocketWithCutterComp) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00104_pocket_arc_corners.nc");
  CAM_ASSERT(!prog.empty());
  CycleTimeModel m;  // shop state today: everything a stub
  m.dwellPWithoutDecimal = setup::DwellPWithoutDecimal::kUnset;
  MachineFrame f;
  f.workOffsets["G54"] = {-350, -200, -400};
  f.toolLengths[1] = 95;
  CycleTimeInputs in;
  in.machineFrame = f;
  auto r = estimateProgram(prog, corpusOptions("O00104"), m, in);
  CAM_ASSERT(r.ok());
  const CycleTimeEstimate& e = r.value().estimate;
  expectConsistent(e, r.value().interp.motions.size());
  CAM_EXPECT(e.toolChanges == 1);
  CAM_EXPECT(e.breakdown.cutting > 0 && e.breakdown.rapid > 0);
  CAM_EXPECT(hasStub(e, "tool_change_seconds") && hasStub(e, "spindle_start_seconds") &&
             hasStub(e, "coolant_on_seconds") && hasStub(e, "axes.x.accel"));
  CAM_EXPECT(!hasStub(e, "axes.x.unknown_distance"));  // machine frame given
  // Cutting: the wall is about 2 * (50 + 30) + 4 * (pi/2 * 3) mm at F300 plus the plunge and
  // lead moves; at least the wall length over the feed.
  CAM_EXPECT(e.breakdown.cutting > (160 + 6 * std::numbers::pi) / 5.0);
  // Deterministic.
  auto r2 = estimateProgram(prog, corpusOptions("O00104"), m, in);
  CAM_ASSERT(r2.ok());
  CAM_EXPECT(r2.value().estimate.totalSeconds == e.totalSeconds);
}

CAM_TEST(CycleTimeCorpus, LocalSubroutineDrilling) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00102_local_sub_drill.nc");
  CAM_ASSERT(!prog.empty());
  CycleTimeModel m = model(25400, 12700, 2500);
  m.toolChangeSeconds = 4.0;
  m.spindleStartSeconds = 2.0;
  auto r = estimateProgram(prog, corpusOptions("O00102"), m);
  CAM_ASSERT(r.ok());
  const CycleTimeEstimate& e = r.value().estimate;
  expectConsistent(e, r.value().interp.motions.size());
  CAM_EXPECT(e.toolChanges == 2);
  CAM_EXPECT_NEAR(e.breakdown.toolChange, 8.0, kTol);
  CAM_EXPECT_NEAR(e.breakdown.other, 4.0, kTol);  // two spindle starts, coolant 0
  CAM_ASSERT(e.perTool.size() == 2);
  CAM_EXPECT(e.perTool[0].tool == 2 && e.perTool[1].tool == 3);
  // The 6.8 drill pecks 12 mm deep at F120 in four holes: cutting time is at least 4 * 12 / 2 s.
  CAM_EXPECT(e.perTool[1].breakdown.cutting >= 24.0);
  // Events come from the interpreter, so M97 calls need no approximate placement.
  for (const auto& n : e.notes) CAM_EXPECT(n.find("M97") == std::string::npos);
}

// Events inside subprograms and tapping reversals reach the estimate (the old text scan missed
// both); the hole-bottom dwell of G82 counts as dwell.
CAM_TEST(ProgramEvents, SubprogramDwellAndTapReversals) {
  const std::string prog =
      "O1\nG21 G90 G54 G17\nT1 M06\nG00 X0 Y0 Z10. S500 M03\nM98 P2000\n"
      "G98 G84 X5. Y5. Z-6. R2. F625.\nG80 G00 Z20.\nM30\n";
  InterpOptions opt = haasTestOptions();
  opt.mainProgramName = "O1";
  opt.subprograms[2000] = "O2000\nG98 G82 X1. Y1. Z-2. R2. P0.5 F100.\nG80 G00 Z10.\nM99\n";
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const EventScan scan = eventsFromInterpreter(r.value());
  int dwells = 0, reversals = 0;
  for (const auto& e : scan.events) {
    if (e.kind == EventKind::kDwell) {
      ++dwells;
      CAM_EXPECT(e.program == "O2000" && e.dwellP == 0.5 && e.dwellPHasDecimal);
    }
    reversals += e.kind == EventKind::kSpindleReverse;
  }
  CAM_EXPECT(dwells == 1 && reversals == 2);
  CycleTimeModel m = model();
  m.spindleReverseSeconds = 0.25;
  auto est = estimateProgram(prog, opt, m);
  CAM_ASSERT(est.ok());
  CAM_EXPECT_NEAR(est.value().estimate.breakdown.dwell, 0.5, kTol);
  CAM_EXPECT_NEAR(est.value().estimate.breakdown.other, 0.5, kTol);  // two reversals, every other value 0
}

// ------------------------------------------------------------------ calibration

CAM_TEST(Calibration, RatiosAndTarget) {
  std::vector<StopwatchSample> s{{"A", 110, 100}, {"B", 95, 100}, {"C", 100, 100}, {"D", 102, 100}, {"E", 91, 100}};
  auto r = compareToStopwatch(s);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r.value().rows[0].ratio, 1.1, 1e-12);
  CAM_EXPECT_NEAR(r.value().rows[1].errorPercent, -5.0, 1e-9);
  CAM_EXPECT_NEAR(r.value().meanRatio, (1.1 + 0.95 + 1.0 + 1.02 + 0.91) / 5, 1e-12);
  CAM_EXPECT_NEAR(r.value().worstErrorPercent, 10.0, 1e-9);
  CAM_EXPECT(r.value().withinTolerance == 5 && r.value().meetsTarget);
  s[4].estimatedSeconds = 85;
  auto r2 = compareToStopwatch(s);
  CAM_ASSERT(r2.ok());
  CAM_EXPECT(!r2.value().meetsTarget && r2.value().withinTolerance == 4);
  CAM_EXPECT_NEAR(r2.value().worstErrorPercent, -15.0, 1e-9);
  s.pop_back();
  s[3].estimatedSeconds = 100;
  CAM_EXPECT(!compareToStopwatch(s).value().meetsTarget);  // fewer than five programs
  CAM_EXPECT(!compareToStopwatch({}).ok());
  CAM_EXPECT(!compareToStopwatch({{"Z", 10, 0}}).ok());
}

}  // namespace
}  // namespace cam::sim::cycle_time
