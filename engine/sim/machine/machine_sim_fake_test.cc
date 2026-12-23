// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation (package V4) with the fake CollisionWorld: machine state, travel, fixture
// and machine contacts, fail-closed cases. Programs here do not need stock meshes (the fake
// models boxes, cylinders, and stepped tools only).
#include <cstdio>

#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {
// Line numbers: "%" is line 1, so the n-th string below is line n + 1.
const std::vector<std::string> kHeader = {"O0001", "G90 G17 G40 G49 G80 G21"};  // lines 2, 3

MachineSimResult run(const std::vector<std::string>& body, const SimOptions& o = {}, setup::Setup s = viseSetup()) {
  std::vector<std::string> lines = kHeader;
  lines.insert(lines.end(), body.begin(), body.end());
  auto r = runText(s, program(lines), fakeFactory(), o);
  if (!r.ok()) {
    MachineSimResult bad;
    Issue is;
    is.message = "run failed: " + r.error().message;
    bad.issues.push_back(is);
    return bad;
  }
  return r.value();
}
}  // namespace

CAM_TEST(MachineSimFake, AirProgramVerified) {
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "Z50.", "X60.",
                      "G91 G28 Z0.", "G90", "M30"});
  CAM_EXPECT(r.status == RunStatus::kVerified);
  CAM_EXPECT(r.simulatedMotions == r.interpretedMotions);
  CAM_EXPECT(r.interpretedMotions == 5);
  CAM_EXPECT(r.issues.empty());
  if (!r.issues.empty() || r.status != RunStatus::kVerified) std::printf("%s", describe(r).c_str());
}

CAM_TEST(MachineSimFake, RapidThroughJawOnItsLine) {
  const auto r = run({"T1 M06", "G00 G90 G54 X-40. Y-10. S8000 M03", "G43 H01 Z25. M08", "G00 Z-8.", "G00 X50.",
                      "G00 Z25.", "M30"});
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies.size() == 2 && is->bodies[0] == "flutes" && is->bodies[1] == "fixed jaw");
  CAM_EXPECT(is->workOffset == "G54" && is->lengthOffset == 1 && is->lengthOffsetValue == 95.0);
  CAM_EXPECT(is->tool == 1);
  // Contact where the tool edge (r = 5) reaches the jaw end at X-30: program X-35, machine X-385.
  CAM_ASSERT(is->axes.size() == 3);
  CAM_EXPECT_NEAR(is->axes[0].value, -385.0, 1e-5);
  CAM_EXPECT_NEAR(is->axes[1].value, -210.0, 1e-9);
  CAM_EXPECT_NEAR(is->axes[2].value, -400.0 + 95.0 - 8.0, 1e-9);
  for (const auto& x : r.issues) CAM_EXPECT(x.line >= 8);  // nothing reported before the fault
}

CAM_TEST(MachineSimFake, SpindleNoseIntoJaw) {
  const auto r = run({"T5 M06", "G00 G90 G54 X-75. Y30. S8000 M03", "G43 H05 Z25. M08", "G01 Z-80. F500.",
                      "G00 Z25.", "M30"});
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "spindle_nose" && is->bodies[1] == "fixed jaw");
  CAM_EXPECT(is->roles[0] == BodyRole::kSpindleBody);
  // Nose bottom (gauge line) reaches the jaw top Z-5: tip at Z-65.
  CAM_EXPECT_NEAR(is->axes[2].value, -400 + 60 - 65, 1e-5);
}

CAM_TEST(MachineSimFake, ZOverTravelFromWrongH) {
  auto s = viseSetup();
  s.job.lengthOffsets[1].geometry = 950.0;
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "Z5.", "M30"}, {}, s);
  const Issue* is = findIssue(r, IssueKind::kAxisOverTravel, 6);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->axis == "Z");
  CAM_EXPECT_NEAR(is->value, 575.0, 1e-9);
  CAM_EXPECT_NEAR(is->limit, 0.0, 1e-12);
  CAM_EXPECT(is->lengthOffsetValue == 950.0);
}

CAM_TEST(MachineSimFake, XOverTravelFromWrongG54) {
  auto s = viseSetup();
  s.job.workOffsets[0].value.x = -850.0;
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "M30"}, {}, s);
  const Issue* is = findIssue(r, IssueKind::kAxisOverTravel, 5);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->axis == "X");
  CAM_EXPECT_NEAR(is->value, -800.0, 1e-9);
  CAM_EXPECT_NEAR(is->limit, -762.0, 1e-12);
}

CAM_TEST(MachineSimFake, SpindleOffWhileFeeding) {
  const auto r = run({"T1 M06", "G00 G90 G54 X120. Y30. S8000 M03", "G43 H01 Z25. M08", "Z5.", "M05",
                      "G01 Z-2. F300.", "G00 Z25.", "M30"});
  CAM_EXPECT(findIssue(r, IssueKind::kSpindleOffFeed, 9) != nullptr);
}

CAM_TEST(MachineSimFake, NoToolChangeCannotVerify) {
  const auto r = run({"G00 G90 G54 X50. Y30.", "M30"});
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 4) != nullptr);
  CAM_EXPECT(r.simulatedMotions == 0 && r.interpretedMotions == 1);
}

// A9: the first XY rapid after M06 is simulated from the machine position.
CAM_TEST(MachineSimFake, FirstRapidAfterToolChangeIsSwept) {
  auto s = viseSetup();
  // A tall post between the tool-change position and the first point, reaching above the tool
  // tip at tool-change height (tip at setup Z 305).
  setup::FixtureSpec post;
  post.name = "tall post";
  post.kind = setup::FixtureKind::kPlate;
  post.shape.kind = setup::ShapeKind::kBox;
  post.shape.box = Box3{{150, 90, -100}, {200, 140, 400}};
  s.job.fixtures.push_back(post);
  SimOptions moveXY;
  moveXY.toolChangeXY = ToolChangeXY::kMoveToToolChangePosition;
  // From machine (0, 0) to X50 Y30 (machine -300, -170): the straight path crosses the post
  // (setup X 350 -> 50, Y 200 -> 30).
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "M30"}, moveXY, s);
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 5);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[1] == "tall post");
  // With X/Y unknown after M06 (default), the same move cannot be cleared by vertical
  // separation: cannot verify, never a pass.
  const auto u = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "M30"}, {}, s);
  CAM_EXPECT(u.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(u, IssueKind::kCannotVerify, 5) != nullptr);
  // Without the post the default passes by vertical separation.
  const auto ok = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "M30"});
  CAM_EXPECT(ok.status == RunStatus::kVerified);
  CAM_EXPECT(!ok.assumptions.empty());
}

// A10: G28 returns are simulated through the intermediate point to machine zero.
CAM_TEST(MachineSimFake, G28ReturnIsSwept) {
  auto s = viseSetup();
  setup::FixtureSpec bridge;  // something above the work, below machine Z home
  bridge.name = "bridge";
  bridge.kind = setup::FixtureKind::kPlate;
  bridge.shape.kind = setup::ShapeKind::kBox;
  bridge.shape.box = Box3{{40, 20, 200}, {60, 40, 210}};
  s.job.fixtures.push_back(bridge);
  const auto r = run({"T1 M06", "G00 G90 G54 X120. Y30. S8000 M03", "G43 H01 Z25. M08", "X50.", "G91 G28 Z0.", "G90",
                      "M30"},
                     {}, s);
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[1] == "bridge");
  // G28 at program start (Z only) is modelled: Z goes to machine zero.
  const auto h = run({"G91 G28 Z0.", "G90", "T1 M06", "G00 G90 G54 X50. Y30.", "M30"});
  CAM_EXPECT(h.status == RunStatus::kVerified);
  if (h.status != RunStatus::kVerified) std::printf("%s", describe(h).c_str());
}

// G28 without axis words: the interpreter homes every axis; V4 sweeps straight, dog-leg and
// Z-first paths to machine zero.
CAM_TEST(MachineSimFake, G28WithoutAxisWordsHomesEveryAxis) {
  const auto r = run({"T1 M06", "G00 G90 G54 X120. Y30. S8000 M03", "G43 H01 Z25.", "G28", "M30"});
  if (r.status != RunStatus::kVerified) std::printf("%s", describe(r).c_str());
  CAM_EXPECT(r.status == RunStatus::kVerified);
  CAM_EXPECT(r.simulatedMotions == r.interpretedMotions);
  CAM_ASSERT(!r.sweptPaths.empty());
  const SweptPath& p = r.sweptPaths.back();
  CAM_EXPECT(p.kind == PathKind::kHome && p.line == 7);
  CAM_ASSERT(p.joints.size() == 2);
  CAM_EXPECT_NEAR(p.joints[0].x, -230.0, 1e-9);
  CAM_EXPECT_NEAR(p.joints[0].y, -170.0, 1e-9);
  CAM_EXPECT_NEAR(p.joints[0].z, -400.0 + 95.0 + 25.0, 1e-9);
  CAM_EXPECT(p.joints[1] == (Vec3{0, 0, 0}));
  // Alternates: the dog-leg (axes at equal rapid rates: X/Y/Z arrive at different times) and Z first.
  CAM_ASSERT(p.alternates.size() == 2);
  CAM_EXPECT(p.alternates[1].size() == 3 && p.alternates[1][1] == (Vec3{-230.0, -170.0, 0.0}));
  // Something hanging over the start point, below Z home, is found on the way home.
  auto s = viseSetup();
  setup::FixtureSpec hook;
  hook.name = "hook";
  hook.kind = setup::FixtureKind::kPlate;
  hook.shape.kind = setup::ShapeKind::kBox;
  hook.shape.box = Box3{{100, 20, 280}, {135, 40, 290}};   // over X120 Y30, setup Z 280..290
  s.job.fixtures.push_back(hook);
  const auto h = run({"T1 M06", "G00 G90 G54 X250. Y30. S8000 M03", "G43 H01 Z25.", "X120.", "G28", "M30"}, {}, s);
  const Issue* hit = findIssue(h, IssueKind::kFixtureContact, 8);
  CAM_ASSERT(hit != nullptr);
  CAM_EXPECT(hit->bodies[1] == "hook");
  for (const auto& is : h.issues) CAM_EXPECT(is.line == 8);
}

CAM_TEST(MachineSimFake, IncrementalAfterToolChangeCannotVerify) {
  // G91 left on across M06: the interpreter's X is not where the machine is.
  const auto r = run({"T1 M06", "G00 G90 G54 X120. Y30. S8000 M03", "G43 H01 Z25.", "G91 G28 Z0.", "T5 M06",
                      "G00 X20. Y20.", "G90", "M30"});
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 9) != nullptr);
}

CAM_TEST(MachineSimFake, CycleRightAfterToolChangeCannotVerify) {
  const auto r = run({"T3 M06", "G00 G90 G54 X50. Y30. S2000 M03", "G81 Z-5. R2. F100.", "G80", "M30"});
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 6) != nullptr);
}

CAM_TEST(MachineSimFake, G43WithoutZThenXYCannotVerify) {
  const auto r = run({"T1 M06", "G00 G90 G54 X120. Y30. S8000 M03", "G43 H01 Z25.", "G43 H05", "X110.", "M30"});
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 8) != nullptr);
}

CAM_TEST(MachineSimFake, PeckIntoViseBase) {
  // Flat 6.8 mm "drill" (the fake models flat tools) at X120, beside the part: the feed down
  // to Z-45 passes the jaw end? No: X120 Y30 is above the vise base (X -30..130), so the vise
  // base top at Z-30 is reached by the feed.
  const auto r = run({"T3 M06", "G00 G90 G54 X120. Y30. S2000 M03", "G43 H03 Z25. M08", "G83 Z-45. R2. Q5. F150.",
                      "G80", "G00 Z25.", "M30"});
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "flutes" && is->bodies[1] == "vise base");
  CAM_EXPECT_NEAR(is->axes[2].value, -400 + 115 - 30, 1e-5);
}

CAM_TEST(MachineSimFake, ArcThroughJawFoundOnArcLine) {
  // Full circle of radius 30 around (50, 10) at Z-8: dips to Y-20 + 5 tool radius into the jaw.
  const auto r = run({"T1 M06", "G00 G90 G54 X80. Y10. S8000 M03", "G43 H01 Z25. M08", "Z-8.",
                      "G02 X80. Y10. I-30. J0. F500.", "G00 Z25.", "M30"});
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[1] == "fixed jaw");
}

CAM_TEST(MachineSimFake, NearMissIsAWarning) {
  // Rapid 1 mm above the jaw tops (Z-5) outside the part: near miss, still "verified".
  const auto r = run({"T1 M06", "G00 G90 G54 X-20. Y-10. S8000 M03", "G43 H01 Z25. M08", "G00 Z-4.", "X120.",
                      "G00 Z25.", "M30"});
  const Issue* is = findIssue(r, IssueKind::kNearMiss, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->severity == Severity::kWarning);
  CAM_EXPECT_NEAR(is->distance, 1.0, 1e-5);
  CAM_EXPECT(r.status == RunStatus::kVerified);
}

CAM_TEST(MachineSimFake, PlaceholderMachineCannotVerify) {
  auto s = viseSetup();
  s.machine.placeholders.push_back({"links[1].joint.min", "not measured"});
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30.", "M30"}, {}, s);
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
}

CAM_TEST(MachineSimFake, DeterministicAcrossRuns) {
  const std::vector<std::string> body = {"T1 M06", "G00 G90 G54 X-40. Y-10. S8000 M03", "G43 H01 Z25. M08", "G00 Z-8.",
                                         "G00 X50.", "G02 X80. Y10. I15. J10. F500.", "G00 Z25.", "M30"};
  const auto a = run(body), b = run(body);
  CAM_ASSERT(a.issues.size() == b.issues.size());
  for (std::size_t i = 0; i < a.issues.size(); ++i) {
    CAM_EXPECT(a.issues[i].message == b.issues[i].message);
    CAM_EXPECT(a.issues[i].distance == b.issues[i].distance);
  }
  CAM_EXPECT(a.assumptions == b.assumptions);
}

// Table tool setter (H = S + L, G54 Z from the setter top): the same physical setup as viseSetup
// must give the same results, and part zero sits at machine Z = G54.z + S.
namespace {
setup::Setup tableSetterSetup(double s) {
  auto v = viseSetup();
  v.job.toolLengthReference = {setup::ToolLengthReferenceKind::kTableSetter, s};
  v.job.workOffsets[0].value.z = -400.0 - s;
  for (auto& [n, r] : v.job.lengthOffsets) r.geometry += s;
  v.job.lengthCheckTolerance = 0.01;
  return v;
}
}  // namespace

CAM_TEST(MachineSimFake, TableSetterPlacesPartZeroLikeToolLength) {
  const std::vector<std::string> peck = {"T3 M06", "G00 G90 G54 X120. Y30. S2000 M03", "G43 H03 Z25. M08",
                                         "G83 Z-45. R2. Q5. F150.", "G80", "G00 Z25.", "M30"};
  const auto base = run(peck);
  const auto setter = run(peck, {}, tableSetterSetup(-305.0));
  const Issue* a = findIssue(base, IssueKind::kFixtureContact, 7);
  const Issue* b = findIssue(setter, IssueKind::kFixtureContact, 7);
  CAM_ASSERT(a != nullptr && b != nullptr);
  CAM_EXPECT(a->bodies == b->bodies);
  // Machine Z at the contact: G54.z + H + Z = (-400 + 305) + (-305 + 115) + (-30), as before.
  CAM_EXPECT_NEAR(b->axes[2].value, a->axes[2].value, 1e-9);
  CAM_EXPECT(findIssue(setter, IssueKind::kToolLengthMismatch, 6) == nullptr);
  // An air program verifies with the setter setup too.
  const auto air = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "Z50.", "X60.",
                        "G91 G28 Z0.", "G90", "M30"},
                       {}, tableSetterSetup(-305.0));
  if (air.status != RunStatus::kVerified) std::printf("%s", describe(air).c_str());
  CAM_EXPECT(air.status == RunStatus::kVerified);
}

CAM_TEST(MachineSimFake, WrongHIsAToolLengthMismatchOnTheG43Line) {
  auto s = tableSetterSetup(-305.0);
  s.job.lengthOffsets[1].geometry -= 3.0;  // H1 touched off 3 mm short: the real tip goes 3 mm low
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "Z50.", "M30"}, {}, s);
  const Issue* is = findIssue(r, IssueKind::kToolLengthMismatch, 6);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->severity == Severity::kError);
  CAM_EXPECT_NEAR(is->value, 92.0, 1e-9);   // H - S
  CAM_EXPECT_NEAR(is->limit, 95.0, 1e-9);   // gauge length
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  // A wrong setter top Z is caught the same way.
  auto t = tableSetterSetup(-305.0);
  t.job.toolLengthReference.setterTopZ = -300.0;
  const auto w = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "M30"}, {}, t);
  CAM_EXPECT(findIssue(w, IssueKind::kToolLengthMismatch, 6) != nullptr);
  CAM_EXPECT(w.status != RunStatus::kVerified);
}

// The shop's reference-tool scheme (Haimer T9, H = L - Lref, G54 Z with the Haimer on the part)
// is the same physical setup as viseSetup: same contacts at the same machine Z.
CAM_TEST(MachineSimFake, ReferenceToolPlacesPartZeroLikeToolLength) {
  const double L = 150.0;
  auto ref = viseSetup();
  ref.job.toolLengthReference = {setup::ToolLengthReferenceKind::kReferenceTool, 0.0, 9, L};
  ref.job.workOffsets[0].value.z = -400.0 + L;
  for (auto& [n, r] : ref.job.lengthOffsets) r.geometry -= L;
  ref.job.lengthCheckTolerance = 0.01;
  const std::vector<std::string> peck = {"T3 M06", "G00 G90 G54 X120. Y30. S2000 M03", "G43 H03 Z25. M08",
                                         "G83 Z-45. R2. Q5. F150.", "G80", "G00 Z25.", "M30"};
  const auto base = run(peck);
  const auto r = run(peck, {}, ref);
  const Issue* a = findIssue(base, IssueKind::kFixtureContact, 7);
  const Issue* b = findIssue(r, IssueKind::kFixtureContact, 7);
  CAM_ASSERT(a != nullptr && b != nullptr);
  CAM_EXPECT(a->bodies == b->bodies);
  CAM_EXPECT_NEAR(b->axes[2].value, a->axes[2].value, 1e-9);
  CAM_EXPECT(findIssue(r, IssueKind::kToolLengthMismatch, 6) == nullptr);
  // H1 touched off 3 mm short: caught on the G43 line, with the reference length in the message.
  ref.job.lengthOffsets[1].geometry -= 3.0;
  const auto w = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "Z50.", "M30"}, {}, ref);
  const Issue* is = findIssue(w, IssueKind::kToolLengthMismatch, 6);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->message.find("plus reference tool length 150") != std::string::npos);
  CAM_EXPECT(w.status != RunStatus::kVerified);
}

CAM_TEST(MachineSimFake, JobPlaceholderCannotVerify) {
  auto s = viseSetup();
  s.job.placeholders.push_back({"work_offsets.G54", "not read off the control"});
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30.", "M30"}, {}, s);
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
}

// Setting 49 (skip same tool change): an M06 for the tool already in the spindle.
CAM_TEST(MachineSimFake, SkipSameToolChangeSetting49) {
  const std::vector<std::string> body = {"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "T1 M06",
                                         "G00 X60.", "M30"};
  SimOptions stay;
  stay.toolChangeXY = ToolChangeXY::kStay;
  // ON: nothing moves; the X move continues from the known position at Z25.
  auto on = viseSetup();
  on.machine.profile.skipSameToolChange = setup::OnOffSetting::kOn;
  const auto a = run(body, stay, on);
  if (a.status != RunStatus::kVerified) std::printf("%s", describe(a).c_str());
  CAM_EXPECT(a.status == RunStatus::kVerified);
  CAM_EXPECT(a.toolChangeMoves == 0);
  // OFF: the full tool-change retract is simulated.
  auto off = viseSetup();
  off.machine.profile.skipSameToolChange = setup::OnOffSetting::kOff;
  const auto b = run(body, stay, off);
  CAM_EXPECT(b.toolChangeMoves == 1);
  CAM_EXPECT(b.status == RunStatus::kVerified);
  // Unset: the retract is swept in case it happens, then Z is unknown: the next move cannot be
  // cleared (fail closed).
  const auto c = run(body, stay, viseSetup());
  CAM_EXPECT(c.toolChangeMoves == 1);
  CAM_EXPECT(c.status == RunStatus::kCannotVerify);
  if (!findIssue(c, IssueKind::kCannotVerify, 8)) std::printf("%s", describe(c).c_str());
  CAM_EXPECT(findIssue(c, IssueKind::kCannotVerify, 8) != nullptr);  // the X move after M06
  // A different tool is always a real tool change, whatever Setting 49 says.
  const auto d = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "T5 M06", "M30"}, stay, on);
  CAM_EXPECT(d.toolChangeMoves == 1);
}
