// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Worked examples for reference/11 section 6. Expected values computed by hand from the
// formulas in feeds.h (n = 1000 Vc / (pi D), vf = fz z n, ...).
#include "engine/tools/feeds.h"

#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

namespace cam::tools {
namespace {

const MachineDefinition kUnlimited{};

CAM_TEST(Feeds, FlatEndMillSlot) {
  // 10 mm, 3 flutes, Vc 300, fz 0.05: n = 300000 / (10 pi) = 9549.297, vf = 0.15 n = 1432.394.
  const Tool t = fixtures::flatEndMill10();
  auto r = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {}, fixtures::genericHaasVmc());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->process == FeedProcess::kMilling);
  CAM_EXPECT_NEAR(r->rpm, 9549.296586, 1e-6);
  CAM_EXPECT_NEAR(r->feed, 1432.394488, 1e-6);
  CAM_EXPECT(r->chipThinningFactor == 1.0);
  CAM_EXPECT(r->effectiveDiameter == 10.0);
  CAM_EXPECT_NEAR(r->surfaceSpeed, 300.0, 1e-9);
  CAM_EXPECT(!r->rpmLimited && !r->feedLimited);
  CAM_EXPECT(r->warnings.empty());
  CAM_EXPECT(r->removalRate == 0.0);  // engagement not given
}

CAM_TEST(Feeds, ChipThinningAtLightRadialEngagement) {
  // ae = 1 on D = 10: factor = 10 / (2 sqrt(10 - 1)) = 5/3. vf = 0.05 * 5/3 * 3 * 9549.297.
  // Q = ae ap vf / 1000 with ap = 10.
  const Tool t = fixtures::flatEndMill10();
  CuttingData cd = t.cuttingData[0];
  cd.maxAxialRatio = 0.0;
  auto r = deriveFeeds(t.assembly.cutter, cd, {1.0, 10.0}, kUnlimited);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r->chipThinningFactor, 5.0 / 3.0, 1e-12);
  CAM_EXPECT_NEAR(r->feedPerTooth, 0.05 * 5.0 / 3.0, 1e-12);
  CAM_EXPECT_NEAR(r->feed, 2387.324146, 1e-6);
  CAM_EXPECT_NEAR(r->removalRate, 23.873241, 1e-6);
  CAM_EXPECT(r->warnings.empty());
}

CAM_TEST(Feeds, NoThinningAtHalfDiameterOrMore) {
  const Tool t = fixtures::flatEndMill10();
  for (double ae : {5.0, 7.5, 10.0}) {
    auto r = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {ae, 0.0}, kUnlimited);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r->chipThinningFactor == 1.0);
  }
}

CAM_TEST(Feeds, BallEffectiveDiameterAndSpindleLimit) {
  // Ball D 10 at ap 1: D_eff = 2 sqrt(10 * 1 - 1) = 6, n = 300000 / (6 pi) = 15915.494.
  Cutter ball;
  ball.shape = CutterShape::kBall;
  ball.diameter = 10.0;
  ball.flutes = 2;
  CuttingData cd{"ISO-N aluminum", 300.0, 0.05, 0.0, 0.0, 0.0, Coolant::kFlood};
  auto free = deriveFeeds(ball, cd, {0.0, 1.0}, kUnlimited);
  CAM_ASSERT(free.ok());
  CAM_EXPECT_NEAR(free->effectiveDiameter, 6.0, 1e-12);
  CAM_EXPECT_NEAR(free->rpm, 15915.494309, 1e-6);
  CAM_EXPECT_NEAR(free->feed, 1591.549431, 1e-6);

  // On the 12k spindle: rpm clamps, feed follows at the same chip load (0.05 * 2 * 12000).
  auto lim = deriveFeeds(ball, cd, {0.0, 1.0}, fixtures::genericHaasVmc());
  CAM_ASSERT(lim.ok());
  CAM_EXPECT(lim->rpmLimited);
  CAM_EXPECT(!lim->feedLimited);
  CAM_EXPECT(lim->rpm == 12000.0);
  CAM_EXPECT_NEAR(lim->feed, 1200.0, 1e-9);
  CAM_EXPECT_NEAR(lim->surfaceSpeed, 6.0 * kPi * 12.0, 1e-9);  // Vc actually reached
  CAM_ASSERT(lim->warnings.size() == 1);
  CAM_EXPECT(lim->warnings[0] == "15915 rpm exceeds the spindle limit; clamped to 12000 rpm");

  // At or below the radius depth, the full diameter cuts.
  auto deep = deriveFeeds(ball, cd, {0.0, 5.0}, kUnlimited);
  CAM_ASSERT(deep.ok());
  CAM_EXPECT(deep->effectiveDiameter == 10.0);
}

CAM_TEST(Feeds, BullNoseEffectiveDiameter) {
  // D 10, r 1, ap 0.5: D_eff = 8 + 2 sqrt(2 * 1 * 0.5 - 0.25) = 8 + sqrt(3) = 9.732051.
  Cutter bull;
  bull.shape = CutterShape::kBull;
  bull.diameter = 10.0;
  bull.cornerRadius = 1.0;
  bull.flutes = 4;
  CuttingData cd{"ISO-N aluminum", 300.0, 0.05, 0.0, 0.0, 0.0, Coolant::kFlood};
  auto r = deriveFeeds(bull, cd, {0.0, 0.5}, kUnlimited);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r->effectiveDiameter, 9.732050808, 1e-9);
  CAM_EXPECT_NEAR(r->rpm, 9812.214069, 1e-6);
}

CAM_TEST(Feeds, Drill) {
  // 6.8 mm, Vc 120, fn 0.12: n = 120000 / (6.8 pi) = 5617.233, vf = 674.068.
  const Tool t = fixtures::drill6_8();
  auto r = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {}, fixtures::genericHaasVmc());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->process == FeedProcess::kDrilling);
  CAM_EXPECT_NEAR(r->rpm, 5617.233286, 1e-6);
  CAM_EXPECT_NEAR(r->feed, 674.067994, 1e-6);
  CAM_EXPECT_NEAR(r->feedPerRev, 0.12, 1e-15);
  CAM_EXPECT(r->warnings.empty());
}

CAM_TEST(Feeds, TapFeedIsPitchTimesRpm) {
  // M8 x 1.25, Vc 15: n = 15000 / (8 pi) = 596.831, vf = 1.25 n = 746.039.
  const Tool t = fixtures::tapM8x1_25();
  auto r = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {}, fixtures::genericHaasVmc());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->process == FeedProcess::kTapping);
  CAM_EXPECT_NEAR(r->rpm, 596.831037, 1e-6);
  CAM_EXPECT_NEAR(r->feed, 746.038796, 1e-6);
  CAM_EXPECT(r->feed == 1.25 * r->rpm);

  // Z feed limit 500: the spindle slows to 400 rpm so the feed stays pitch x rpm.
  MachineDefinition slow = fixtures::genericHaasVmc();
  slow.z.maxFeed = 500.0;
  auto lim = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {}, slow);
  CAM_ASSERT(lim.ok());
  CAM_EXPECT(lim->rpmLimited && lim->feedLimited);
  CAM_EXPECT_NEAR(lim->rpm, 400.0, 1e-12);
  CAM_EXPECT_NEAR(lim->feed, 500.0, 1e-12);
  CAM_EXPECT(lim->feedPerRev == 1.25);
}

CAM_TEST(Feeds, MillingFeedClampsToAxisLimit) {
  const Tool t = fixtures::flatEndMill10();
  MachineDefinition m = fixtures::genericHaasVmc();
  m.x.maxFeed = 1000.0;
  m.y.maxFeed = 1200.0;
  auto r = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {}, m);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->feedLimited && !r->rpmLimited);
  CAM_EXPECT_NEAR(r->feed, 1000.0, 1e-9);
  CAM_EXPECT_NEAR(r->rpm, 9549.296586, 1e-6);
  CAM_EXPECT_NEAR(r->feedPerTooth, 1000.0 / (3.0 * r->rpm), 1e-12);
  CAM_ASSERT(r->warnings.size() == 1);
  CAM_EXPECT(r->warnings[0] == "feed 1432.4 mm/min exceeds the axis limit; clamped to 1000.0 mm/min");
}

CAM_TEST(Feeds, WarnsOutsideCuttingDataLimits) {
  // Fixture flat: ae_max 0.5 D = 5 mm, ap_max 1.0 D = 10 mm, flute length 22 mm.
  const Tool t = fixtures::flatEndMill10();
  auto r = deriveFeeds(t.assembly.cutter, t.cuttingData[0], {6.0, 25.0}, kUnlimited);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->warnings.size() == 3);
  CAM_EXPECT(r->warnings[0] == "radial engagement 6.000 mm exceeds the cutting data limit 5.000 mm");
  CAM_EXPECT(r->warnings[1] == "axial depth 25.000 mm exceeds the cutting data limit 10.000 mm");
  CAM_EXPECT(r->warnings[2] == "axial depth 25.000 mm exceeds the flute length 22.000 mm");
}

CAM_TEST(Feeds, RejectsIncompleteData) {
  const Tool t = fixtures::flatEndMill10();
  Cutter c = t.assembly.cutter;
  CuttingData cd = t.cuttingData[0];
  auto bad = [](const Result<DerivedFeeds>& r) {
    return !r.ok() && r.error().code == ErrorCode::kInvalidArgument;
  };
  CAM_EXPECT(bad(deriveFeeds(c, cd, {11.0, 0.0}, kUnlimited)));   // ae > D
  CAM_EXPECT(bad(deriveFeeds(c, cd, {-1.0, 0.0}, kUnlimited)));
  CuttingData noVc = cd;
  noVc.surfaceSpeed = 0.0;
  CAM_EXPECT(bad(deriveFeeds(c, noVc, {}, kUnlimited)));
  CuttingData noFz = cd;
  noFz.feedPerTooth = 0.0;
  CAM_EXPECT(bad(deriveFeeds(c, noFz, {}, kUnlimited)));
  Cutter noFlutes = c;
  noFlutes.flutes = 0;
  CAM_EXPECT(bad(deriveFeeds(noFlutes, cd, {}, kUnlimited)));
  Cutter tap = fixtures::tapM8x1_25().assembly.cutter;
  tap.threadPitch = 0.0;
  CuttingData tapData = fixtures::tapM8x1_25().cuttingData[0];
  tapData.feedPerRev = 0.0;
  CAM_EXPECT(bad(deriveFeeds(tap, tapData, {}, kUnlimited)));
}

CAM_TEST(Feeds, CuttingDataLookup) {
  const Tool t = fixtures::flatEndMill10();
  auto hit = cuttingDataFor(t, "ISO-N aluminum");
  CAM_ASSERT(hit.ok());
  CAM_EXPECT(hit->surfaceSpeed == 300.0);
  auto miss = cuttingDataFor(t, "ISO-P steel");
  CAM_ASSERT(!miss.ok());
  CAM_EXPECT(miss.error().code == ErrorCode::kNotFound);
}

}  // namespace
}  // namespace cam::tools
