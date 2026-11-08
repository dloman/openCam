// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fixtures/fixtures.h"
#include "engine/ports/cldata.h"
#include "engine/testing/cam_test.h"

using namespace cam;

CAM_TEST(CLData, FixturesAreValid) {
  CAM_EXPECT(cldata::validate(fixtures::clSimpleContour()).ok());
  CAM_EXPECT(cldata::validate(fixtures::clDrillCycle()).ok());
  CAM_EXPECT(cldata::validate(fixtures::clHelixRamp()).ok());
  CAM_EXPECT(cldata::validate(fixtures::clTwoTools()).ok());
}

CAM_TEST(CLData, RejectsMotionBeforeToolChange) {
  cldata::Stream s{cldata::ProgramStart{}, cldata::SectionStart{}, cldata::Rapid{{0, 0, 10}},
                   cldata::SectionEnd{}, cldata::ProgramEnd{}};
  const Status st = cldata::validate(s);
  CAM_EXPECT(!st.ok());
}

CAM_TEST(CLData, RejectsLinearWithoutFeed) {
  cldata::Stream s{cldata::ProgramStart{}, cldata::SectionStart{}, cldata::ToolChange{},
                   cldata::Linear{{0, 0, 0}, 0.0, MoveType::kCutting}, cldata::SectionEnd{},
                   cldata::ProgramEnd{}};
  CAM_EXPECT(!cldata::validate(s).ok());
}
