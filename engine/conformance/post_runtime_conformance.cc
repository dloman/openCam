// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/conformance/post_runtime_conformance.h"

#include <cstdlib>
#include <sstream>
#include <utility>
#include <vector>

#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"

namespace cam::conformance {
namespace {

std::vector<std::pair<std::string, cldata::Stream>> fixtureStreams() {
  return {{"SimpleContour", fixtures::clSimpleContour()},
          {"DrillCycle", fixtures::clDrillCycle()},
          {"HelixRamp", fixtures::clHelixRamp()},
          {"TwoTools", fixtures::clTwoTools()}};
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> out;
  std::istringstream in(line);
  for (std::string w; in >> w;) out.push_back(w);
  return out;
}

// Exact comparison of a number token written with Python's repr() (shortest round trip).
bool sameNumber(const std::string& token, double want) {
  char* end = nullptr;
  const double got = std::strtod(token.c_str(), &end);
  return end != token.c_str() && *end == '\0' && got == want;
}

std::string text(const std::string& s) { return s.empty() ? "-" : s; }
std::string flag(bool b) { return b ? "1" : "0"; }

const char* kinematicTypeName(KinematicType t) {
  switch (t) {
    case KinematicType::kUnspecified: return "unspecified";
    case KinematicType::kThreeAxis: return "three_axis";
    case KinematicType::kFourAxisTable: return "four_axis_table";
    case KinematicType::kTableTable: return "table_table";
    case KinematicType::kHeadHead: return "head_head";
    case KinematicType::kHeadTable: return "head_table";
  }
  return "?";
}

const char* jointTypeName(JointType t) {
  switch (t) {
    case JointType::kFixed: return "fixed";
    case JointType::kLinear: return "linear";
    case JointType::kRotary: return "rotary";
  }
  return "?";
}

// True if `words[at..at+2]` hold exactly v.
bool sameVec(const std::vector<std::string>& words, std::size_t at, Vec3 v) {
  return words.size() >= at + 3 && sameNumber(words[at], v.x) && sameNumber(words[at + 1], v.y) &&
         sameNumber(words[at + 2], v.z);
}

void checkMachineEcho(const std::string& program, const MachineDefinition& m) {
  std::vector<std::vector<std::string>> lines;
  std::istringstream in(program);
  for (std::string line; std::getline(in, line);) lines.push_back(split(line));
  CAM_ASSERT(lines.size() == 4 + m.links.size());

  const auto& head = lines[0];
  CAM_ASSERT(head.size() == 3);
  CAM_EXPECT(head[0] == "MACHINE");
  CAM_EXPECT(head[1] == kinematicTypeName(m.kinematicType));
  CAM_EXPECT(head[2] == text(m.workpieceLink));

  const auto& caps = lines[1];
  CAM_ASSERT(caps.size() == 4);
  CAM_EXPECT(caps[0] == "CAPABILITIES");
  CAM_EXPECT(caps[1] == flag(m.capabilities.tiltedPlane));
  CAM_EXPECT(caps[2] == flag(m.capabilities.toolCenterPoint));
  CAM_EXPECT(caps[3] == flag(m.capabilities.inverseTimeFeed));

  for (std::size_t i = 0; i < m.links.size(); ++i) {
    const Link& l = m.links[i];
    const auto& w = lines[2 + i];
    CAM_ASSERT(w.size() == 16);
    CAM_EXPECT(w[0] == "LINK");
    CAM_EXPECT(w[1] == text(l.name));
    CAM_EXPECT(w[2] == text(l.parent));
    CAM_EXPECT(w[3] == text(l.address));
    CAM_EXPECT(w[4] == jointTypeName(l.joint.type));
    CAM_EXPECT(sameVec(w, 5, l.joint.axis));
    CAM_EXPECT(sameVec(w, 8, l.joint.origin));
    CAM_EXPECT(sameNumber(w[11], l.joint.min));
    CAM_EXPECT(sameNumber(w[12], l.joint.max));
    CAM_EXPECT(w[13] == flag(l.joint.continuous));
    CAM_EXPECT(sameNumber(w[14], l.joint.maxFeed));
    CAM_EXPECT(sameNumber(w[15], l.joint.rapidRate));
  }

  const auto& spindle = lines[2 + m.links.size()];
  CAM_ASSERT(spindle.size() == 8);
  CAM_EXPECT(spindle[0] == "SPINDLE");
  CAM_EXPECT(spindle[1] == text(m.spindle.link));
  CAM_EXPECT(sameVec(spindle, 2, m.spindle.gaugePoint));
  CAM_EXPECT(sameVec(spindle, 5, m.spindle.toolDirection));

  const auto& tc = lines[3 + m.links.size()];
  CAM_ASSERT(!tc.empty() && tc[0] == "TOOL_CHANGE");
  if (m.toolChangePosition) {
    CAM_EXPECT(tc.size() == 4 && sameVec(tc, 1, *m.toolChangePosition));
  } else {
    CAM_EXPECT(tc.size() == 2 && tc[1] == "none");
  }
}

}  // namespace

void registerPostRuntimeSuite(const std::string& name, PostRuntimeFactory make, const std::string& postPath,
                              const std::string& machineEchoPostPath) {
  const std::string p = "PostRuntime[" + name + "].";

  testing::registerTest(p + "RunNeedsALoadedPost", [make] {
    auto runtime = make();
    auto out = runtime->run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {});
    CAM_EXPECT(!out.ok());
  });

  testing::registerTest(p + "RejectsInvalidStream", [make, postPath] {
    auto runtime = make();
    CAM_ASSERT(runtime->load(postPath).ok());
    cldata::Stream stream = fixtures::clSimpleContour();
    stream.erase(stream.begin());  // no ProgramStart
    CAM_EXPECT(!runtime->run(stream, fixtures::genericHaasVmc(), {}).ok());
  });

  for (const auto& [streamName, stream] : fixtureStreams()) {
    testing::registerTest(p + "Deterministic" + streamName, [make, postPath, stream] {
      auto a = make();
      auto b = make();
      CAM_ASSERT(a->load(postPath).ok());
      CAM_ASSERT(b->load(postPath).ok());
      auto first = a->run(stream, fixtures::genericHaasVmc(), {});
      auto again = a->run(stream, fixtures::genericHaasVmc(), {});
      auto other = b->run(stream, fixtures::genericHaasVmc(), {});
      CAM_ASSERT(first.ok() && again.ok() && other.ok());
      const std::string& text = first.value().program;
      CAM_EXPECT(!text.empty());
      CAM_EXPECT(text.back() == '\n');
      CAM_EXPECT(text.find('\r') == std::string::npos);
      CAM_EXPECT(again.value().program == text);
      CAM_EXPECT(other.value().program == text);
      CAM_EXPECT(again.value().warnings == first.value().warnings);
    });
  }

  if (!machineEchoPostPath.empty()) {
    testing::registerTest(p + "MachineRoundTripsKinematics", [make, machineEchoPostPath] {
      auto runtime = make();
      CAM_ASSERT(runtime->load(machineEchoPostPath).ok());
      const MachineDefinition trunnion = fixtures::genericTrunnionAC();
      auto out = runtime->run(fixtures::clSimpleContour(), trunnion, {});
      CAM_ASSERT(out.ok());
      checkMachineEcho(out.value().program, trunnion);
      // The same post sees "no kinematics" for a definition without links.
      MachineDefinition bare = fixtures::genericHaasVmc();
      bare.links.clear();
      bare.bodies.clear();
      bare.spindle = {};
      bare.workpieceLink.clear();
      bare.kinematicType = KinematicType::kUnspecified;
      bare.toolChangePosition.reset();
      auto plain = runtime->run(fixtures::clSimpleContour(), bare, {});
      CAM_ASSERT(plain.ok());
      checkMachineEcho(plain.value().program, bare);
    });
  }
}

}  // namespace cam::conformance
