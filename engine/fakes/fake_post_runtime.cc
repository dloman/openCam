// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_post_runtime.h"

#include <cstdio>
#include <sstream>

namespace cam::fakes {
namespace {
template <class... Ts> struct Overloaded : Ts... { using Ts::operator()...; };
template <class... Ts> Overloaded(Ts...) -> Overloaded<Ts...>;

std::string fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.3f", v);
  return buf;
}
std::string xyz(Vec3 p) { return "X" + fmt(p.x) + " Y" + fmt(p.y) + " Z" + fmt(p.z); }
}  // namespace

Status FakePostRuntime::load(const std::string&) {
  loaded_ = true;
  return Status::Ok();
}

Result<PostOutput> FakePostRuntime::run(const cldata::Stream& stream, const MachineDefinition&,
                                        const PostProperties&) const {
  if (!loaded_) return makeError(ErrorCode::kInvalidArgument, "no post loaded");
  if (auto st = cldata::validate(stream); !st.ok()) return st.error();
  std::ostringstream out;
  out << "(FAKE POST - NOT A VALID PROGRAM)\n";
  using namespace cldata;
  for (const auto& r : stream) {
    std::visit(Overloaded{
                   [&](const ProgramStart& p) { out << "PROGRAM " << p.programName << "\n"; },
                   [&](const SectionStart& s) { out << "SECTION " << s.operationId << "\n"; },
                   [&](const ToolChange& t) { out << "TOOL " << t.toolNumber << "\n"; },
                   [&](const cldata::Spindle& s) { out << "SPINDLE " << fmt(s.rpm) << "\n"; },
                   [&](const CoolantRecord&) { out << "COOLANT\n"; },
                   [&](const Rapid& m) { out << "RAPID " << xyz(m.to) << "\n"; },
                   [&](const Linear& m) { out << "LINEAR " << xyz(m.to) << " F" << fmt(m.feed) << "\n"; },
                   [&](const Circular& m) { out << "ARC " << xyz(m.to) << " F" << fmt(m.feed) << "\n"; },
                   [&](const Cycle& c) { out << "CYCLE " << c.points.size() << " POINTS\n"; },
                   [&](const Dwell& d) { out << "DWELL " << fmt(d.seconds) << "\n"; },
                   [&](const Comment& c) { out << "COMMENT " << c.text << "\n"; },
                   [&](const SectionEnd&) { out << "END SECTION\n"; },
                   [&](const ProgramEnd&) { out << "END PROGRAM\n"; },
               },
               r);
  }
  return PostOutput{out.str(), {}};
}

}  // namespace cam::fakes
