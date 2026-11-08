// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/ports/cldata.h"

#include <string>
#include <type_traits>

namespace cam::cldata {

Status validate(const Stream& s) {
  if (s.empty() || !std::holds_alternative<ProgramStart>(s.front()))
    return makeError(ErrorCode::kInvalidArgument, "stream must start with ProgramStart");
  if (!std::holds_alternative<ProgramEnd>(s.back()))
    return makeError(ErrorCode::kInvalidArgument, "stream must end with ProgramEnd");
  bool inSection = false;
  bool toolChanged = false;
  for (std::size_t i = 1; i + 1 < s.size(); ++i) {
    const Record& r = s[i];
    const std::string at = " (record " + std::to_string(i) + ")";
    if (std::holds_alternative<ProgramStart>(r) || std::holds_alternative<ProgramEnd>(r))
      return makeError(ErrorCode::kInvalidArgument, "nested ProgramStart/ProgramEnd" + at);
    if (std::holds_alternative<SectionStart>(r)) {
      if (inSection) return makeError(ErrorCode::kInvalidArgument, "SectionStart inside section" + at);
      inSection = true;
      toolChanged = false;
      continue;
    }
    if (std::holds_alternative<SectionEnd>(r)) {
      if (!inSection) return makeError(ErrorCode::kInvalidArgument, "SectionEnd outside section" + at);
      inSection = false;
      continue;
    }
    if (std::holds_alternative<ToolChange>(r)) {
      if (!inSection) return makeError(ErrorCode::kInvalidArgument, "ToolChange outside section" + at);
      if (toolChanged) return makeError(ErrorCode::kInvalidArgument, "second ToolChange in section" + at);
      toolChanged = true;
      continue;
    }
    const bool motion = std::holds_alternative<Rapid>(r) || std::holds_alternative<Linear>(r) ||
                        std::holds_alternative<Circular>(r) || std::holds_alternative<Cycle>(r);
    if (motion) {
      if (!inSection) return makeError(ErrorCode::kInvalidArgument, "motion outside section" + at);
      if (!toolChanged) return makeError(ErrorCode::kInvalidArgument, "motion before ToolChange" + at);
    }
    if (const auto* l = std::get_if<Linear>(&r); l && l->feed <= 0.0)
      return makeError(ErrorCode::kInvalidArgument, "Linear without feed" + at);
    if (const auto* c = std::get_if<Circular>(&r); c && c->feed <= 0.0)
      return makeError(ErrorCode::kInvalidArgument, "Circular without feed" + at);
  }
  if (inSection) return makeError(ErrorCode::kInvalidArgument, "unterminated section");
  return Status::Ok();
}

}  // namespace cam::cldata
