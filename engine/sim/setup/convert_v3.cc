// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/setup/convert_v3.h"

#include <utility>

#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/v3_dialect.h"

namespace cam::sim::setup {
namespace {

Error failed(const std::string& what) { return makeError(ErrorCode::kInternal, "conversion not proved: " + what); }

}  // namespace

Result<std::string> convertMachineText(std::string_view v3Text, const std::string& profilePath,
                                       std::string_view profileText) {
  auto v3 = parseMachineFile(v3Text);
  if (!v3.ok()) return v3.error();
  if (v3.value().version != 3) return std::string(v3Text);
  auto converted = toVersion4(v3.value(), profilePath);
  if (!converted.ok()) return makeError(converted.error().code, "machine: " + converted.error().message);
  const std::string text = writeMachineFile(converted.value());

  // Proof: the /4 text reads, names the profile given, and means the same dialect.
  auto v4 = parseMachineFile(text);
  if (!v4.ok()) return failed("the /4 text does not read: " + v4.error().message);
  MachineFile back = std::move(v4).value();
  if (Status s = attachControllerProfile(back, profileText); !s.ok())
    return makeError(s.error().code, "machine: controller profile '" + profilePath + "': " + s.error().message);
  auto d3 = machineDialect(v3.value());
  auto d4 = machineDialect(back);
  if (!d3.ok()) return failed("the /3 dialect does not compile: " + d3.error().message);
  if (!d4.ok()) return failed("the /4 dialect does not compile: " + d4.error().message);
  if (!(*d3.value() == *d4.value())) return failed("the /3 and /4 dialects differ");
  if (writeMachineFile(back) != text) return failed("the /4 file does not write back to the same text");
  return text;
}

Result<std::string> convertJobText(std::string_view v3Text) {
  auto v3 = parseJobFile(v3Text);
  if (!v3.ok()) return v3.error();
  const std::string from = "\"schema\": \"hsim.job/3\"";
  const std::string to = "\"schema\": \"hsim.job/4\"";
  std::string text(v3Text);
  const std::size_t at = text.find(from);
  if (at == std::string::npos) {
    if (text.find("\"hsim.job/4\"") != std::string::npos) return text;  // already version 4
    return makeError(ErrorCode::kUnsupported, "job: the schema line is not written as " + from);
  }
  if (text.find(from, at + 1) != std::string::npos)
    return makeError(ErrorCode::kUnsupported, "job: " + from + " occurs more than once");
  text.replace(at, from.size(), to);
  auto v4 = parseJobFile(text);
  if (!v4.ok()) return failed("the /4 text does not read: " + v4.error().message);
  if (writeJobFile(v4.value()) != writeJobFile(v3.value())) return failed("the /3 and /4 job files differ");
  return text;
}

}  // namespace cam::sim::setup
