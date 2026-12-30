// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/interp/default_dialect.h"

#include <utility>

namespace cam::sim::detail {
namespace {

void unsetSettingRefs(controller::Params& params) {
  for (auto& [name, value] : params)
    if (value.kind == controller::ParamValue::Kind::kSetting) value = controller::ParamValue{};
}

}  // namespace

controller::ControllerProfile withoutSettings(controller::ControllerProfile profile) {
  profile.settings.clear();
  unsetSettingRefs(profile.lexical);
  unsetSettingRefs(profile.powerUp);
  for (controller::CodeEntry& c : profile.codes) unsetSettingRefs(c.params);
  return profile;
}

Result<std::shared_ptr<const controller::Dialect>> defaultDialect() {
  static const Result<std::shared_ptr<const controller::Dialect>> built =
      []() -> Result<std::shared_ptr<const controller::Dialect>> {
    auto profile = controller::readControllerProfile(kDefaultDialectProfileJson);
    if (!profile.ok())
      return makeError(ErrorCode::kInternal, "built-in controller profile did not read: " + profile.error().message);
    auto dialect = controller::compile(withoutSettings(std::move(profile).value()), {});
    if (!dialect.ok())
      return makeError(ErrorCode::kInternal, "built-in controller profile did not compile: " + dialect.error().message);
    return std::make_shared<const controller::Dialect>(std::move(dialect).value());
  }();
  return built;
}

}  // namespace cam::sim::detail
