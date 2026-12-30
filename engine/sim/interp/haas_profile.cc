// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/interp/haas_profile.h"

namespace cam::sim {

const Result<controller::ControllerProfile>& haasClassicProfile() {
  static const Result<controller::ControllerProfile> profile = []() -> Result<controller::ControllerProfile> {
    auto p = controller::readControllerProfile(detail::kHaasClassicProfileJson);
    if (!p.ok()) return makeError(ErrorCode::kInternal, "built-in Haas classic profile did not read: " + p.error().message);
    return p;
  }();
  return profile;
}

}  // namespace cam::sim
