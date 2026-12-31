// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "app/core_api/web/shipped_profiles.h"

namespace cam::hsim {

const ShippedProfile* findShippedProfile(std::string_view fileName) {
  for (std::size_t i = 0; i < detail::kShippedProfileCount; ++i)
    if (fileName == detail::kShippedProfiles[i].fileName) return &detail::kShippedProfiles[i];
  return nullptr;
}

}  // namespace cam::hsim
