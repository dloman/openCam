// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The controller profiles shipped with hsim (controllers/*.controller.json), embedded at build
// time by the genrule //app/core_api/web:shipped_profiles_json (embed_profiles.sh), for the
// browser: it cannot read files next to the machine file, so a version 4 machine file's
// "controller_profile" path is matched by its last component against these file names (as
// subprogram files are matched by name).
//
// Contract: the table is sorted by file name; deterministic.
#pragma once

#include <cstddef>
#include <string_view>

namespace cam::hsim {

struct ShippedProfile {
  const char* fileName;  // "haas_classic.controller.json"
  const char* text;      // the file's text
};

namespace detail {
// Generated source.
extern const ShippedProfile kShippedProfiles[];
extern const std::size_t kShippedProfileCount;
}  // namespace detail

// The shipped profile file named `fileName` (last path component), or nullptr.
const ShippedProfile* findShippedProfile(std::string_view fileName);

}  // namespace cam::hsim
