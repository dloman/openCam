// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The Haas classic controller profile, controllers/haas_classic.controller.json, embedded at build
// time by the genrule //engine/sim/interp:haas_profile_json (and by tools/dev/smoke_build.sh), so
// the profile file stays the only place the Haas codes and settings are written.
//
// hsim.machine/3 files mean this profile (RFC 0011 section 1): engine/sim/setup compiles it with a
// /3 file's controller_profile values (v3_dialect.h). The interpreter has no built-in dialect: a
// caller passes one in InterpOptions::dialect (RFC 0011 card C4, "no Haas defaults").
//
// Contract: read once (thread-safe static), deterministic; an error only if the embedded file does
// not read, which the dialect dispatch test rules out.
#pragma once

#include "engine/sim/controller/controller_profile.h"
#include "engine/types/result.h"

namespace cam::sim {

namespace detail {
// The embedded profile text (generated source).
extern const char kHaasClassicProfileJson[];
}  // namespace detail

// The embedded profile, read.
const Result<controller::ControllerProfile>& haasClassicProfile();

}  // namespace cam::sim
