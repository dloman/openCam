// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The dialect an InterpOptions without one means (RFC 0011 card C3, transitional): the Haas classic
// controller profile, controllers/haas_classic.controller.json, embedded at build time by the
// genrule //engine/sim/interp:default_dialect_profile (and by tools/dev/smoke_build.sh), so the
// profile file stays the only place the Haas codes are written. hsim.machine/3 files mean that
// profile (RFC 0011 section 1), and every caller of the interpreter reads /3 files today.
//
// The settings layer is not applied: every parameter that refers to a setting resolves to unset,
// because the interpreter still takes the setting values from InterpOptions (card C4 moves them into
// the dialect). The fallback goes away once every caller passes a dialect (cards C4-C5).
//
// Contract: built once (thread-safe static), deterministic; an error only if the embedded profile
// does not read or compile, which the dialect dispatch test rules out.
#pragma once

#include <memory>

#include "engine/sim/controller/controller_profile.h"
#include "engine/sim/controller/dialect.h"
#include "engine/types/result.h"

namespace cam::sim::detail {

// The embedded profile text (generated source).
extern const char kDefaultDialectProfileJson[];

// The profile with its settings layer removed: no setting declared, and every parameter that
// referred to a setting (in codes, lexical and power_up) is the literal "unset".
controller::ControllerProfile withoutSettings(controller::ControllerProfile profile);

// withoutSettings(the embedded profile), compiled with no setting values.
Result<std::shared_ptr<const controller::Dialect>> defaultDialect();

}  // namespace cam::sim::detail
