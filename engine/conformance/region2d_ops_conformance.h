// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Conformance suite for the Region2DOps port. Every backend (fake, Clipper2 adapter, native)
// registers this suite from its test main:
//
//   cam::conformance::registerRegion2DOpsSuite("clipper2", [] { return makeClipper2Ops(); });
//
// Cases use only shapes the fake supports, so the fake is the exact reference. Area
// comparisons allow backend tolerance() times the perimeter involved.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "engine/ports/region2d_ops.h"

namespace cam::conformance {

using Region2DOpsFactory = std::function<std::unique_ptr<Region2DOps>()>;
void registerRegion2DOpsSuite(const std::string& backendName, Region2DOpsFactory factory);

}  // namespace cam::conformance
