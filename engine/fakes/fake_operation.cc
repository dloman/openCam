// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_operation.h"

#include "engine/fixtures/fixtures.h"

namespace cam::fakes {

std::vector<ParameterSpec> FakeContourOperation::parameters() const {
  return {ParameterSpec{"depth", "cut depth below top, mm (ignored by the fake)", 2.0, false}};
}

Result<OperationResult> FakeContourOperation::generate(const OperationContext& context) const {
  if (context.cancelled()) return makeError(ErrorCode::kCancelled, "cancelled");
  OperationResult r;
  r.passes = fixtures::rectangleContourPasses();
  r.diagnostics.push_back({Diagnostic::Level::kInfo, "fake contour: fixture geometry"});
  return r;
}

}  // namespace cam::fakes
