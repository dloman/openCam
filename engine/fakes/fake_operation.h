// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakeContourOperation: returns the fixture rectangle contour regardless of geometry, so the
// scheduler, core, linking, and UI can exercise the Operation port before real operations exist.
#pragma once

#include "engine/ports/operation.h"

namespace cam::fakes {

class FakeContourOperation final : public Operation {
 public:
  std::string type() const override { return "fake_contour"; }
  std::vector<ParameterSpec> parameters() const override;
  Result<OperationResult> generate(const OperationContext& context) const override;
};

}  // namespace cam::fakes
