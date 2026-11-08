// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Conformance suite for the StockModel port: snapshot semantics that every backend shares.
// Material-removal accuracy cases are added by package V2 (height map) as backend-specific tests.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "engine/ports/stock_model.h"

namespace cam::conformance {

using StockModelFactory = std::function<std::unique_ptr<StockModel>()>;
void registerStockModelSuite(const std::string& backendName, StockModelFactory factory);

}  // namespace cam::conformance
