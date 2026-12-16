// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Conformance suite for the GeometryKernel port. A backend registers the suite once per
// reference model it can load. The fake kernel's models define the expected values; real
// backends load STEP exports of the same parts (package G3 adds them under fixtures/step/).
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "engine/ports/geometry_kernel.h"

namespace cam::conformance {

struct SectionExpectation {
  double z = 0.0;          // in the model frame
  double area = 0.0;       // mm^2, 0 for an empty section
  std::size_t loops = 0;
};

struct ReferenceModel {
  std::string name;        // e.g. "plate_with_holes"
  std::string uri;         // backend-specific path or URI
  Box3 bounds;
  std::size_t faceCount = 0;
  double totalFaceArea = 0.0;
  std::vector<SectionExpectation> sections;
  double tolerance = 1e-6; // allowed deviation for lengths; areas scale with perimeter
  // Face names (RFC 0005), sorted; shared names repeat. Checked only when the backend reports
  // capabilities().faceNames.
  std::vector<std::string> faceNames;
};

// Expected values for the three fake models (also the targets for their STEP exports).
std::vector<ReferenceModel> referenceModels(const std::string& uriPrefix, const std::string& uriSuffix);

using GeometryKernelFactory = std::function<std::unique_ptr<GeometryKernel>()>;
void registerGeometryKernelSuite(const std::string& backendName, GeometryKernelFactory factory,
                                 const std::vector<ReferenceModel>& models);

}  // namespace cam::conformance
