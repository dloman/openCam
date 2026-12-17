// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Imports an exchange bundle: reads it, loads model.step through the GeometryKernel port, and
// names the faces from the source the manifest declares (decision 0006).
//
// Contract
//   - faceNames "step" needs KernelCapabilities::faceNames; "faces" needs tessellate. A kernel
//     without them fails with kUnsupported rather than importing unnamed faces silently.
//   - On any failure after load() the model is unloaded again.
//   - Deterministic for a deterministic kernel.
#pragma once

#include <string>
#include <vector>

#include "app/cad_import/bundle.h"
#include "app/cad_import/face_naming.h"
#include "engine/ports/geometry_kernel.h"
#include "engine/types/ids.h"
#include "engine/types/result.h"

namespace cam::cad_import {

struct ImportedPart {
  Bundle bundle;
  ModelHandle model;               // loaded in the kernel passed to importBundle()
  std::vector<NamedFace> faces;    // one per kernel face, in faces() order
  std::vector<std::string> warnings;  // bundle warnings, kernel import report, naming notes
};

struct BundleImportOptions {
  ImportOptions kernel;
  // Tessellation used to match faces.json points; tolerances derive from it.
  TessellationOptions tessellation{.chordal = 0.01, .angular = 0.1, .withFaceIds = true};
};

Result<ImportedPart> importBundle(GeometryKernel& kernel, const std::string& folder,
                                  const BundleImportOptions& options = {});

}  // namespace cam::cad_import
