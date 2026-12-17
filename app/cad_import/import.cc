// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "app/cad_import/import.h"

#include <set>
#include <utility>

namespace cam::cad_import {

Result<ImportedPart> importBundle(GeometryKernel& kernel, const std::string& folder,
                                  const BundleImportOptions& options) {
  auto bundle = readBundle(folder);
  if (!bundle.ok()) return bundle.error();

  const KernelCapabilities caps = kernel.capabilities();
  const FaceNameSource source = bundle->manifest.faceNames;
  if (!caps.importStep || !caps.faces)
    return makeError(ErrorCode::kUnsupported, "geometry kernel cannot import STEP faces");
  if (source == FaceNameSource::kStep && !caps.faceNames)
    return makeError(ErrorCode::kUnsupported, "bundle names faces in STEP, but the geometry kernel cannot read them");
  if (source == FaceNameSource::kFaces && !caps.tessellate)
    return makeError(ErrorCode::kUnsupported, "bundle names faces in faces.json, but the geometry kernel cannot tessellate");

  ImportedPart part;
  part.bundle = std::move(bundle).value();
  part.warnings = part.bundle.warnings;

  ImportReport report;
  auto model = kernel.load(part.bundle.modelPath, options.kernel, &report);
  if (!model.ok()) return model.error();
  part.model = model.value();
  for (auto& w : report.warnings) part.warnings.push_back("model.step: " + w);

  auto fail = [&](Error e) -> Result<ImportedPart> {
    (void)kernel.unload(part.model);
    return e;
  };

  auto faces = kernel.faces(part.model);
  if (!faces.ok()) return fail(faces.error());

  switch (source) {
    case FaceNameSource::kStep: {
      part.faces = namesFromModel(faces.value());
      std::size_t named = 0;
      for (const auto& f : part.faces) named += f.name.empty() ? 0 : 1;
      if (named < part.faces.size())
        part.warnings.push_back(std::to_string(part.faces.size() - named) + " of " +
                                std::to_string(part.faces.size()) + " faces have no name in model.step");
      // Names on several faces cannot follow a re-send; say so now rather than at remap time.
      std::set<std::string> seen, repeated;
      for (const auto& f : part.faces)
        if (!f.name.empty() && !seen.insert(f.name).second) repeated.insert(f.name);
      for (const auto& n : repeated) part.warnings.push_back("face name \"" + n + "\" is on several faces");
      break;
    }
    case FaceNameSource::kFaces: {
      TessellationOptions t = options.tessellation;
      t.withFaceIds = true;
      auto mesh = kernel.tessellate(part.model, t);
      if (!mesh.ok()) return fail(mesh.error());
      // Triangles lie within `chordal` of the surface and their normals within about
      // `angular` of it; the margins absorb the CAD's and the kernel's own tolerances.
      const MatchTolerances tol{.distance = t.chordal + 0.01, .angle = t.angular + 0.1};
      auto named = nameFacesFromPoints(faces.value(), mesh.value(), part.bundle.faces, tol, &part.warnings);
      if (!named.ok()) return fail(named.error());
      part.faces = std::move(named).value();
      break;
    }
    case FaceNameSource::kNone:
      for (const auto& f : faces.value()) part.faces.push_back({f.id, {}});
      break;
  }
  return part;
}

}  // namespace cam::cad_import
