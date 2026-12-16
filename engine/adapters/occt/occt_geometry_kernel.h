// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// OcctGeometryKernel: GeometryKernel backed by Open CASCADE (package G3). The only package
// allowed to see OCCT; no OCCT type appears in this header.
//
// Loading
//   load() reads STEP (.step, .stp) or IGES (.iges, .igs), chosen by file extension, case
//   insensitive. Geometry is converted to mm from the file's declared units. With
//   ImportOptions::heal the shape goes through ShapeFix_Shape; the report lists what the
//   healing changed, untransferred roots, unit conversions, and validity problems.
//   ImportOptions::unitScaleToMm != 0 is not supported yet (kUnsupported).
//
// Face IDs
//   Faces are numbered 1..N in a canonical geometric order (bounds, then surface type, then
//   area), so IDs depend only on the geometry, not on the entity order inside the file.
//   faces(), tessellate() and every other query use the same numbering.
//
// Face names (RFC 0005)
//   FaceInfo::name is the name of the STEP face entity (ADVANCED_FACE) that produced the face,
//   verbatim; faces healing replaced or split keep it. IGES faces have no names.
//
// Sections
//   section() follows the half-open convention of the fake kernel: material occupies
//   [zmin, zmax), so a plane exactly on a horizontal face sees the material just above it.
//   Circular edges become true ArcSeg2 arcs; other curves (ellipses from tilted cylinders,
//   splines) are split into lines within kSectionDeflection.
//
// Threading
//   Queries on a loaded model are safe to call concurrently. tessellate() and section()
//   serialize per model (OCCT meshing and booleans write caches into the shared shape).
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include "engine/ports/geometry_kernel.h"

namespace cam::adapters {

class OcctGeometryKernel final : public GeometryKernel {
 public:
  // Max distance between a non-circular section curve and the lines replacing it, mm.
  static constexpr double kSectionDeflection = 1e-3;

  OcctGeometryKernel();
  ~OcctGeometryKernel() override;

  KernelCapabilities capabilities() const override;
  Result<ModelHandle> load(const std::string& uri, const ImportOptions& options,
                           ImportReport* report = nullptr) override;
  Status unload(ModelHandle model) override;
  Result<Box3> boundingBox(ModelHandle model) const override;
  Result<std::vector<FaceInfo>> faces(ModelHandle model) const override;
  Result<Mesh> tessellate(ModelHandle model, const TessellationOptions& options) const override;
  Result<Region2D> section(ModelHandle model, const Frame& frame, double z) const override;

  struct Model;  // OCCT shape plus precomputed face table (defined in the .cc)

 private:
  Result<Model*> find(ModelHandle model) const;

  std::map<std::uint64_t, std::unique_ptr<Model>> models_;
  std::uint64_t next_ = 1;
};

}  // namespace cam::adapters
