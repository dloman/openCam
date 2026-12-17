// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakeGeometryKernel: exact analytic test parts, no CAD files.
//
// Models (load by URI):
//   fake://box               100 x 60 x 20 block, [0,100] x [0,60] x [0,20]
//   fake://pocket_block      the box with a rounded-rectangle pocket [30,70] x [20,40],
//                            corner radius 5, floor at z = 12 (depth 8)
//   fake://plate_with_holes  100 x 60 x 10 plate with four 8 mm through holes at
//                            (15,15) (85,15) (85,45) (15,45)
//
// Face names (RFC 0005): bottom, top, side_xmin/xmax/ymin/ymax, pocket_floor, pocket_wall (all
// eight pocket wall faces), hole (all four holes); fixtures/step/*.step carry the same names.
//
// Limitations (by design): section() supports only frames that are pure translations of the
// identity; tessellate() supports fake://box only. Other requests return kUnsupported.
#pragma once

#include <map>
#include <string>

#include "engine/ports/geometry_kernel.h"

namespace cam::fakes {

class FakeGeometryKernel final : public GeometryKernel {
 public:
  KernelCapabilities capabilities() const override;
  Result<ModelHandle> load(const std::string& uri, const ImportOptions& options,
                           ImportReport* report = nullptr) override;
  Status unload(ModelHandle model) override;
  Result<Box3> boundingBox(ModelHandle model) const override;
  Result<std::vector<FaceInfo>> faces(ModelHandle model) const override;
  Result<Mesh> tessellate(ModelHandle model, const TessellationOptions& options) const override;
  Result<Region2D> section(ModelHandle model, const Frame& frame, double z) const override;

  enum class Part { kBox, kPocketBlock, kPlateWithHoles };

 private:
  Result<Part> find(ModelHandle model) const;
  std::map<std::uint64_t, Part> models_;
  std::uint64_t next_ = 1;
};

}  // namespace cam::fakes
