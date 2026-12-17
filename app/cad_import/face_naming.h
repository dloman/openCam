// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Face names for imported models, and moving face references to a newer model of the same part
// (decision 0006). Safety-critical: a face reference that lands on the wrong face machines the
// wrong geometry, so both functions refuse to guess. Anything not certain is reported.
//
// Contract
//   - Pure functions of their arguments; deterministic (outputs sorted by name or FaceId).
//   - Units mm, radians.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "app/cad_import/bundle.h"
#include "engine/ports/geometry_kernel.h"
#include "engine/types/ids.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"

namespace cam::cad_import {

struct NamedFace {
  FaceId id;
  std::string name;  // empty: unnamed
};

struct MatchTolerances {
  // A faces.json point belongs to a face when some triangle of that face lies within
  // `distance` of it and the triangle's normal is within `angle` of the entry's normal.
  // Callers pass the tessellation's chordal and angular tolerances plus a margin.
  double distance = 0.02;  // mm
  double angle = 0.25;     // rad
};

// Names each face from faces.json entries. `mesh` is the model tessellated with face IDs
// (triangles counter-clockwise seen from outside, as the GeometryKernel port promises).
// Returns one NamedFace per element of `faces`, in the same order; faces no entry points at
// stay unnamed. Fails with kInvalidArgument, listing every problem, when an entry matches no
// face, matches several faces, or two entries match the same face. `warnings` (optional)
// receives surface-type disagreements, which do not fail the import: the CAD and the kernel
// may describe the same face differently (for example a B-spline healed into a plane).
Result<std::vector<NamedFace>> nameFacesFromPoints(const std::vector<FaceInfo>& faces, const Mesh& mesh,
                                                   const std::vector<FaceEntry>& entries,
                                                   const MatchTolerances& tol,
                                                   std::vector<std::string>* warnings = nullptr);

// Names each face from FaceInfo::name (RFC 0005), in the same order.
std::vector<NamedFace> namesFromModel(const std::vector<FaceInfo>& faces);

struct FaceRemap {
  struct Moved {
    std::string name;
    FaceId oldId;
    FaceId newId;
  };
  std::vector<Moved> moved;            // name unique in both models; sorted by name
  std::vector<std::string> lost;       // name in the old model, absent from the new one
  std::vector<std::string> ambiguous;  // name in both, but on several faces in either one
  std::vector<std::string> added;      // name only in the new model (informational)
  std::vector<FaceId> unnamed;         // old faces without a name: cannot follow; sorted
};

// Matches old faces to new faces by name, exactly (case-sensitive, no trimming). Only names
// carried by exactly one face in each model move; every other old face is reported.
FaceRemap remapFaces(const std::vector<NamedFace>& oldFaces, const std::vector<NamedFace>& newFaces);

// New FaceId for an old one; nullopt when the face is lost, ambiguous, or unnamed.
std::optional<FaceId> newFaceFor(const FaceRemap& remap, FaceId oldId);

}  // namespace cam::cad_import
