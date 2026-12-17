// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: B-rep geometry kernel (read-only CAM subset).
//
// Bootstrap backend: OCCT adapter (package G3). Long-term: native read-only kernel
// (build-plan/11), verified against OCCT with this port's conformance suite.
//
// Contract
//   Units:       mm, radians. All geometry in the model's own frame unless a Frame is given.
//   Threading:   const methods are safe to call concurrently on the same handle after load()
//                returns. load()/unload() must not race with queries on the same handle.
//   Determinism: identical inputs produce identical outputs (including FaceId values) across
//                runs, thread counts, and platforms.
//   Errors:      never throws; returns Result/Status. kNotFound for unknown handles/faces,
//                kUnsupported for capabilities the backend lacks (see capabilities()).
//   Lifetime:    handles stay valid until unload().
#pragma once

#include <string>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/frame.h"
#include "engine/types/ids.h"
#include "engine/types/mesh.h"
#include "engine/types/region2d.h"
#include "engine/types/result.h"

namespace cam {

struct ImportOptions {
  bool heal = true;               // run shape healing and report changes
  double unitScaleToMm = 0.0;     // 0 = use the file's declared units
};

enum class SurfaceType { kPlane, kCylinder, kCone, kSphere, kTorus, kBSpline, kOther };

struct FaceInfo {
  FaceId id;
  SurfaceType type = SurfaceType::kOther;
  double area = 0.0;              // mm^2
  Box3 bounds;
  // Plane: outward normal and a point. Cylinder/cone: axis direction and a point on the axis.
  Vec3 normalOrAxis;
  Vec3 point;
  double radius = 0.0;            // cylinder, sphere, torus major radius
  bool reversed = false;          // face orientation relative to the surface
  // Name the model file gives this face (STEP: the ADVANCED_FACE name), verbatim; empty if
  // none. Not unique (several faces may share a name) and only as stable across edits as the
  // producing CAD system makes it. Use it to find faces again after re-import; FaceId stays
  // the identity within one load. (RFC 0005)
  std::string name;
};

struct TessellationOptions {
  double chordal = 0.01;          // max distance triangle to surface, mm
  double angular = 0.5;           // max angle between adjacent normals, rad
  bool withFaceIds = true;
};

struct KernelCapabilities {
  bool importStep = false;
  bool importIges = false;
  bool tessellate = false;
  bool section = false;
  bool faces = false;
  bool faceNames = false;         // FaceInfo::name is read from model files (RFC 0005)
};

struct ImportReport {
  std::vector<std::string> warnings;  // healing actions, skipped entities, unit conversions
};

class GeometryKernel {
 public:
  virtual ~GeometryKernel() = default;

  virtual KernelCapabilities capabilities() const = 0;

  // Load a model. `uri` is a file path, or a backend-specific URI (fakes use "fake://...").
  virtual Result<ModelHandle> load(const std::string& uri, const ImportOptions& options,
                                   ImportReport* report = nullptr) = 0;
  virtual Status unload(ModelHandle model) = 0;

  virtual Result<Box3> boundingBox(ModelHandle model) const = 0;
  virtual Result<std::vector<FaceInfo>> faces(ModelHandle model) const = 0;
  virtual Result<Mesh> tessellate(ModelHandle model, const TessellationOptions& options) const = 0;

  // Planar section of the solid by the plane z = `z` in `frame` (frame-local coordinates).
  // Returns the material region in that plane, expressed in frame-local XY, following the
  // Region2D orientation conventions. Empty region if the plane misses the solid.
  virtual Result<Region2D> section(ModelHandle model, const Frame& frame, double z) const = 0;
};

}  // namespace cam
