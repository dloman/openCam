// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Reader for `opencam-part/1` exchange bundles, the files every "Send to openCam" CAD plugin
// writes (decision 0006, format spec docs/formats/opencam-part.md).
//
// Contract
//   - readBundle() takes the bundle folder. It reads and validates manifest.json, faces.json
//     and params.json; it checks that model.step exists but does not load it (importBundle()
//     in import.h does, through the GeometryKernel port).
//   - Every problem is reported: one Error whose message lists each problem on its own line,
//     prefixed with the file and JSON path. Codes: kNotFound (missing folder or file),
//     kUnsupported (format other than opencam-part/1), kParse (malformed JSON or wrong
//     types), kInvalidArgument (well-formed but invalid values).
//   - Unknown keys are not errors (later minor revisions may add optional keys); they are
//     returned in Bundle::warnings in file order.
//   - Zipped bundles (`.ocpart` files) are not read yet: unzip them first (task X1 follow-up).
//   - Pure apart from reading the files; deterministic.
#pragma once

#include <string>
#include <vector>

#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam::cad_import {

inline constexpr const char* kBundleFormat = "opencam-part/1";

// Where face names come from (manifest "faceNames").
enum class FaceNameSource {
  kStep,   // the ADVANCED_FACE names inside model.step (RFC 0005)
  kFaces,  // faces.json points, matched to model faces on import
  kNone,   // no names; faces cannot follow a re-send
};

struct SourceInfo {
  std::string cad;         // "SolidCraft", "FreeCAD", ...
  std::string cadVersion;  // optional
  std::string document;    // CAD's persistent document ID
  std::string part;        // part/body ID within the document
  std::string revision;    // optional, CAD's revision or save timestamp, informational
};

struct Manifest {
  SourceInfo source;
  std::string pluginName;
  std::string pluginVersion;
  std::string units;  // the CAD document's display units: "mm", "cm", "m", "in"
  FaceNameSource faceNames = FaceNameSource::kNone;
};

// One faces.json entry: the CAD's persistent face ID and a point strictly inside that face.
struct FaceEntry {
  std::string id;
  Vec3 point;          // mm, model.step's frame
  Vec3 normal;         // outward unit normal of the solid at `point`
  std::string surface; // optional: "plane", "cylinder", "cone", "sphere", "torus", "bspline", "other"
};

struct Parameter {
  std::string name;
  std::string value;  // numbers in shortest round-trip form, strings verbatim
  std::string unit;   // optional
};

struct Bundle {
  std::string folder;
  std::string modelPath;  // folder + "/model.step"
  Manifest manifest;
  std::vector<FaceEntry> faces;       // empty unless manifest.faceNames == kFaces
  std::vector<Parameter> parameters;  // from params.json, in file order
  std::vector<std::string> warnings;  // unknown keys, ignored files
};

Result<Bundle> readBundle(const std::string& folder);

// Same parts of the same CAD document: a newer bundle of this source replaces the model and
// remaps faces (decision 0006). Compares cad, document and part; ignores versions and revision.
bool sameSource(const Manifest& a, const Manifest& b);

}  // namespace cam::cad_import
