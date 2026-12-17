// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "app/cad_import/face_naming.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace cam::cad_import {
namespace {

double dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross3(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// Closest point on triangle abc to p (Ericson, Real-Time Collision Detection, 5.1.5).
Vec3 closestOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c) {
  const Vec3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = dot3(ab, ap), d2 = dot3(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  const Vec3 bp = p - b;
  const double d3 = dot3(ab, bp), d4 = dot3(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
  const Vec3 cp = p - c;
  const double d5 = dot3(ab, cp), d6 = dot3(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  const double denom = 1.0 / (va + vb + vc);
  return a + ab * (vb * denom) + ac * (vc * denom);
}

const char* surfaceName(SurfaceType t) {
  switch (t) {
    case SurfaceType::kPlane: return "plane";
    case SurfaceType::kCylinder: return "cylinder";
    case SurfaceType::kCone: return "cone";
    case SurfaceType::kSphere: return "sphere";
    case SurfaceType::kTorus: return "torus";
    case SurfaceType::kBSpline: return "bspline";
    case SurfaceType::kOther: return "other";
  }
  return "other";
}

std::string idList(const std::set<FaceId>& ids) {
  std::string s;
  for (FaceId f : ids) s += (s.empty() ? "" : ", ") + std::to_string(f.value);
  return s;
}

}  // namespace

Result<std::vector<NamedFace>> nameFacesFromPoints(const std::vector<FaceInfo>& faces, const Mesh& mesh,
                                                   const std::vector<FaceEntry>& entries,
                                                   const MatchTolerances& tol,
                                                   std::vector<std::string>* warnings) {
  if (!isStructurallyValid(mesh) || !mesh.hasFaceIds())
    return makeError(ErrorCode::kInvalidArgument, "face matching needs a valid mesh with face IDs");
  std::map<FaceId, std::size_t> index;  // FaceId -> position in `faces`
  for (std::size_t i = 0; i < faces.size(); ++i) index[faces[i].id] = i;

  const double cosAngle = std::cos(tol.angle);
  std::vector<std::string> problems;
  std::map<FaceId, std::string> assigned;  // face -> entry id
  std::vector<NamedFace> out;
  out.reserve(faces.size());
  for (const auto& f : faces) out.push_back({f.id, {}});

  for (const FaceEntry& e : entries) {
    std::set<FaceId> hits;
    for (std::size_t t = 0; t < mesh.triangleCount(); ++t) {
      const Vec3 a = mesh.vertices[mesh.indices[3 * t]];
      const Vec3 b = mesh.vertices[mesh.indices[3 * t + 1]];
      const Vec3 c = mesh.vertices[mesh.indices[3 * t + 2]];
      const Vec3 p = e.point;
      // Cheap reject on the triangle's bounding box grown by the distance tolerance.
      if (p.x < std::min({a.x, b.x, c.x}) - tol.distance || p.x > std::max({a.x, b.x, c.x}) + tol.distance ||
          p.y < std::min({a.y, b.y, c.y}) - tol.distance || p.y > std::max({a.y, b.y, c.y}) + tol.distance ||
          p.z < std::min({a.z, b.z, c.z}) - tol.distance || p.z > std::max({a.z, b.z, c.z}) + tol.distance)
        continue;
      const Vec3 n = cross3(b - a, c - a);
      const double len = std::sqrt(dot3(n, n));
      if (len <= 0.0) continue;  // degenerate triangle: no normal to compare
      if (dot3(n, e.normal) / len < cosAngle) continue;
      const Vec3 d = p - closestOnTriangle(p, a, b, c);
      if (dot3(d, d) <= tol.distance * tol.distance) hits.insert(mesh.faceIds[t]);
    }
    if (hits.empty()) {
      problems.push_back("faces.json entry \"" + e.id + "\" matches no face");
      continue;
    }
    if (hits.size() > 1) {
      problems.push_back("faces.json entry \"" + e.id + "\" matches several faces (" + idList(hits) + ")");
      continue;
    }
    const FaceId hit = *hits.begin();
    auto it = index.find(hit);
    if (it == index.end()) {
      problems.push_back("faces.json entry \"" + e.id + "\" matches face " + std::to_string(hit.value) +
                         ", which the model's face list does not have");
      continue;
    }
    auto [prev, inserted] = assigned.emplace(hit, e.id);
    if (!inserted) {
      problems.push_back("faces.json entries \"" + prev->second + "\" and \"" + e.id + "\" both match face " +
                         std::to_string(hit.value));
      continue;
    }
    out[it->second].name = e.id;
    const FaceInfo& info = faces[it->second];
    if (warnings && !e.surface.empty() && e.surface != surfaceName(info.type))
      warnings->push_back("faces.json entry \"" + e.id + "\" says " + e.surface + ", the model has " +
                          surfaceName(info.type) + " (face " + std::to_string(hit.value) + ")");
  }
  if (!problems.empty()) {
    std::string msg;
    for (const auto& p : problems) msg += (msg.empty() ? "" : "\n") + p;
    return makeError(ErrorCode::kInvalidArgument, msg);
  }
  return out;
}

std::vector<NamedFace> namesFromModel(const std::vector<FaceInfo>& faces) {
  std::vector<NamedFace> out;
  out.reserve(faces.size());
  for (const auto& f : faces) out.push_back({f.id, f.name});
  return out;
}

FaceRemap remapFaces(const std::vector<NamedFace>& oldFaces, const std::vector<NamedFace>& newFaces) {
  std::map<std::string, std::vector<FaceId>> oldByName, newByName;
  FaceRemap r;
  for (const auto& f : oldFaces) {
    if (f.name.empty()) r.unnamed.push_back(f.id);
    else oldByName[f.name].push_back(f.id);
  }
  for (const auto& f : newFaces)
    if (!f.name.empty()) newByName[f.name].push_back(f.id);

  for (const auto& [name, ids] : oldByName) {
    auto it = newByName.find(name);
    if (it == newByName.end()) r.lost.push_back(name);
    else if (ids.size() == 1 && it->second.size() == 1) r.moved.push_back({name, ids[0], it->second[0]});
    else r.ambiguous.push_back(name);
  }
  for (const auto& [name, ids] : newByName)
    if (!oldByName.contains(name)) r.added.push_back(name);
  std::sort(r.unnamed.begin(), r.unnamed.end());
  return r;
}

std::optional<FaceId> newFaceFor(const FaceRemap& remap, FaceId oldId) {
  for (const auto& m : remap.moved)
    if (m.oldId == oldId) return m.newId;
  return std::nullopt;
}

}  // namespace cam::cad_import
