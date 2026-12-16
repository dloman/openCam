// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/adapters/occt/occt_geometry_kernel.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Reader.hxx>
#include <NCollection_HSequence.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_Sequence.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_Reader.hxx>
#include <StepData_StepModel.hxx>
#include <StepRepr_RepresentationItem.hxx>
#include <StepShape_Face.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeExtend_Status.hxx>
#include <ShapeFix_Shape.hxx>
#include <Standard_Failure.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_TShape.hxx>
#include <TransferBRep.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <filesystem>
#include <map>
#include <mutex>
#include <numeric>
#include <tuple>
#include <utility>

#include "engine/types/units.h"

namespace cam::adapters {

struct OcctGeometryKernel::Model {
  TopoDS_Shape shape;
  std::vector<TopoDS_Face> faces;  // faces[i] has FaceId i + 1
  std::vector<FaceInfo> info;      // same order
  Box3 bounds;
  mutable std::mutex mutex;        // tessellate() and section() write caches into `shape`
};

namespace {

using ShapeMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

// Face names from the file (RFC 0005), keyed by the face's TShape: a face placed by an assembly
// location is still the same named entity.
using FaceNames = std::map<const TopoDS_TShape*, std::string>;

struct NamedFace {
  TopoDS_Shape face;
  std::string name;
};
using ShapeSeq = NCollection_HSequence<TopoDS_Shape>;

// A section plane closer than this to a parallel planar face counts as lying on it.
constexpr double kCoplanarTol = 1e-7;
// How far such a plane moves up (half-open convention: material just above the face).
constexpr double kCoplanarNudge = 1e-6;
// Gap allowed when chaining section edges into closed loops.
constexpr double kWireTol = 1e-5;
// Canonical face order compares coordinates and areas rounded to this resolution.
constexpr double kOrderResolution = 1e-6;

Vec3 toVec3(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }
Vec3 toVec3(const gp_Dir& d) { return {d.X(), d.Y(), d.Z()}; }
gp_Pnt toPnt(Vec3 v) { return gp_Pnt(v.x, v.y, v.z); }

Vec2 localXY(const Frame& frame, const gp_Pnt& p) {
  const Vec3 l = frame.toLocal(toVec3(p));
  return {l.x, l.y};
}

std::string lowerExtension(const std::string& uri) {
  std::string ext = std::filesystem::path(uri).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return ext;
}

Result<Box3> exactBounds(const TopoDS_Shape& shape) {
  Bnd_Box b;
  BRepBndLib::AddOptimal(shape, b, /*useTriangulation=*/false, /*useShapeTolerance=*/false);
  if (b.IsVoid()) return makeError(ErrorCode::kGeometry, "model has no bounded geometry");
  double x0, y0, z0, x1, y1, z1;
  b.Get(x0, y0, z0, x1, y1, z1);
  return Box3{{x0, y0, z0}, {x1, y1, z1}};
}

int countShapes(const TopoDS_Shape& shape, TopAbs_ShapeEnum type) {
  ShapeMap m;
  TopExp::MapShapes(shape, type, m);
  return m.Extent();
}

// FaceInfo without the id. `reversed` is true when the face normal (pointing away from the
// material) is opposite the surface's natural normal: the plane's axis direction, or for
// cylinders, cones, spheres and tori the direction away from the axis or center. So a hole
// wall or a concave pocket corner is a reversed cylinder, matching the fake kernel.
FaceInfo describeFace(const TopoDS_Face& face) {
  FaceInfo f;
  const bool faceReversed = face.Orientation() == TopAbs_REVERSED;
  BRepAdaptor_Surface s(face, /*restriction=*/false);
  // For a left-handed placement the parametric normal (D1U x D1V) is opposite the natural one.
  auto naturalFlip = [](const gp_Ax3& ax) { return !ax.Direct(); };
  switch (s.GetType()) {
    case GeomAbs_Plane: {
      const gp_Pln pln = s.Plane();
      f.type = SurfaceType::kPlane;
      // Outward normal of the face: parametric normal, flipped for a reversed face.
      gp_Dir n = pln.Position().XDirection().Crossed(pln.Position().YDirection());
      if (faceReversed) n.Reverse();
      f.normalOrAxis = toVec3(n);
      f.point = toVec3(pln.Location());
      f.reversed = n.Dot(pln.Axis().Direction()) < 0.0;
      break;
    }
    case GeomAbs_Cylinder: {
      const gp_Cylinder c = s.Cylinder();
      f.type = SurfaceType::kCylinder;
      f.normalOrAxis = toVec3(c.Axis().Direction());
      f.point = toVec3(c.Location());
      f.radius = c.Radius();
      f.reversed = faceReversed != naturalFlip(c.Position());
      break;
    }
    case GeomAbs_Cone: {
      const gp_Cone c = s.Cone();
      f.type = SurfaceType::kCone;
      f.normalOrAxis = toVec3(c.Axis().Direction());
      f.point = toVec3(c.Location());
      f.radius = c.RefRadius();
      f.reversed = faceReversed != naturalFlip(c.Position());
      break;
    }
    case GeomAbs_Sphere: {
      const gp_Sphere c = s.Sphere();
      f.type = SurfaceType::kSphere;
      f.normalOrAxis = toVec3(c.Position().Direction());
      f.point = toVec3(c.Location());
      f.radius = c.Radius();
      f.reversed = faceReversed != naturalFlip(c.Position());
      break;
    }
    case GeomAbs_Torus: {
      const gp_Torus c = s.Torus();
      f.type = SurfaceType::kTorus;
      f.normalOrAxis = toVec3(c.Axis().Direction());
      f.point = toVec3(c.Location());
      f.radius = c.MajorRadius();
      f.reversed = faceReversed != naturalFlip(c.Position());
      break;
    }
    case GeomAbs_BSplineSurface:
    case GeomAbs_BezierSurface:
      f.type = SurfaceType::kBSpline;
      f.reversed = faceReversed;
      break;
    default:
      f.type = SurfaceType::kOther;
      f.reversed = faceReversed;
      break;
  }
  GProp_GProps props;
  BRepGProp::SurfaceProperties(face, props);
  f.area = props.Mass();
  if (auto b = exactBounds(face); b.ok()) f.bounds = b.value();
  return f;
}

std::int64_t quantize(double v) { return static_cast<std::int64_t>(std::llround(v / kOrderResolution)); }

// Canonical order: geometry only, so re-exporting the same part keeps its face IDs.
auto orderKey(const FaceInfo& f) {
  const Box3& b = f.bounds;
  return std::make_tuple(quantize(b.min.z), quantize(b.min.y), quantize(b.min.x), quantize(b.max.z),
                         quantize(b.max.y), quantize(b.max.x), static_cast<int>(f.type), quantize(f.area));
}

void buildFaceTable(OcctGeometryKernel::Model& m, const FaceNames& names) {
  ShapeMap map;
  TopExp::MapShapes(m.shape, TopAbs_FACE, map);
  std::vector<TopoDS_Face> faces;
  std::vector<FaceInfo> info;
  for (int i = 1; i <= map.Extent(); ++i) {
    faces.push_back(TopoDS::Face(map(i)));
    info.push_back(describeFace(faces.back()));
    if (auto it = names.find(faces.back().TShape().get()); it != names.end()) info.back().name = it->second;
  }
  std::vector<std::size_t> order(faces.size());
  std::iota(order.begin(), order.end(), 0);
  // Stable: faces with identical keys keep the file's order.
  std::stable_sort(order.begin(), order.end(),
                   [&](std::size_t a, std::size_t b) { return orderKey(info[a]) < orderKey(info[b]); });
  for (std::size_t rank = 0; rank < order.size(); ++rank) {
    m.faces.push_back(faces[order[rank]]);
    m.info.push_back(info[order[rank]]);
    m.info.back().id = FaceId{rank + 1};
  }
}

struct StepRead {
  TopoDS_Shape shape;
  std::vector<NamedFace> names;  // faces whose STEP entity has a non-empty name
};

// Each STEP face entity's name, found through the transfer that produced its face.
std::vector<NamedFace> stepFaceNames(const STEPControl_Reader& reader) {
  std::vector<NamedFace> out;
  const occ::handle<StepData_StepModel> model = reader.StepModel();
  const occ::handle<Transfer_TransientProcess>& tp = reader.WS()->TransferReader()->TransientProcess();
  if (model.IsNull() || tp.IsNull()) return out;
  for (int i = 1; i <= model->NbEntities(); ++i) {
    const auto face = occ::handle<StepShape_Face>::DownCast(model->Value(i));
    if (face.IsNull() || face->Name().IsNull() || face->Name()->Length() == 0) continue;
    const TopoDS_Shape shape = TransferBRep::ShapeResult(tp, face);
    if (shape.IsNull() || shape.ShapeType() != TopAbs_FACE) continue;
    out.push_back({shape, face->Name()->ToCString()});
  }
  return out;
}

Result<StepRead> readStep(const std::string& path, ImportReport* report) {
  STEPControl_Reader reader;
  if (reader.ReadFile(path.c_str()) != IFSelect_RetDone)
    return makeError(ErrorCode::kParse, "cannot parse STEP file: " + path);
  if (report) {
    NCollection_Sequence<TCollection_AsciiString> lengths, angles, solidAngles;
    reader.FileUnits(lengths, angles, solidAngles);
    for (int i = 1; i <= lengths.Length(); ++i) {
      TCollection_AsciiString u = lengths(i);
      u.LowerCase();
      if (u != "mm" && u != "millimetre" && u != "millimeter")
        report->warnings.push_back("converted lengths from " + std::string(lengths(i).ToCString()) + " to mm");
    }
  }
  const int roots = reader.NbRootsForTransfer();
  const int transferred = reader.TransferRoots();
  if (transferred == 0) return makeError(ErrorCode::kParse, "STEP file has no transferable shapes: " + path);
  if (report && transferred < roots)
    report->warnings.push_back("transferred " + std::to_string(transferred) + " of " + std::to_string(roots) +
                               " STEP root entities");
  return StepRead{reader.OneShape(), stepFaceNames(reader)};
}

Result<StepRead> readIges(const std::string& path, ImportReport* report) {
  IGESControl_Reader reader;
  if (reader.ReadFile(path.c_str()) != IFSelect_RetDone)
    return makeError(ErrorCode::kParse, "cannot parse IGES file: " + path);
  const int roots = reader.NbRootsForTransfer();
  const int transferred = reader.TransferRoots();
  if (transferred == 0) return makeError(ErrorCode::kParse, "IGES file has no transferable shapes: " + path);
  if (report && transferred < roots)
    report->warnings.push_back("transferred " + std::to_string(transferred) + " of " + std::to_string(roots) +
                               " IGES root entities");
  return StepRead{reader.OneShape(), {}};  // IGES names are not read (RFC 0005)
}

// --- Sections ---------------------------------------------------------------------------

void setStart(CurveSeg2& s, Vec2 p) {
  std::visit([p](auto& seg) { seg.start = p; }, s);
}

// Converts one oriented section edge to segments in frame-local XY.
void appendEdge(const TopoDS_Edge& edge, const Frame& frame, std::vector<CurveSeg2>& out) {
  BRepAdaptor_Curve c(edge);
  const double f = c.FirstParameter(), l = c.LastParameter();
  const bool forward = edge.Orientation() != TopAbs_REVERSED;
  const gp_Pnt p0 = c.Value(forward ? f : l), p1 = c.Value(forward ? l : f);
  switch (c.GetType()) {
    case GeomAbs_Line:
      out.push_back(LineSeg2{localXY(frame, p0), localXY(frame, p1)});
      return;
    case GeomAbs_Circle: {
      const gp_Circ circ = c.Circle();
      // gp_Circ parameters increase counter-clockwise about its (right-handed) axis.
      const bool axisAlongFrameZ = dot(toVec3(circ.Axis().Direction()), frame.z) > 0.0;
      ArcSeg2 a;
      a.center = localXY(frame, circ.Location());
      a.start = localXY(frame, p0);
      a.end = std::abs((l - f) - 2.0 * kPi) < 1e-9 ? a.start : localXY(frame, p1);
      a.ccw = axisAlongFrameZ == forward;
      out.push_back(a);
      return;
    }
    default: {
      GCPnts_QuasiUniformDeflection d(c, OcctGeometryKernel::kSectionDeflection, f, l);
      std::vector<Vec2> pts;
      if (d.IsDone() && d.NbPoints() >= 2) {
        for (int i = 1; i <= d.NbPoints(); ++i) pts.push_back(localXY(frame, d.Value(i)));
      } else {
        constexpr int kFallback = 64;
        for (int i = 0; i <= kFallback; ++i) pts.push_back(localXY(frame, c.Value(f + (l - f) * i / kFallback)));
      }
      if (!forward) std::reverse(pts.begin(), pts.end());
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) out.push_back(LineSeg2{pts[i], pts[i + 1]});
      return;
    }
  }
}

// Polygon approximation of a loop, only for point-in-loop tests.
std::vector<Vec2> polygonOf(const Loop2D& loop) {
  std::vector<Vec2> pts;
  for (const auto& s : loop.segs) {
    const bool arc = std::holds_alternative<ArcSeg2>(s);
    const int n = arc ? 64 : 1;
    for (int i = 0; i < n; ++i) pts.push_back(pointAt(s, static_cast<double>(i) / n));
  }
  return pts;
}

bool insidePolygon(const std::vector<Vec2>& poly, Vec2 p) {
  bool in = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Vec2 a = poly[i], b = poly[j];
    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) in = !in;
  }
  return in;
}

// Orients loops by nesting depth (even = outer, counter-clockwise; odd = hole, clockwise) and
// orders each outer loop before its holes.
Region2D orient(std::vector<Loop2D> loops) {
  const std::size_t n = loops.size();
  std::vector<std::vector<Vec2>> polys(n);
  std::vector<double> absArea(n);
  for (std::size_t i = 0; i < n; ++i) {
    polys[i] = polygonOf(loops[i]);
    absArea[i] = std::abs(signedArea(loops[i]));
  }
  std::vector<int> depth(n, 0);
  std::vector<std::ptrdiff_t> parent(n, -1);
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 probe = pointAt(loops[i].segs.front(), 0.5);
    for (std::size_t j = 0; j < n; ++j) {
      if (i == j || absArea[j] <= absArea[i] || !insidePolygon(polys[j], probe)) continue;
      ++depth[i];
      if (parent[i] < 0 || absArea[j] < absArea[static_cast<std::size_t>(parent[i])]) parent[i] = static_cast<std::ptrdiff_t>(j);
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    const bool wantCcw = depth[i] % 2 == 0;
    if (isCounterClockwise(loops[i]) != wantCcw) loops[i] = reversed(loops[i]);
  }
  Region2D r;
  for (std::size_t i = 0; i < n; ++i) {
    if (depth[i] % 2 != 0) continue;
    r.loops.push_back(loops[i]);
    for (std::size_t j = 0; j < n; ++j)
      if (depth[j] % 2 != 0 && parent[j] == static_cast<std::ptrdiff_t>(i)) r.loops.push_back(loops[j]);
  }
  return r;
}

Error fromException(const char* what, const std::string& context) {
  return makeError(ErrorCode::kInternal, context + ": " + (what ? what : "unknown OCCT error"));
}

}  // namespace

OcctGeometryKernel::OcctGeometryKernel() = default;
OcctGeometryKernel::~OcctGeometryKernel() = default;

KernelCapabilities OcctGeometryKernel::capabilities() const {
  KernelCapabilities c;
  c.importStep = true;
  c.importIges = true;
  c.tessellate = true;
  c.section = true;
  c.faces = true;
  c.faceNames = true;
  return c;
}

Result<ModelHandle> OcctGeometryKernel::load(const std::string& uri, const ImportOptions& options,
                                             ImportReport* report) {
  if (options.unitScaleToMm != 0.0)
    return makeError(ErrorCode::kUnsupported, "occt: unitScaleToMm override is not supported yet");
  std::error_code ec;
  if (!std::filesystem::is_regular_file(uri, ec)) return makeError(ErrorCode::kNotFound, "no such file: " + uri);
  const std::string ext = lowerExtension(uri);
  const bool step = ext == ".step" || ext == ".stp";
  const bool iges = ext == ".iges" || ext == ".igs";
  if (!step && !iges) return makeError(ErrorCode::kUnsupported, "occt: unknown model file type '" + ext + "'");
  if (report) report->warnings.clear();
  try {
    auto shape = step ? readStep(uri, report) : readIges(uri, report);
    if (!shape.ok()) return shape.error();
    auto model = std::make_unique<Model>();
    model->shape = shape.value().shape;
    std::vector<NamedFace> named = shape.value().names;
    bool valid = BRepCheck_Analyzer(model->shape).IsValid();
    if (options.heal) {
      // ShapeFix reports "done" even for clean files (it always settles tolerances and
      // parameter curves), so only topology changes and repairs are worth reporting.
      const TopAbs_ShapeEnum kinds[] = {TopAbs_SOLID, TopAbs_FACE, TopAbs_EDGE};
      const char* const names[] = {"solids", "faces", "edges"};
      int before[3];
      for (int i = 0; i < 3; ++i) before[i] = countShapes(model->shape, kinds[i]);
      ShapeFix_Shape fix(model->shape);
      fix.Perform();
      if (fix.Status(ShapeExtend_DONE)) {
        model->shape = fix.Shape();
        // Faces healing replaced or split keep the original face's name.
        std::vector<NamedFace> healed;
        for (const NamedFace& n : named) {
          const TopoDS_Shape result = fix.Context()->Value(n.face);
          for (TopExp_Explorer ex(result, TopAbs_FACE); ex.More(); ex.Next()) healed.push_back({ex.Current(), n.name});
        }
        named = std::move(healed);
        const bool wasValid = valid;
        valid = BRepCheck_Analyzer(model->shape).IsValid();
        if (report) {
          if (!wasValid && valid) report->warnings.push_back("shape healing repaired an invalid B-rep");
          for (int i = 0; i < 3; ++i) {
            const int after = countShapes(model->shape, kinds[i]);
            if (after != before[i])
              report->warnings.push_back(std::string("shape healing changed ") + names[i] + ": " +
                                         std::to_string(before[i]) + " -> " + std::to_string(after));
          }
        }
      }
    }
    if (report && !valid) report->warnings.push_back("model is not a valid B-rep after import (BRepCheck)");
    if (countShapes(model->shape, TopAbs_FACE) == 0)
      return makeError(ErrorCode::kGeometry, "model has no faces: " + uri);
    auto b = exactBounds(model->shape);
    if (!b.ok()) return b.error();
    model->bounds = b.value();
    FaceNames names;
    for (const NamedFace& n : named) names.emplace(n.face.TShape().get(), n.name);
    buildFaceTable(*model, names);
    const std::uint64_t h = next_++;
    models_[h] = std::move(model);
    return ModelHandle{h};
  } catch (const Standard_Failure& e) {
    return fromException(e.what(), "occt: loading " + uri);
  } catch (const std::exception& e) {
    return fromException(e.what(), "occt: loading " + uri);
  } catch (...) {
    return fromException(nullptr, "occt: loading " + uri);
  }
}

Status OcctGeometryKernel::unload(ModelHandle model) {
  if (models_.erase(model.value) == 0) return makeError(ErrorCode::kNotFound, "unknown model handle");
  return Status::Ok();
}

Result<OcctGeometryKernel::Model*> OcctGeometryKernel::find(ModelHandle model) const {
  auto it = models_.find(model.value);
  if (it == models_.end()) return makeError(ErrorCode::kNotFound, "unknown model handle");
  return it->second.get();
}

Result<Box3> OcctGeometryKernel::boundingBox(ModelHandle model) const {
  auto m = find(model);
  if (!m.ok()) return m.error();
  return m.value()->bounds;
}

Result<std::vector<FaceInfo>> OcctGeometryKernel::faces(ModelHandle model) const {
  auto m = find(model);
  if (!m.ok()) return m.error();
  return m.value()->info;
}

Result<Mesh> OcctGeometryKernel::tessellate(ModelHandle model, const TessellationOptions& options) const {
  auto found = find(model);
  if (!found.ok()) return found.error();
  if (!(options.chordal > 0.0) || !(options.angular > 0.0))
    return makeError(ErrorCode::kInvalidArgument, "tessellation tolerances must be positive");
  const Model& m = *found.value();
  std::lock_guard<std::mutex> lock(m.mutex);
  try {
    BRepTools::Clean(m.shape);  // drop triangulations from earlier calls with other options
    BRepMesh_IncrementalMesh mesher(m.shape, options.chordal, /*isRelative=*/false, options.angular,
                                    /*isInParallel=*/false);  // serial: deterministic output
    if (!mesher.IsDone()) return makeError(ErrorCode::kGeometry, "occt: meshing failed");
    Mesh mesh;
    for (std::size_t i = 0; i < m.faces.size(); ++i) {
      const TopoDS_Face& face = m.faces[i];
      TopLoc_Location loc;
      const occ::handle<Poly_Triangulation> tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull()) return makeError(ErrorCode::kGeometry, "occt: face " + std::to_string(i + 1) + " was not meshed");
      const gp_Trsf trsf = loc.Transformation();
      const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
      for (int n = 1; n <= tri->NbNodes(); ++n) mesh.vertices.push_back(toVec3(tri->Node(n).Transformed(trsf)));
      const bool flip = face.Orientation() == TopAbs_REVERSED;
      for (int t = 1; t <= tri->NbTriangles(); ++t) {
        int a, b, c;
        tri->Triangle(t).Get(a, b, c);
        if (flip) std::swap(b, c);
        mesh.indices.push_back(base + static_cast<std::uint32_t>(a - 1));
        mesh.indices.push_back(base + static_cast<std::uint32_t>(b - 1));
        mesh.indices.push_back(base + static_cast<std::uint32_t>(c - 1));
        if (options.withFaceIds) mesh.faceIds.push_back(m.info[i].id);
      }
    }
    return mesh;
  } catch (const Standard_Failure& e) {
    return fromException(e.what(), "occt: tessellate");
  } catch (const std::exception& e) {
    return fromException(e.what(), "occt: tessellate");
  }
}

Result<Region2D> OcctGeometryKernel::section(ModelHandle model, const Frame& frame, double z) const {
  auto found = find(model);
  if (!found.ok()) return found.error();
  if (!frame.isValid(1e-9)) return makeError(ErrorCode::kInvalidArgument, "section frame is not orthonormal and right-handed");
  const Model& m = *found.value();

  // Half-open convention: a plane lying on a parallel planar face moves just above it.
  double zEval = z;
  for (const FaceInfo& f : m.info) {
    if (f.type != SurfaceType::kPlane || std::abs(std::abs(dot(f.normalOrAxis, frame.z)) - 1.0) > 1e-12) continue;
    if (std::abs(frame.toLocal(f.point).z - z) < kCoplanarTol) {
      zEval = z + kCoplanarNudge;
      break;
    }
  }

  std::lock_guard<std::mutex> lock(m.mutex);
  try {
    const gp_Pln plane(toPnt(frame.toParent({0, 0, zEval})), gp_Dir(frame.z.x, frame.z.y, frame.z.z));
    BRepAlgoAPI_Section sec(m.shape, plane, /*PerformNow=*/false);
    sec.ComputePCurveOn1(false);
    sec.Approximation(false);
    sec.Build();
    if (!sec.IsDone()) return makeError(ErrorCode::kGeometry, "occt: section failed");

    const occ::handle<ShapeSeq> edges = new ShapeSeq();
    for (TopExp_Explorer ex(sec.Shape(), TopAbs_EDGE); ex.More(); ex.Next()) edges->Append(ex.Current());
    if (edges->IsEmpty()) return Region2D{};

    const occ::handle<ShapeSeq> wires = ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, kWireTol, false);
    std::vector<Loop2D> loops;
    for (int w = 1; w <= wires->Length(); ++w) {
      const TopoDS_Wire wire = TopoDS::Wire(wires->Value(w));
      if (!BRep_Tool::IsClosed(wire)) return makeError(ErrorCode::kGeometry, "occt: section produced an open loop");
      Loop2D loop;
      for (BRepTools_WireExplorer we(wire); we.More(); we.Next()) appendEdge(we.Current(), frame, loop.segs);
      if (loop.segs.empty()) continue;
      // Close sub-tolerance gaps between edges exactly.
      for (std::size_t i = 1; i < loop.segs.size(); ++i) setStart(loop.segs[i], endPoint(loop.segs[i - 1]));
      if (loop.segs.size() > 1) setStart(loop.segs.front(), endPoint(loop.segs.back()));
      if (std::abs(signedArea(loop)) > 1e-12) loops.push_back(std::move(loop));
    }
    return orient(std::move(loops));
  } catch (const Standard_Failure& e) {
    return fromException(e.what(), "occt: section");
  } catch (const std::exception& e) {
    return fromException(e.what(), "occt: section");
  }
}

}  // namespace cam::adapters
