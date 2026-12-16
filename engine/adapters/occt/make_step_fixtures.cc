// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Writes STEP exports of the three FakeGeometryKernel parts to fixtures/step/:
//
//   bazel run //engine/adapters/occt:make_step_fixtures -- "$PWD/fixtures/step"
//
// The parts are built with OCCT primitives and booleans to the exact dimensions documented in
// engine/fakes/fake_geometry_kernel.h, then coplanar face splits are merged so face counts
// match the conformance expectations. Every face gets the name the fake kernel gives it (RFC
// 0005), written as the ADVANCED_FACE name the way CAD systems export persistent face names.
// The STEP header has a fixed timestamp, so a rerun with the same OCCT version gives the same
// bytes.

#include <APIHeaderSection_MakeHeader.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Interface_Static.hxx>
#include <STEPControl_Writer.hxx>
#include <StepRepr_RepresentationItem.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TransferBRep.hxx>
#include <TransferBRep_ShapeMapper.hxx>
#include <Transfer_FinderProcess.hxx>
#include <XSControl_TransferWriter.hxx>
#include <XSControl_WorkSession.hxx>
#include <Bnd_Box.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

namespace {

constexpr double kX = 100.0, kY = 60.0, kBlockZ = 20.0, kPlateZ = 10.0;
constexpr double kPocketX0 = 30.0, kPocketX1 = 70.0, kPocketY0 = 20.0, kPocketY1 = 40.0;
constexpr double kPocketR = 5.0, kPocketFloor = 12.0;
constexpr double kHoleR = 4.0;
const double kHoles[4][2] = {{15.0, 15.0}, {85.0, 15.0}, {85.0, 45.0}, {15.0, 45.0}};

TopoDS_Shape unify(const TopoDS_Shape& s) {
  ShapeUpgrade_UnifySameDomain u(s, /*UnifyEdges=*/true, /*UnifyFaces=*/true, /*ConcatBSplines=*/false);
  u.Build();
  return u.Shape();
}

TopoDS_Shape box() { return BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), kX, kY, kBlockZ).Shape(); }

// Rounded-rectangle prism from the pocket floor to above the top (no coplanar top faces).
TopoDS_Shape pocketTool() {
  const double r = kPocketR, z = kPocketFloor;
  const double x0 = kPocketX0, x1 = kPocketX1, y0 = kPocketY0, y1 = kPocketY1;
  const gp_Dir up(0, 0, 1);
  auto line = [z](double ax, double ay, double bx, double by) {
    return BRepBuilderAPI_MakeEdge(gp_Pnt(ax, ay, z), gp_Pnt(bx, by, z)).Edge();
  };
  auto arc = [&](double cx, double cy, double ax, double ay, double bx, double by) {
    const gp_Circ c(gp_Ax2(gp_Pnt(cx, cy, z), up), r);
    return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(c, gp_Pnt(ax, ay, z), gp_Pnt(bx, by, z), true).Value()).Edge();
  };
  BRepBuilderAPI_MakeWire w;
  w.Add(line(x0 + r, y0, x1 - r, y0));
  w.Add(arc(x1 - r, y0 + r, x1 - r, y0, x1, y0 + r));
  w.Add(line(x1, y0 + r, x1, y1 - r));
  w.Add(arc(x1 - r, y1 - r, x1, y1 - r, x1 - r, y1));
  w.Add(line(x1 - r, y1, x0 + r, y1));
  w.Add(arc(x0 + r, y1 - r, x0 + r, y1, x0, y1 - r));
  w.Add(line(x0, y1 - r, x0, y0 + r));
  w.Add(arc(x0 + r, y0 + r, x0, y0 + r, x0 + r, y0));
  const TopoDS_Shape face = BRepBuilderAPI_MakeFace(w.Wire(), /*OnlyPlane=*/true).Shape();
  return BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, kBlockZ - kPocketFloor + 1.0)).Shape();
}

TopoDS_Shape pocketBlock() { return unify(BRepAlgoAPI_Cut(box(), pocketTool()).Shape()); }

TopoDS_Shape plateWithHoles() {
  TopoDS_Shape plate = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), kX, kY, kPlateZ).Shape();
  for (const auto& h : kHoles) {
    const TopoDS_Shape pin =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(h[0], h[1], -1.0), gp_Dir(0, 0, 1)), kHoleR, kPlateZ + 2.0).Shape();
    plate = BRepAlgoAPI_Cut(plate, pin).Shape();
  }
  return unify(plate);
}

int faceCount(const TopoDS_Shape& s) {
  int n = 0;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) ++n;
  return n;
}

// The fake kernel's face names (engine/fakes/fake_geometry_kernel.h), recognised by where the
// face lies: outer faces by the side of the block they are on, everything else is a pocket
// wall or a hole depending on the part.
std::string faceName(const TopoDS_Face& face, double top, const char* innerName) {
  Bnd_Box b;
  BRepBndLib::AddOptimal(face, b, /*useTriangulation=*/false, /*useShapeTolerance=*/false);
  double x0, y0, z0, x1, y1, z1;
  b.Get(x0, y0, z0, x1, y1, z1);
  auto at = [](double v, double target) { return std::abs(v - target) < 1e-6; };
  if (at(z1, 0.0)) return "bottom";
  if (at(z0, top)) return "top";
  if (at(z0, kPocketFloor) && at(z1, kPocketFloor)) return "pocket_floor";
  if (at(x1, 0.0)) return "side_xmin";
  if (at(x0, kX)) return "side_xmax";
  if (at(y1, 0.0)) return "side_ymin";
  if (at(y0, kY)) return "side_ymax";
  return innerName;
}

bool nameFaces(STEPControl_Writer& writer, const TopoDS_Shape& shape, double top, const char* innerName) {
  const occ::handle<Transfer_FinderProcess> fp = writer.WS()->TransferWriter()->FinderProcess();
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    occ::handle<StepRepr_RepresentationItem> item;
    if (!fp->FindTypedTransient(TransferBRep::ShapeMapper(fp, face), STANDARD_TYPE(StepRepr_RepresentationItem), item))
      return false;
    item->SetName(new TCollection_HAsciiString(faceName(face, top, innerName).c_str()));
  }
  return true;
}

bool write(const TopoDS_Shape& shape, const std::filesystem::path& file, int expectedFaces, double top,
           const char* innerName) {
  const int faces = faceCount(shape);
  if (faces != expectedFaces) {
    std::fprintf(stderr, "%s: %d faces, expected %d\n", file.string().c_str(), faces, expectedFaces);
    return false;
  }
  Interface_Static::SetCVal("write.step.unit", "MM");
  Interface_Static::SetCVal("write.step.schema", "AP214IS");
  STEPControl_Writer writer;
  if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone || !nameFaces(writer, shape, top, innerName)) {
    std::fprintf(stderr, "cannot transfer %s\n", file.string().c_str());
    return false;
  }
  APIHeaderSection_MakeHeader header(writer.Model());
  header.SetTimeStamp(new TCollection_HAsciiString("2026-12-15T00:00:00"));
  if (writer.Write(file.string().c_str()) != IFSelect_RetDone) {
    std::fprintf(stderr, "cannot write %s\n", file.string().c_str());
    return false;
  }
  std::printf("wrote %s (%d faces)\n", file.string().c_str(), faces);
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: make_step_fixtures <output directory>\n");
    return 2;
  }
  const std::filesystem::path dir(argv[1]);
  std::filesystem::create_directories(dir);
  try {
    bool ok = write(box(), dir / "box.step", 6, kBlockZ, "");
    ok = write(pocketBlock(), dir / "pocket_block.step", 15, kBlockZ, "pocket_wall") && ok;
    ok = write(plateWithHoles(), dir / "plate_with_holes.step", 10, kPlateZ, "hole") && ok;
    return ok ? 0 : 1;
  } catch (const Standard_Failure& e) {
    std::fprintf(stderr, "OCCT error: %s\n", e.what());
    return 1;
  }
}
