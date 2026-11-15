// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Writes STEP exports of the three FakeGeometryKernel parts to fixtures/step/:
//
//   bazel run //engine/adapters/occt:make_step_fixtures -- "$PWD/fixtures/step"
//
// The parts are built with OCCT primitives and booleans to the exact dimensions documented in
// engine/fakes/fake_geometry_kernel.h, then coplanar face splits are merged so face counts
// match the conformance expectations. The committed files are the reference; rerun this only
// when the parts change (the STEP header carries a timestamp, so reruns always differ).

#include <BRepAlgoAPI_Cut.hxx>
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
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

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

bool write(const TopoDS_Shape& shape, const std::filesystem::path& file, int expectedFaces) {
  const int faces = faceCount(shape);
  if (faces != expectedFaces) {
    std::fprintf(stderr, "%s: %d faces, expected %d\n", file.string().c_str(), faces, expectedFaces);
    return false;
  }
  Interface_Static::SetCVal("write.step.unit", "MM");
  Interface_Static::SetCVal("write.step.schema", "AP214IS");
  STEPControl_Writer writer;
  if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone ||
      writer.Write(file.string().c_str()) != IFSelect_RetDone) {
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
    bool ok = write(box(), dir / "box.step", 6);
    ok = write(pocketBlock(), dir / "pocket_block.step", 15) && ok;
    ok = write(plateWithHoles(), dir / "plate_with_holes.step", 10) && ok;
    return ok ? 0 : 1;
  } catch (const Standard_Failure& e) {
    std::fprintf(stderr, "OCCT error: %s\n", e.what());
    return 1;
  }
}
