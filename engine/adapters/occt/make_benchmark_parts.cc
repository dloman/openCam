// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Writes the modelled benchmark parts (package B1) as STEP files:
//
//   bazel run //engine/adapters/occt:make_benchmark_parts -- "$PWD/benchmarks"
//
// writes benchmarks/iso10791_7/m1_{80,160,320}.step and benchmarks/nas979/cone_frustum.step.
// Dimensions and the choices we made where the published drawings leave things open are in
// benchmarks/README.md; benchmark_parts_test.cc checks every file against them analytically.
// The STEP header carries a fixed timestamp, so a rerun with the same OCCT version gives the
// same bytes.
//
// Frames (mm): M1 parts have the base square's corner at the origin, square edges along +X and
// +Y, and the bottom face at Z = 0. The cone frustum has its axis on Z and its base at Z = 0.

#include <APIHeaderSection_MakeHeader.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Interface_Static.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

// ISO 10791-7:2020 test piece M1 (positioning and contouring), figures for M1_80/160/320.
struct M1 {
  const char* name;
  double side;          // base square
  double circle;        // circle diameter (top level)
  double diamond;       // side of the square rotated by 30 degrees (middle level)
  double holeOffset;    // the four holes sit at centre +/- holeOffset in X and Y
  double bore;          // centre bore and hole diameter
  double counterbore;   // hole counterbore diameter
  double holeStep;      // counterbore depth = bore depth below it
  double base;          // base thickness (ours: the standard leaves it to the fixing method)
};
constexpr double kStep = 6.0;           // height of each profile level
constexpr double kSlope = 3.0 * kDeg;   // the two inclined faces of the lowest profile level
constexpr double kDiamondTurn = 30.0 * kDeg;

constexpr M1 kM1[] = {
    {"m1_80", 80.0, 54.0, 55.0, 26.0, 13.0, 14.0, 6.0, 25.0},
    {"m1_160", 160.0, 108.0, 110.0, 52.0, 26.0, 28.0, 6.0, 40.0},
    {"m1_320", 320.0, 218.0, 220.0, 100.0, 43.0, 45.0, 10.0, 60.0},
};

// NAS 979 cone frustum: 10 in base diameter, 2 in high, 15 degree half-apex angle.
constexpr double kConeBase = 254.0, kConeHeight = 50.8, kConeHalfAngle = 15.0 * kDeg;

using Pts = std::vector<std::pair<double, double>>;

TopoDS_Shape prism(const Pts& pts, double z0, double height) {
  BRepBuilderAPI_MakePolygon poly;
  for (const auto& [x, y] : pts) poly.Add(gp_Pnt(x, y, z0));
  poly.Close();
  const TopoDS_Shape face = BRepBuilderAPI_MakeFace(poly.Wire(), /*OnlyPlane=*/true).Shape();
  return BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, height)).Shape();
}

TopoDS_Shape cylinder(double x, double y, double z0, double diameter, double height) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), diameter / 2.0, height)
      .Shape();
}

TopoDS_Shape unify(const TopoDS_Shape& s) {
  ShapeUpgrade_UnifySameDomain u(s, /*UnifyEdges=*/true, /*UnifyFaces=*/true, /*ConcatBSplines=*/false);
  u.Build();
  return u.Shape();
}

// Lowest profile: the base square with its -X and -Y faces turned by 3 degrees about the
// corners (0, s) and (s, 0); they meet at (p, p).
Pts slopedSquare(double s) {
  const double t = std::tan(kSlope), p = s * t / (1.0 + t);
  return {{p, p}, {s, 0.0}, {s, s}, {0.0, s}};
}

TopoDS_Shape m1(const M1& m) {
  const double s = m.side, c = s / 2.0;
  const double zSloped = m.base, zDiamond = zSloped + kStep, zCircle = zDiamond + kStep;
  const double top = zCircle + kStep;

  TopoDS_Shape part = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), s, s, m.base).Shape();
  part = BRepAlgoAPI_Fuse(part, prism(slopedSquare(s), zSloped, kStep)).Shape();

  // Middle level: square turned 30 degrees about the centre. One corner reaches past the
  // inclined -Y face (0.19, 0.38, 0.76 mm for M1_80/160/320); it is trimmed to that face so the
  // part has no overhang.
  Pts diamond;
  const double h = m.diamond / 2.0;
  for (const auto& [u, v] : Pts{{-h, -h}, {h, -h}, {h, h}, {-h, h}}) {
    diamond.emplace_back(c + u * std::cos(kDiamondTurn) - v * std::sin(kDiamondTurn),
                         c + u * std::sin(kDiamondTurn) + v * std::cos(kDiamondTurn));
  }
  const TopoDS_Shape trimmed = BRepAlgoAPI_Common(prism(diamond, zDiamond, kStep),
                                                  prism(slopedSquare(s), zDiamond - 1.0, kStep + 2.0))
                                   .Shape();
  part = BRepAlgoAPI_Fuse(part, trimmed).Shape();
  part = BRepAlgoAPI_Fuse(part, cylinder(c, c, zCircle, m.circle, kStep)).Shape();

  // Centre bore through; four counterbored blind holes from the top of the lowest profile.
  part = BRepAlgoAPI_Cut(part, cylinder(c, c, -1.0, m.bore, top + 2.0)).Shape();
  for (double dx : {-m.holeOffset, m.holeOffset}) {
    for (double dy : {-m.holeOffset, m.holeOffset}) {
      const double x = c + dx, y = c + dy, z = zDiamond;
      part = BRepAlgoAPI_Cut(part, cylinder(x, y, z - m.holeStep, m.counterbore, m.holeStep + 1.0)).Shape();
      part = BRepAlgoAPI_Cut(part, cylinder(x, y, z - 2.0 * m.holeStep, m.bore, m.holeStep + 0.5)).Shape();
    }
  }
  return unify(part);
}

TopoDS_Shape coneFrustum() {
  const double r1 = kConeBase / 2.0, r2 = r1 - kConeHeight * std::tan(kConeHalfAngle);
  return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r1, r2, kConeHeight).Shape();
}

bool write(const TopoDS_Shape& shape, const std::filesystem::path& file, const std::string& title) {
  Interface_Static::SetCVal("write.step.unit", "MM");
  Interface_Static::SetCVal("write.step.schema", "AP214IS");
  STEPControl_Writer writer;
  if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) {
    std::fprintf(stderr, "cannot transfer %s\n", file.string().c_str());
    return false;
  }
  APIHeaderSection_MakeHeader header(writer.Model());
  header.SetName(new TCollection_HAsciiString(file.filename().string().c_str()));
  header.SetTimeStamp(new TCollection_HAsciiString("2026-12-15T00:00:00"));
  header.SetAuthorValue(1, new TCollection_HAsciiString("The cam contributors"));
  header.SetOrganizationValue(1, new TCollection_HAsciiString(""));
  header.SetDescriptionValue(1, new TCollection_HAsciiString(title.c_str()));
  if (writer.Write(file.string().c_str()) != IFSelect_RetDone) {
    std::fprintf(stderr, "cannot write %s\n", file.string().c_str());
    return false;
  }
  std::printf("wrote %s\n", file.string().c_str());
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: make_benchmark_parts <benchmarks directory>\n");
    return 2;
  }
  const std::filesystem::path dir(argv[1]);
  std::filesystem::create_directories(dir / "iso10791_7");
  std::filesystem::create_directories(dir / "nas979");
  try {
    bool ok = true;
    for (const M1& m : kM1) {
      ok = write(m1(m), dir / "iso10791_7" / (std::string(m.name) + ".step"),
                 std::string("After ISO 10791-7:2020 test piece ") + m.name + "; not for acceptance testing") &&
           ok;
    }
    ok = write(coneFrustum(), dir / "nas979" / "cone_frustum.step",
               "After the NAS 979 cone frustum; not for acceptance testing") &&
         ok;
    return ok ? 0 : 1;
  } catch (const Standard_Failure& e) {
    std::fprintf(stderr, "OCCT error: %s\n", e.what());
    return 1;
  }
}
