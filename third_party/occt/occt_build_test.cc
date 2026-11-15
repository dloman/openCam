// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Build test for //third_party/occt (package G2). Two things are checked:
//   1. Linkage: every OCCT toolkit is loaded as its own shared library at run time (LGPL
//      relinking requirement). If any toolkit were linked statically, its library would not
//      appear in the process image list.
//   2. Each toolkit G3 needs actually works: primitives, booleans, sections, meshing, healing,
//      and STEP / IGES round trips, with exact analytic expectations.
// This is not the GeometryKernel adapter (G3) and does not test it.

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <DE_Wrapper.hxx>
#include <GProp_GProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <Interface_Static.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeFix_Shape.hxx>
#include <Standard_Version.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#else
#include <link.h>
#endif

#include "engine/testing/cam_test.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

const char* const kToolkits[] = {
    "TKernel", "TKMath",  "TKG2d",       "TKG3d", "TKGeomBase", "TKBRep",
    "TKGeomAlgo", "TKTopAlgo", "TKPrim", "TKShHealing", "TKBO", "TKBool",
    "TKMesh",  "TKDE",    "TKXSBase", "TKDESTEP", "TKDEIGES",
};

#if !defined(_WIN32)
std::vector<std::string> loadedImages() {
  std::vector<std::string> names;
#if defined(__APPLE__)
  for (uint32_t i = 0; i < _dyld_image_count(); ++i) names.emplace_back(_dyld_get_image_name(i));
#else
  dl_iterate_phdr(
      [](dl_phdr_info* info, size_t, void* out) {
        static_cast<std::vector<std::string>*>(out)->emplace_back(info->dlpi_name ? info->dlpi_name : "");
        return 0;
      },
      &names);
#endif
  return names;
}
#endif

bool toolkitLoaded(const std::string& toolkit) {
#if defined(_WIN32)
  return GetModuleHandleA((toolkit + ".dll").c_str()) != nullptr;
#else
  const std::string file = "lib" + toolkit + ".so";
  for (const std::string& image : loadedImages()) {
    if (image.size() >= file.size() + 1 &&
        image.compare(image.size() - file.size() - 1, std::string::npos, "/" + file) == 0) {
      return true;
    }
  }
  return false;
#endif
}

std::filesystem::path tempPath(const char* name) {
  const char* dir = std::getenv("TEST_TMPDIR");
  return (dir ? std::filesystem::path(dir) : std::filesystem::temp_directory_path()) / name;
}

double volume(const TopoDS_Shape& shape) {
  GProp_GProps props;
  BRepGProp::VolumeProperties(shape, props);
  return props.Mass();
}

int count(const TopoDS_Shape& shape, TopAbs_ShapeEnum type) {
  int n = 0;
  for (TopExp_Explorer ex(shape, type); ex.More(); ex.Next()) ++n;
  return n;
}

// 10 x 20 x 30 mm block with a through hole of radius 4 mm along Z at (5, 10).
TopoDS_Shape blockWithHole() {
  TopoDS_Shape box = BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape();
  TopoDS_Shape pin =
      BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5.0, 10.0, -1.0), gp_Dir(0.0, 0.0, 1.0)), 4.0, 32.0)
          .Shape();
  BRepAlgoAPI_Cut cut(box, pin);
  CAM_EXPECT(cut.IsDone());
  return cut.Shape();
}

const double kBlockVolume = 10.0 * 20.0 * 30.0 - kPi * 4.0 * 4.0 * 30.0;

}  // namespace

CAM_TEST(OcctBuild, VersionIsPinned) {
  CAM_EXPECT(OCC_VERSION_HEX == 0x080001);
  CAM_EXPECT(std::string(OCC_VERSION_COMPLETE) == "8.0.1");
}

CAM_TEST(OcctBuild, EveryToolkitIsASharedLibrary) {
  // Touch something from the data-exchange toolkits so the linker keeps them. The MSVC
  // linker records a DLL import only if a symbol from it is used; TKDE has no run-time user
  // in the toolkits we build (its only users, the DE_Wrapper providers, are left out), so
  // without the GlobalWrapper call TKDE.dll would correctly not be loaded at all.
  STEPControl_Reader step;
  IGESControl_Reader iges;
  CAM_EXPECT(!DE_Wrapper::GlobalWrapper().IsNull());
  for (const char* toolkit : kToolkits) {
    const bool loaded = toolkitLoaded(toolkit);
    if (!loaded) ::cam::testing::reportFailure(__FILE__, __LINE__, std::string("not loaded as a shared library: ") + toolkit);
  }
}

CAM_TEST(OcctBuild, BooleanAndVolume) {
  const TopoDS_Shape part = blockWithHole();
  CAM_EXPECT_NEAR(volume(part), kBlockVolume, 1e-6 * kBlockVolume);
  CAM_EXPECT(count(part, TopAbs_SOLID) == 1);
  CAM_EXPECT(count(part, TopAbs_FACE) == 7);  // 6 box faces + cylindrical hole wall

  Bnd_Box box;
  BRepBndLib::AddOptimal(part, box, /*useTriangulation=*/false, /*useShapeTolerance=*/false);
  double x0, y0, z0, x1, y1, z1;
  box.Get(x0, y0, z0, x1, y1, z1);
  CAM_EXPECT_NEAR(x0, 0.0, 1e-7);
  CAM_EXPECT_NEAR(y0, 0.0, 1e-7);
  CAM_EXPECT_NEAR(z0, 0.0, 1e-7);
  CAM_EXPECT_NEAR(x1, 10.0, 1e-7);
  CAM_EXPECT_NEAR(y1, 20.0, 1e-7);
  CAM_EXPECT_NEAR(z1, 30.0, 1e-7);
}

CAM_TEST(OcctBuild, PlanarSection) {
  const TopoDS_Shape part = blockWithHole();
  BRepAlgoAPI_Section section(part, gp_Pln(gp_Pnt(0.0, 0.0, 12.5), gp_Dir(0.0, 0.0, 1.0)),
                              /*PerformNow=*/true);
  CAM_ASSERT(section.IsDone());
  // Outer rectangle (4 lines) and the hole (a full circle, 1 or 2 edges depending on seams).
  const int edges = count(section.Shape(), TopAbs_EDGE);
  CAM_EXPECT(edges == 5 || edges == 6);
  GProp_GProps props;
  BRepGProp::LinearProperties(section.Shape(), props);
  CAM_EXPECT_NEAR(props.Mass(), 2.0 * (10.0 + 20.0) + 2.0 * kPi * 4.0, 1e-6);
}

CAM_TEST(OcctBuild, MeshEveryFace) {
  const TopoDS_Shape part = blockWithHole();
  BRepMesh_IncrementalMesh mesher(part, /*linearDeflection=*/0.01, /*isRelative=*/false,
                                  /*angularDeflection=*/0.1, /*isInParallel=*/false);
  CAM_ASSERT(mesher.IsDone());
  int faces = 0;
  for (TopExp_Explorer ex(part, TopAbs_FACE); ex.More(); ex.Next()) {
    TopLoc_Location loc;
    const occ::handle<Poly_Triangulation> tri = BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
    CAM_EXPECT(!tri.IsNull() && tri->NbTriangles() > 0);
    ++faces;
  }
  CAM_EXPECT(faces == 7);
}

CAM_TEST(OcctBuild, ShapeHealing) {
  ShapeFix_Shape fix(blockWithHole());
  fix.Perform();
  CAM_EXPECT_NEAR(volume(fix.Shape()), kBlockVolume, 1e-6 * kBlockVolume);
}

CAM_TEST(OcctBuild, StepRoundTrip) {
  const std::string file = tempPath("occt_build_test.step").string();
  STEPControl_Writer writer;
  CAM_ASSERT(writer.Transfer(blockWithHole(), STEPControl_AsIs) == IFSelect_RetDone);
  CAM_ASSERT(writer.Write(file.c_str()) == IFSelect_RetDone);

  STEPControl_Reader reader;
  CAM_ASSERT(reader.ReadFile(file.c_str()) == IFSelect_RetDone);
  CAM_ASSERT(reader.TransferRoots() >= 1);
  const TopoDS_Shape back = reader.OneShape();
  CAM_EXPECT(count(back, TopAbs_SOLID) == 1);
  CAM_EXPECT_NEAR(volume(back), kBlockVolume, 1e-6 * kBlockVolume);
}

CAM_TEST(OcctBuild, IgesRoundTrip) {
  const std::string file = tempPath("occt_build_test.igs").string();
  IGESControl_Controller::Init();
  Interface_Static::SetIVal("write.iges.brep.mode", 1);  // write B-rep solids, not surfaces
  IGESControl_Writer writer("MM", 1);
  CAM_ASSERT(writer.AddShape(blockWithHole()));
  writer.ComputeModel();
  CAM_ASSERT(writer.Write(file.c_str()));

  IGESControl_Reader reader;
  CAM_ASSERT(reader.ReadFile(file.c_str()) == IFSelect_RetDone);
  CAM_ASSERT(reader.TransferRoots() >= 1);
  const TopoDS_Shape back = reader.OneShape();
  CAM_EXPECT(count(back, TopAbs_FACE) == 7);
  CAM_EXPECT_NEAR(volume(back), kBlockVolume, 1e-5 * kBlockVolume);
}
