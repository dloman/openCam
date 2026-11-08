// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fixtures/fixtures.h"

#include "engine/types/units.h"

namespace cam::fixtures {
namespace {
Holder er32() {
  return Holder{"ER32 collet chuck", {{8.0, 0.0}, {20.0, 0.0}, {25.0, 30.0}, {31.75, 60.0}}};
}
Tool makeTool(const char* id, const char* desc, int number, Cutter c, double stickOut,
              CuttingData cd) {
  Tool t;
  t.id = ToolId{id};
  t.description = desc;
  t.number = number;
  t.lengthOffset = number;
  t.diameterOffset = number;
  t.assembly.cutter = c;
  t.assembly.holder = er32();
  t.assembly.stickOut = stickOut;
  t.assembly.gaugeLength = stickOut + 60.0;
  t.cuttingData.push_back(cd);
  return t;
}
}  // namespace

Tool flatEndMill10() {
  Cutter c;
  c.shape = CutterShape::kFlat;
  c.diameter = 10.0;
  c.fluteLength = 22.0;
  c.shoulderLength = 30.0;
  c.shankDiameter = 10.0;
  c.overallLength = 75.0;
  c.flutes = 3;
  CuttingData cd{"ISO-N aluminum", 300.0, 0.05, 0.0, 0.5, 1.0, Coolant::kFlood};
  return makeTool("t-flat-10", "10mm 3FL carbide flat end mill", 1, c, 35.0, cd);
}

Tool spotDrill10() {
  Cutter c;
  c.shape = CutterShape::kSpotDrill;
  c.diameter = 10.0;
  c.tipAngle = degToRad(90.0);
  c.fluteLength = 15.0;
  c.shankDiameter = 10.0;
  c.overallLength = 70.0;
  c.flutes = 2;
  CuttingData cd{"ISO-N aluminum", 150.0, 0.0, 0.08, 0.0, 0.0, Coolant::kFlood};
  return makeTool("t-spot-10", "10mm 90deg spot drill", 2, c, 30.0, cd);
}

Tool drill6_8() {
  Cutter c;
  c.shape = CutterShape::kDrill;
  c.diameter = 6.8;
  c.tipAngle = degToRad(140.0);
  c.fluteLength = 40.0;
  c.shankDiameter = 8.0;
  c.overallLength = 90.0;
  c.flutes = 2;
  CuttingData cd{"ISO-N aluminum", 120.0, 0.0, 0.12, 0.0, 0.0, Coolant::kFlood};
  return makeTool("t-drill-6.8", "6.8mm carbide drill 140deg", 3, c, 50.0, cd);
}

Tool tapM8x1_25() {
  Cutter c;
  c.shape = CutterShape::kTap;
  c.diameter = 8.0;
  c.threadPitch = 1.25;
  c.fluteLength = 20.0;
  c.shankDiameter = 8.0;
  c.overallLength = 90.0;
  c.flutes = 3;
  CuttingData cd{"ISO-N aluminum", 15.0, 0.0, 1.25, 0.0, 0.0, Coolant::kFlood};
  return makeTool("t-tap-m8", "M8x1.25 spiral point tap", 4, c, 45.0, cd);
}

MachineDefinition genericHaasVmc() {
  MachineDefinition m;
  m.name = "Generic 3-axis VMC (Haas-like conventions)";
  m.controller = ControllerFamily::kHaas;
  m.x = {-762.0, 0.0, 16500.0, 25400.0};
  m.y = {-406.0, 0.0, 16500.0, 25400.0};
  m.z = {-508.0, 0.0, 16500.0, 25400.0};
  m.maxSpindleRpm = 12000.0;  // high-speed spindle option; fixtures run up to ~9.5k rpm
  m.toolCapacity = 20;
  m.capabilities.cycles = {"G73", "G81", "G82", "G83", "G84", "G85"};
  m.capabilities.cutterCompensation = true;
  m.capabilities.arcsIJKIncremental = true;
  m.capabilities.maxArcSweepRad = kPi;  // conservative: split arcs over 180 deg
  return m;
}

RawPasses rectangleContourPasses() {
  // Tool center path: part [0,100]x[0,60], offset outward by R=5 with round corners.
  const double z = -2.0, r = 5.0, f = 1200.0;
  CutPass p;
  p.start = {0.0, -r, z};
  p.closed = true;
  // Climb milling an outside contour with M3 spindle: clockwise around the part.
  p.moves.push_back(ArcMove{{-r, 0.0, z}, {0.0, 0.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  p.moves.push_back(LinearMove{{-r, 60.0, z}, f, MoveType::kCutting});
  p.moves.push_back(ArcMove{{0.0, 60.0 + r, z}, {0.0, 60.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  p.moves.push_back(LinearMove{{100.0, 60.0 + r, z}, f, MoveType::kCutting});
  p.moves.push_back(ArcMove{{100.0 + r, 60.0, z}, {100.0, 60.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  p.moves.push_back(LinearMove{{100.0 + r, 0.0, z}, f, MoveType::kCutting});
  p.moves.push_back(ArcMove{{100.0, -r, z}, {100.0, 0.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  p.moves.push_back(LinearMove{{0.0, -r, z}, f, MoveType::kCutting});
  return RawPasses{{p}};
}

Toolpath rectangleContourToolpath() {
  const RawPasses raw = rectangleContourPasses();
  const CutPass& p = raw.passes.front();
  Toolpath tp;
  tp.start = {p.start.x, p.start.y, 25.0};
  tp.moves.push_back(LinearMove{{p.start.x, p.start.y, 5.0}, 0.0, MoveType::kRapid});
  tp.moves.push_back(LinearMove{p.start, 300.0, MoveType::kPlunge});
  for (const auto& m : p.moves) tp.moves.push_back(m);
  tp.moves.push_back(LinearMove{{p.start.x, p.start.y, 25.0}, 0.0, MoveType::kRapid});
  return tp;
}

using namespace cldata;

cldata::Stream clSimpleContour() {
  const Tool t = flatEndMill10();
  const double z = -2.0, f = 1200.0;
  Stream s;
  s.push_back(ProgramStart{"1001", "FIXTURE SIMPLE CONTOUR", true});
  s.push_back(SectionStart{"op-contour", "Contour", "G54", Plane::kXY});
  s.push_back(ToolChange{t.number, t.lengthOffset, t.diameterOffset, t.description, t.assembly.cutter});
  s.push_back(Spindle{9549.0, true});
  s.push_back(CoolantRecord{Coolant::kFlood});
  s.push_back(Rapid{{-15.0, -5.0, 25.0}});
  s.push_back(Rapid{{-15.0, -5.0, 5.0}});
  s.push_back(Linear{{-15.0, -5.0, z}, 300.0, MoveType::kPlunge});
  // Line then tangent arc lead-in onto the left side (x = -5, heading +Y), then clockwise
  // (climb, M3) around the part. Lead-in arc: center (-10, 0), radius 5, CCW.
  s.push_back(Linear{{-10.0, -5.0, z}, f, MoveType::kLeadIn});
  s.push_back(Circular{{-5.0, 0.0, z}, {-10.0, 0.0, z}, Plane::kXY, true, 0, f, MoveType::kLeadIn});
  s.push_back(Linear{{-5.0, 60.0, z}, f, MoveType::kCutting});
  s.push_back(Circular{{0.0, 65.0, z}, {0.0, 60.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  s.push_back(Linear{{100.0, 65.0, z}, f, MoveType::kCutting});
  s.push_back(Circular{{105.0, 60.0, z}, {100.0, 60.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  s.push_back(Linear{{105.0, 0.0, z}, f, MoveType::kCutting});
  s.push_back(Circular{{100.0, -5.0, z}, {100.0, 0.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  s.push_back(Linear{{0.0, -5.0, z}, f, MoveType::kCutting});
  s.push_back(Circular{{-5.0, 0.0, z}, {0.0, 0.0, z}, Plane::kXY, false, 0, f, MoveType::kCutting});
  // Tangent arc lead-out (mirror of the lead-in): center (-10, 0), CCW to (-10, 5).
  s.push_back(Circular{{-10.0, 5.0, z}, {-10.0, 0.0, z}, Plane::kXY, true, 0, f, MoveType::kLeadOut});
  s.push_back(Rapid{{-10.0, 5.0, 25.0}});
  s.push_back(CoolantRecord{Coolant::kOff});
  s.push_back(SectionEnd{});
  s.push_back(ProgramEnd{});
  return s;
}

cldata::Stream clDrillCycle() {
  const Tool t = drill6_8();
  Stream s;
  s.push_back(ProgramStart{"1002", "FIXTURE PECK DRILL", true});
  s.push_back(SectionStart{"op-drill", "Peck drill", "G54", Plane::kXY});
  s.push_back(ToolChange{t.number, t.lengthOffset, t.diameterOffset, t.description, t.assembly.cutter});
  s.push_back(Spindle{5617.0, true});
  s.push_back(CoolantRecord{Coolant::kFlood});
  s.push_back(Rapid{{15.0, 15.0, 25.0}});
  Cycle c;
  c.type = CycleType::kPeckFull;
  c.clearanceZ = 25.0;
  c.retractZ = 2.0;
  c.bottomZ = -18.0;
  c.peck = 3.0;
  c.feed = 674.0;
  c.returnToClearance = false;
  c.points = {{15.0, 15.0}, {85.0, 15.0}, {85.0, 45.0}, {15.0, 45.0}};
  s.push_back(c);
  s.push_back(CoolantRecord{Coolant::kOff});
  s.push_back(SectionEnd{});
  s.push_back(ProgramEnd{});
  return s;
}

cldata::Stream clHelixRamp() {
  const Tool t = flatEndMill10();
  Stream s;
  s.push_back(ProgramStart{"1003", "FIXTURE HELIX RAMP", true});
  s.push_back(SectionStart{"op-helix", "Helix bore", "G54", Plane::kXY});
  s.push_back(ToolChange{t.number, t.lengthOffset, t.diameterOffset, t.description, t.assembly.cutter});
  s.push_back(Spindle{9549.0, true});
  s.push_back(Rapid{{54.0, 30.0, 25.0}});
  s.push_back(Rapid{{54.0, 30.0, 1.0}});
  // Two full helical turns from z=1 to z=-5 around (50,30), radius 4, CCW, then a flat circle.
  s.push_back(Circular{{54.0, 30.0, -5.0}, {50.0, 30.0, 0.0}, Plane::kXY, true, 1, 800.0, MoveType::kRamp});
  s.push_back(Circular{{54.0, 30.0, -5.0}, {50.0, 30.0, 0.0}, Plane::kXY, true, 0, 1200.0, MoveType::kCutting});
  s.push_back(Linear{{50.0, 30.0, -5.0}, 1200.0, MoveType::kLeadOut});
  s.push_back(Rapid{{50.0, 30.0, 25.0}});
  s.push_back(SectionEnd{});
  s.push_back(ProgramEnd{});
  return s;
}

cldata::Stream clTwoTools() {
  const Tool spot = spotDrill10();
  const Tool drill = drill6_8();
  Stream s;
  s.push_back(ProgramStart{"1004", "FIXTURE TWO TOOLS", true});
  for (const Tool* t : {&spot, &drill}) {
    const bool isSpot = t == &spot;
    s.push_back(SectionStart{isSpot ? "op-spot" : "op-drill", isSpot ? "Spot" : "Drill", "G54", Plane::kXY});
    s.push_back(ToolChange{t->number, t->lengthOffset, t->diameterOffset, t->description, t->assembly.cutter});
    s.push_back(Spindle{isSpot ? 4775.0 : 5617.0, true});
    s.push_back(Rapid{{15.0, 15.0, 25.0}});
    Cycle c;
    c.type = isSpot ? CycleType::kDrillDwell : CycleType::kDrill;
    c.clearanceZ = 25.0;
    c.retractZ = 2.0;
    c.bottomZ = isSpot ? -2.0 : -12.0;
    c.dwell = isSpot ? 0.2 : 0.0;
    c.feed = isSpot ? 382.0 : 674.0;
    c.points = {{15.0, 15.0}, {85.0, 15.0}};
    s.push_back(c);
    s.push_back(SectionEnd{});
  }
  s.push_back(ProgramEnd{});
  return s;
}

Mesh cube(double a) {
  Mesh m;
  m.vertices = {{0, 0, 0}, {a, 0, 0}, {a, a, 0}, {0, a, 0}, {0, 0, a}, {a, 0, a}, {a, a, a}, {0, a, a}};
  m.indices = {0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
               1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7};
  for (std::uint64_t f = 1; f <= 6; ++f) {
    m.faceIds.push_back(FaceId{f});
    m.faceIds.push_back(FaceId{f});
  }
  return m;
}

}  // namespace cam::fixtures
