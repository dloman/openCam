// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V6 (internal to engine/sim/interp): cutter radius compensation (G41/G42/G40) in the XY
// plane, computed the way a Fanuc-style control (Haas in FANUC mode) does it.
//
// Contract:
// - Input: programmed motions (the path as written), one block at a time, in program order.
//   Output: tool-centre motions, appended to `out`, delayed by one in-plane block of look-ahead
//   (the end point of block k depends on block k+1, as on the control).
// - Start-up (the G41/G42 block) and cancel (the G40 block) must be G0/G1 lines with XY motion.
//   Start-up and cancel geometry follow `CompStartup`: Type A puts the tool perpendicular to the
//   next (start-up) or previous (cancel) contour element; Type B also offsets the start-up /
//   cancel line and joins the two at the corner.
// - Corners between contour elements: inside corners go to the intersection of the two offset
//   elements; outside corners turning by up to 90 degrees go to the intersection; sharper outside
//   corners use the two points extended by the comp radius along each element's tangent, joined
//   by a straight line (Fanuc compensation C). Connecting moves belong to the earlier block.
// - Errors (the control's alarms, plus "cannot verify" cases), each with program and line: inside
//   arc radius not larger than the comp radius, offset path reversing on a block (interference /
//   gouge), no intersection at an inside corner, direction reversal of 180 degrees, compensated arc
//   collapsing to nothing, more consecutive blocks without XY motion (Z-only moves and blocks
//   that move nothing, such as M08 or G04) than the look-ahead allows.
// - Z is carried through unchanged; Z-only moves inside compensation are held and emitted at the
//   corner point once the next XY element is known.
//
// Written new for openCam. LinuxCNC rs274ngc (interp_convert.cc, "License: GPL Version 2" with no
// "or later" grant) was consulted as a reference for the problem only; no code was copied.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/types/result.h"

namespace cam::sim::detail {

// "line 12: msg" for the main program, "O1000 line 3: msg" for a subprogram.
Error locatedError(const std::string& program, int line, const std::string& msg);

struct CompSettings {
  double radius = 0.0;          // mm, >= 0
  int side = 1;                 // +1 = G41 (tool left of path), -1 = G42 (right)
  CompStartup style = CompStartup::kTypeA;
  int maxNonPlaneBlocks = 1;    // blocks without XY motion allowed between two XY elements
};

class CutterComp {
 public:
  bool active() const { return active_; }

  // The start-up block's programmed motion (G0/G1 with XY motion). Nothing is emitted yet.
  Status start(const CompSettings& settings, const Motion& startup);
  // Any programmed motion while compensation is active (lines, arcs, Z-only lines).
  Status add(const Motion& programmed, std::vector<Motion>& out);
  // A block executed while compensation is active that produced no motion at all (M code, G04,
  // S/F only). It counts against maxNonPlaneBlocks like a Z-only move.
  Status blockWithoutMotion(const std::string& program, int line);
  // The G40 block's programmed motion (G0/G1 with XY motion): flushes everything and ends comp.
  Status cancel(const Motion& programmed, std::vector<Motion>& out);
  // True when the last error of start/add/cancel was the control's interference alarm (offset
  // path running backwards on a block, offset elements not meeting at an inside corner, or an
  // inside arc whose radius is not larger than the comp radius: a gouge).
  bool lastErrorWasInterference() const { return interference_; }

 private:
  struct Element {
    Motion m;          // programmed
    bool startup = false;
  };

  Status resolve(const Element& next, bool cancelling, std::vector<Motion>& out);
  Status emitElement(const Element& e, Vec2 endXY, std::vector<Motion>& out);
  void emitLine(const Motion& meta, Vec2 toXY, double z, std::vector<Motion>& out);
  void flushHeld(std::vector<Motion>& out);
  Status countNonPlaneBlock(const std::string& program, int line);

  bool active_ = false;
  CompSettings s_;
  std::optional<Element> pending_;   // last XY element, end point not yet resolved
  Vec3 tool_{};                      // current tool-centre position (end of what was emitted)
  std::vector<Motion> held_;         // Z-only moves after pending_
  int nonPlaneBlocks_ = 0;           // blocks without XY motion since pending_ (held_ and motionless)
  bool interference_ = false;        // see lastErrorWasInterference()
};

}  // namespace cam::sim::detail
