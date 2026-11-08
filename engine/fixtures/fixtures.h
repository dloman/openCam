// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Shared fixtures: hand-built inputs so packages can be developed and tested without
// waiting for each other (see build-plan/13). Values are deliberately simple and exact.
#pragma once

#include "engine/ports/cldata.h"
#include "engine/types/machine.h"
#include "engine/types/mesh.h"
#include "engine/types/tool.h"
#include "engine/types/toolpath.h"

namespace cam::fixtures {

// --- Tools -----------------------------------------------------------------
Tool flatEndMill10();     // T1: 10 mm 3-flute carbide flat end mill, ER32 holder
Tool spotDrill10();       // T2: 10 mm 90 deg spot drill
Tool drill6_8();          // T3: 6.8 mm 140 deg carbide drill (M8 tap drill)
Tool tapM8x1_25();        // T4: M8 x 1.25 spiral-point tap

// --- Machine ---------------------------------------------------------------
// Generic 3-axis VMC with Haas-like conventions and travel; not a real model's spec.
MachineDefinition genericHaasVmc();

// --- Toolpaths (engine-internal) ----------------------------------------------
// Closed rectangular contour at z = -2 around [0,100] x [0,60] with a 5 mm (radius of
// flatEndMill10) offset, climb direction, as one unlinked pass.
RawPasses rectangleContourPasses();
// The same contour fully linked: rapid in, plunge, cut, retract.
Toolpath rectangleContourToolpath();

// --- CLData streams ------------------------------------------------------------
cldata::Stream clSimpleContour();   // one section: T1, rectangle contour with arc lead-in
cldata::Stream clDrillCycle();      // one section: T3, G83-style peck cycle at 4 holes
cldata::Stream clHelixRamp();       // one section: T1, helical ramp (two turns) then a circle
cldata::Stream clTwoTools();        // spot drill + drill sections back to back

// --- Meshes --------------------------------------------------------------------
Mesh cube(double size);             // axis-aligned cube [0,size]^3, outward triangles

}  // namespace cam::fixtures
