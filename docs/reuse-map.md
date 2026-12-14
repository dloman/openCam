# Reuse map

Which open source code each package should start from. "Verified" licenses were checked against
the project's public pages during planning (2026); "verify" means check the exact terms
(especially "only" vs "or later") before any code enters the repository. GPL-2.0-only code is
incompatible with this project's AGPL-3.0 license.

| Area / package | Candidate | License | How to use | Status |
| --- | --- | --- | --- | --- |
| 2D regions (G1) | Clipper2 | BSL-1.0 | library | verify version |
| 2D regions, exact cases | CGAL (straight skeleton, offsets) | GPL-3.0+ / LGPL-3.0+ per package | library | verify per package |
| Arc fitting (G4) | libarea `CCurve::FitArcs` (Heeks/libarea `Curve.cpp`; FreeCAD's copy dropped it) | BSD-3-Clause | ported (engine/geometry/arcs) | verified |
| B-rep kernel (G2, G3) | OCCT | LGPL-2.1 with exception | library | verified |
| STEP parsing helpers | STEPcode | BSD-3-Clause | library (optional) | verify |
| Heights, containment (P1) | FreeCAD CAM operation base (`Path/Op/Base.py`) | LGPL-2.1+ | ported (concepts and logic) | verified (FreeCAD) |
| Linking, leads, ramps (P2) | FreeCAD CAM dressups (ramp entry, lead in/out, tags) | LGPL-2.1+ | ported | verified (FreeCAD) |
| Face, profile, pocket (P3 to P5) | FreeCAD CAM ops over libarea (`Area`, pocketing) | LGPL-2.1+ / BSD-style | libarea vendored; op logic ported | verify libarea |
| Drilling, tapping, thread mill (P6) | FreeCAD CAM drilling / tapping / thread milling ops | LGPL-2.1+ | ported | verified (FreeCAD) |
| Adaptive clearing (M2) | FreeCAD libadaptive (`libarea/Adaptive.cpp`) | LGPL-2.1+ | vendored | verified |
| 3D finishing (M4) | OpenCAMLib | LGPL-2.1 | library | verified |
| 3D strategy ideas | Fabex (formerly BlenderCAM) | GPL (verify version) | ported ideas / code | verify |
| Medial axis, V-carve | OpenVoronoi | LGPL-2.1 | library | verified |
| V-carve logic | F-Engrave; FreeCAD Vcarve op | GPL (verify); LGPL-2.1+ | ported | verify F-Engrave |
| CLData codec (O1) | a JSON library (e.g. nlohmann/json, simdjson) | MIT / Apache-2.0 | library behind codec | verify |
| Post runtime (O2) | Wasmtime + CPython WASI build (python.wasm), decision 0004 | Apache-2.0 WITH LLVM-exception / PSF-2.0 | library | verify; add licenses to approved list |
| Posts (O3) | FreeCAD post processors (Fanuc, LinuxCNC, GRBL, others) | LGPL-2.1+ | ported | verified (FreeCAD) |
| G-code interpreter (V1) | LinuxCNC rs274ngc | GPL-2.0 (verify "or later") | ported only if compatible; else reference only | verify |
| G-code parsing helpers | pygcode | GPL (verify version) | ported | verify |
| Stock simulation (V2) | CAMotics | GPL-2.0 (verify "or later") | ported only if compatible | verify |
| Spatial indexes, distance queries | nanoflann; Embree | BSD-2-Clause; Apache-2.0 | library | verify |
| Mesh booleans | Manifold | Apache-2.0 | library | verify |
| Mesh I/O | lib3mf; own STL | BSD-2-Clause | library | verify |
| Tool library import (A2) | FreeCAD ToolBit format | LGPL-2.1+ | ported (importer) | verified (FreeCAD) |
| Viewer rendering (A3) | bgfx; wgpu-native; Diligent Engine | BSD-2; MIT/Apache-2.0; Apache-2.0 | library behind Renderer port | verify |
| Mesh optimization for display | meshoptimizer | MIT | library | verify |
| Turning (M5) | LibLathe | verify | ported | verify |
| UI shell | Flutter | BSD-3-Clause | application framework | verify |

## Rules

- Register every item in `tools/deps_registry/registry.yaml` before its code enters the tree.
- Ported code keeps the original notices and records `derived_from` (project, path, commit).
- Reused code still goes behind our ports; its tests become part of our conformance or unit tests
  where possible.
- Fixes to reused code are offered upstream.
