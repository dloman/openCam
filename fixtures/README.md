# Fixture data files

Shared inputs for parallel packages (build-plan/13). C++ fixtures live in `engine/fixtures`;
these are the file-based equivalents for packages that read files.

| Path | Use |
| --- | --- |
| `gcode/haas_simple_contour.nc` | Expected style of Haas/Fanuc output for `clSimpleContour()`; input for the G-code interpreter (V1). Hand-written, **not yet verified on a machine**. |
| `gcode/haas_peck_drill.nc` | G83 peck cycle matching `clDrillCycle()`; interpreter input. |
| `meshes/cube_10mm.stl` | ASCII STL cube for viewer and mesh I/O tests. |
| `tools/basic_tools.json` | The four fixture tools in our own tool JSON schema (A2 defines the schema; this is a draft). |

Golden post outputs are produced by package O3 and reviewed before they replace these drafts.
