<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# Benchmark parts (package B1)

Parts for developing and comparing toolpaths, posted programs, and simulation. `catalog.json`
lists every part with its file, source, license, size (mm), and, where known, the operations
it needs and the release it targets. Everything is STEP, the format the GeometryKernel port
loads. `bazel test //engine/adapters/occt:benchmark_parts_test` loads every part and checks it.

> **None of these parts has been programmed or cut with this engine yet.** They are inputs, not
> proof that any program is safe. The release exit gate (build-plan/08) is cutting benchmark
> parts on our own machines; task H1 still picks the founder's own parts to add here.

## Modelled machine-tool test pieces

Built with OCCT by `//engine/adapters/occt:make_benchmark_parts` (rerun it after changing a
dimension; the output is byte-identical for the same OCCT version). They are **modelled after**
the standards' published dimensions; they are not certified copies and must not be used for
machine acceptance testing. Use your own copy of the standard for that.

### ISO 10791-7:2020 M1 (positioning and contouring test piece): `iso10791_7/m1_{80,160,320}.step`

Taken from the standard's M1 figures:

| | M1_80 | M1_160 | M1_320 |
| --- | --- | --- | --- |
| Base square | 80 | 160 | 320 |
| Circle (top level) | ⌀54 | ⌀108 | ⌀218 |
| Square turned 30° (middle level) | 55 | 110 | 220 |
| Lowest level | base square with two faces turned 3° | same | same |
| Centre bore, through | ⌀13 | ⌀26 | ⌀43 |
| 4 holes at centre ±offset | ±26, ⌀13 with ⌀14 counterbore | ±52, ⌀26 / ⌀28 | ±100, ⌀43 / ⌀45 |
| Profile level height | 6 | 6 | 6 |

Our choices, where the figures leave things open or for a part that can be machined from the
top:

- **Base thickness** 25 / 40 / 60 mm. The standard leaves it to the fixing method; fixing
  features (screw holes, the bottom recess) are left out.
- **Hole depths:** counterbore and bore each 6 mm (10 mm for M1_320), starting at the top of
  the lowest profile level.
- **The 3° faces** turn about the corners (0, s) and (s, 0) and meet at (p, p) with
  p = s·tan3°/(1 + tan3°).
- **Trimmed corner:** one corner of the turned square would overhang the inclined −Y face by
  0.19 / 0.38 / 0.76 mm; it is trimmed to that face.
- **Frame:** base corner at the origin, edges along +X and +Y, bottom at Z = 0.

### NAS 979 cone frustum: `nas979/cone_frustum.step`

Base ⌀254 mm (10 in), height 50.8 mm (2 in), half-apex angle 15°, axis on Z, base at Z = 0.
Dimensions from the NAS 979 diagram reproduced in R. Wolny, "Evaluation of Accuracy of Five-Axis
CNC Milling Machine on the Basis of Test Piece Machining", 29th DAAAM Symposium, 2018
(doi:10.2507/29th.daaam.proceedings.023), Fig. 1; the original 1969 standard is inactive. NAS 979 machines it on a base inclined by 10° with 5-axis flank
milling; that is the setup, not the part, and is left out. ISO 10791-7 M3 is its successor but
its dimensions are not public, so M3 is not modelled.

## NIST MBE PMI test models: `third_party/nist_pmi_models/`

The 11 Combined (CTC-01 to 05) and Fully-Toleranced (FTC-06 to 11) test case parts from NIST's
[MBE PMI Validation and Conformance Testing project](https://www.nist.gov/el/systems-integration-division-73400/mbe-pmi-validation-and-conformance-testing-project),
as geometry-only STEP AP203, with NIST's PDF drawings (tolerances and dimensions). NIST says the
test cases, CAD models, and STEP files "can be used without any restrictions" (US government
work, public domain). Downloaded from
`https://www.nist.gov/system/files/documents/noindex/2024/06/19/NIST-PMI-STEP-Files.zip`,
sha256 `8fa78429e6d8d9b0d7681d223b6aa9ec98c3772185c55b1a0e3679b21c181911`; files renamed
`nist_<case>.stp` (the revision letter is dropped).

Things to know:

- **Units vary:** the files are in mm, inch, and cm. The test checks each part's size after
  import, so unit handling is covered.
- **Size:** several are larger than a small VMC's travel (CTC-01 is 1170 × 650 mm).
- **They were designed to test GD&T annotations, not machining.** NIST notes the files have some
  STEP syntax errors; OCCT reports a healing change on import for six of the eleven files. Setups and machinability have not been
  assessed yet (`catalog.json` says so per part).
- NIST's 2018 box assembly (parts remodelled to be easier to manufacture) is only published in
  NX and SolidWorks formats, so it is not included.

## File formats

- **Part geometry:** STEP (AP203, AP214, or AP242), exact B-rep, in mm or with declared units.
- **Metadata:** `catalog.json` (schema `cam-benchmarks/1`).
- **Later additions:** reference programs from other CAM systems as `.nc` text next to the part,
  stock and fixture notes in `catalog.json`, measured results from cut parts.

## Adding a part

Only parts whose license allows committing them (see `approved_licenses` in
`tools/deps_registry/registry.yaml`) and that are registered there. Add the file, a
`catalog.json` entry, and a check in `benchmark_parts_test.cc`.
