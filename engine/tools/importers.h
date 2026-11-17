// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// ToolImporter implementations for foreign tool library formats.
//
// Every JSON field the importer did not map onto our Tool is listed in
// ImportedTools::unmappedFields by path ("data[3].geometry.CSP"), in file order, together
// with entries that were skipped or only partly representable ("data[5].type: ..."). Nothing
// is dropped silently. Derived values a format stores (rpm, feed) are reported, not imported:
// our cutting data keeps Vc and fz/fn only.
//
// Imported tools are not yet validated against a library: ids come from the source (Fusion
// guid, FreeCAD file name) and may need renaming before they are merged into one.
#pragma once

#include <string>

#include "engine/ports/tool_library.h"

namespace cam::tools {

// Autodesk Fusion / HSMWorks / Inventor CAM tool library JSON ({"data": [...]}, ".json").
// Units: "millimeters" or "inches" per tool (inches: lengths x25.4, v_c ft/min -> m/min).
class FusionJsonImporter final : public ToolImporter {
 public:
  std::string format() const override { return "fusion-json"; }
  Result<ImportedTools> importFile(const std::string& path) const override;
  // Same, from text already in memory. `source` names the input in messages.
  Result<ImportedTools> importText(const std::string& text, const std::string& source) const;
};

// FreeCAD CAM ToolBit: a single bit (".fctb") or a library (".fctl") whose entries point at
// bit files (resolved next to the library, then in ../Bit/ as FreeCAD lays them out).
// Parameter values are quantity strings ("6.000 mm", "118.00 °", "0.25 in") or numbers.
class FreeCadToolBitImporter final : public ToolImporter {
 public:
  std::string format() const override { return "freecad-toolbit"; }
  Result<ImportedTools> importFile(const std::string& path) const override;
};

}  // namespace cam::tools
