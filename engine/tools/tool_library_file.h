// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Tool library file format ("cam.tools/1", JSON) and a ToolLibrary backed by it.
//
//   {
//     "schema": "cam.tools/1",
//     "units": "mm",
//     "holders": [{"id": "h-er32", "name": "ER32 collet chuck",
//                  "profile": [[8, 0], [20, 0], [25, 30], [31.75, 60]]}],
//     "tools": [{
//       "id": "t-flat-10", "number": 1, "length_offset": 1, "diameter_offset": 1,
//       "description": "10mm 3FL carbide flat end mill",
//       "cutter": {"shape": "flat", "diameter": 10, "corner_radius": 0, "tip_diameter": 0,
//                  "tip_angle_deg": 0, "flute_length": 22, "shoulder_length": 30,
//                  "shank_diameter": 10, "overall_length": 75, "flutes": 3, "pitch": 0},
//       "holder": "h-er32",            // id from "holders", or an inline {"name", "profile"}
//       "stick_out": 35, "gauge_length": 95,
//       "cutting": [{"material": "ISO-N aluminum", "vc": 300, "fz": 0.05, "fn": 0,
//                    "ae_max": 0.5, "ap_max": 1.0, "coolant": "flood"}]
//     }]
//   }
//
// Rules
//   - Lengths in mm ("units" must be "mm"), angles in degrees (converted to radians on load),
//     vc in m/min, fz and fn in mm. ae_max and ap_max are ratios of the cutting diameter.
//   - Cutting data stores Vc and fz/fn, never rpm or feed: those are derived (feeds.h).
//   - Holder profile points are [radius, distance below gauge line], gauge line toward tip.
//   - Defaults: length_offset and diameter_offset = number; gauge_length = stick_out plus
//     the holder's length (deepest profile point), or stick_out with no holder.
//   - Unknown keys are an error (catches typos). "cam.tools/0-draft" files
//     (fixtures/tools/basic_tools.json) load with the same rules.
//   - Tool ids must be unique and non-empty. list() is sorted by id.
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "engine/ports/tool_library.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"

namespace cam::tools {

inline constexpr const char* kToolLibrarySchema = "cam.tools/1";

// Parses library text. Errors are kParse (malformed or unknown field), kUnsupported (schema
// or units), or kInvalidArgument (values out of range, duplicate ids).
Result<std::vector<Tool>> parseToolLibrary(std::string_view text);

// Writes tools in the cam.tools/1 format, sorted by id, holders inline. Deterministic: the
// same tools always give the same bytes. Numbers are written in shortest round-trip form, so
// parseToolLibrary(writeToolLibrary(t)) gives t back exactly, except tip angles, which pass
// through degrees and come back within 1e-12 rad.
std::string writeToolLibrary(std::vector<Tool> tools);

// Checks the invariants the file format enforces (unique non-empty ids, positive diameter,
// non-negative lengths and cutting data).
Status validateTools(const std::vector<Tool>& tools);

class FileToolLibrary final : public ToolLibrary {
 public:
  static Result<FileToolLibrary> load(const std::string& path);
  static Result<FileToolLibrary> fromTools(std::vector<Tool> tools);

  Result<Tool> get(const ToolId& id) const override;
  std::vector<Tool> list() const override;

 private:
  explicit FileToolLibrary(std::vector<Tool> sorted) : tools_(std::move(sorted)) {}
  std::vector<Tool> tools_;  // sorted by id
};

// Shape names used by the file format ("flat", "ball", "spot_drill", ...).
const char* shapeName(CutterShape shape);
const char* coolantName(Coolant coolant);

}  // namespace cam::tools
