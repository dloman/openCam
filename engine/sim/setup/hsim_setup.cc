// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Readers for the hsim machine and job files (docs/formats/hsim-setup.md), shape tessellation.
#include "engine/sim/setup/hsim_setup.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <optional>
#include <set>
#include <utility>

#include "engine/sim/setup/json_text.h"
#include "engine/tools/json_doc.h"
#include "engine/tools/tool_library_file.h"
#include "engine/types/units.h"

namespace cam::sim::setup {
namespace {

using tools::json::Node;

constexpr double kUnitTol = 1e-9;
constexpr double kMaxLength = 100000.0;  // mm: sanity bound on every coordinate and length
constexpr double kMaxRate = 1.0e6;       // mm/min and deg/min
constexpr double kMaxOffsetValue = 2000.0;

std::string at(const std::string& path, std::string_view key) {
  return path.empty() ? std::string(key) : path + "." + std::string(key);
}
std::string at(const std::string& path, std::size_t i) { return path + "[" + std::to_string(i) + "]"; }

// Field reader: turns the first problem into an Error "<file>: <path>: <what>".
class Reader {
 public:
  explicit Reader(std::string file) : file_(std::move(file)) {}

  bool ok() const { return !error_.has_value(); }
  Error error() const { return *error_; }

  void fail(ErrorCode code, const std::string& path, const std::string& what) {
    if (!error_) error_ = makeError(code, file_ + ": " + (path.empty() ? "" : path + ": ") + what);
  }

  const Node* member(const Node& obj, const std::string& path, std::string_view key, bool required) {
    const Node* n = obj.find(key);
    if (!n && required) fail(ErrorCode::kParse, at(path, key), "missing (required)");
    return n;
  }

  const Node* object(const Node& obj, const std::string& path, std::string_view key, bool required = true) {
    const Node* n = member(obj, path, key, required);
    if (n && !n->isObject()) {
      fail(ErrorCode::kParse, at(path, key), "expected an object");
      return nullptr;
    }
    return n;
  }

  const std::vector<Node>* array(const Node& obj, const std::string& path, std::string_view key,
                                 bool required = true) {
    const Node* n = member(obj, path, key, required);
    if (!n) return nullptr;
    if (!n->isArray()) {
      fail(ErrorCode::kParse, at(path, key), "expected an array");
      return nullptr;
    }
    return &n->elements();
  }

  std::string string(const Node& obj, const std::string& path, std::string_view key, bool required = true,
                     bool nonEmpty = false) {
    const Node* n = member(obj, path, key, required);
    if (!n) return {};
    if (!n->isString()) {
      fail(ErrorCode::kParse, at(path, key), "expected a string");
      return {};
    }
    if (nonEmpty && n->string().empty()) fail(ErrorCode::kInvalidArgument, at(path, key), "must not be empty");
    return n->string();
  }

  bool boolean(const Node& obj, const std::string& path, std::string_view key) {
    const Node* n = member(obj, path, key, true);
    if (!n) return false;
    if (!n->isBool()) {
      fail(ErrorCode::kParse, at(path, key), "expected true or false");
      return false;
    }
    return n->boolean();
  }

  // Finite number within [lo, hi].
  double number(const Node& obj, const std::string& path, std::string_view key, double lo, double hi) {
    const Node* n = member(obj, path, key, true);
    if (!n) return 0.0;
    return numberValue(*n, at(path, key), lo, hi);
  }

  // Lengths: the value is multiplied by lengthScale() (25.4 in an inch job file) before the
  // range check, so bounds are always in mm.
  double numberValue(const Node& n, const std::string& path, double lo, double hi) {
    if (!n.isNumber()) {
      fail(ErrorCode::kParse, path, "expected a number");
      return 0.0;
    }
    const double v = n.number() * scale_;
    if (!std::isfinite(v) || v < lo || v > hi) {
      fail(ErrorCode::kInvalidArgument, path,
           "out of range: " + detail::number(std::isfinite(v) ? v : 0.0) + " not in [" + detail::number(lo) + ", " +
               detail::number(hi) + "]" + (scale_ != 1.0 ? " (mm, after converting from inch)" : ""));
      return 0.0;
    }
    return v;
  }

  // Every number read through number(), positive(), vec3() is a length and is multiplied by this
  // factor. Unit vectors (unitVec3) and integers are not scaled; angles are read only from
  // machine files, which are always mm (scale 1).
  void setLengthScale(double scale) { scale_ = scale; }
  int version() const { return version_; }
  double lengthScale() const { return scale_; }

  // Number that must be > 0 and <= hi.
  double positive(const Node& obj, const std::string& path, std::string_view key, double hi) {
    const double v = number(obj, path, key, 0.0, hi);
    if (ok() && !(v > 0.0)) fail(ErrorCode::kInvalidArgument, at(path, key), "must be > 0");
    return v;
  }

  int integer(const Node& obj, const std::string& path, std::string_view key, int lo, int hi) {
    const Node* n = member(obj, path, key, true);
    if (!n) return 0;
    if (!n->isNumber() || n->number() != std::floor(n->number()) || !std::isfinite(n->number())) {
      fail(ErrorCode::kParse, at(path, key), "expected an integer");
      return 0;
    }
    const double d = n->number();
    if (d < lo || d > hi) {
      fail(ErrorCode::kInvalidArgument, at(path, key),
           "out of range: " + detail::number(d) + " not in [" + std::to_string(lo) + ", " + std::to_string(hi) + "]");
      return 0;
    }
    return static_cast<int>(d);
  }

  Vec3 vec3(const Node& obj, const std::string& path, std::string_view key, double bound = kMaxLength) {
    const Node* n = member(obj, path, key, true);
    if (!n) return {};
    return vec3Value(*n, at(path, key), bound);
  }

  Vec3 vec3Value(const Node& n, const std::string& path, double bound = kMaxLength) {
    if (!n.isArray() || n.elements().size() != 3) {
      fail(ErrorCode::kParse, path, "expected [x, y, z]");
      return {};
    }
    const auto& e = n.elements();
    Vec3 v;
    v.x = numberValue(e[0], path + "[0]", -bound, bound);
    v.y = numberValue(e[1], path + "[1]", -bound, bound);
    v.z = numberValue(e[2], path + "[2]", -bound, bound);
    return v;
  }

  Vec3 unitVec3(const Node& obj, const std::string& path, std::string_view key) {
    // A direction has no unit: never scaled.
    const double saved = scale_;
    scale_ = 1.0;
    const Vec3 v = vec3(obj, path, key, 1.0 + kUnitTol);
    scale_ = saved;
    if (ok() && std::abs(norm(v) - 1.0) > kUnitTol) fail(ErrorCode::kInvalidArgument, at(path, key), "must be a unit vector");
    return v;
  }

  // One of `names` (index returned), else an error listing them.
  template <std::size_t N>
  int choice(const Node& obj, const std::string& path, std::string_view key, const char* const (&names)[N]) {
    const std::string s = string(obj, path, key);
    if (!ok()) return 0;
    for (std::size_t i = 0; i < N; ++i)
      if (s == names[i]) return static_cast<int>(i);
    std::string list;
    for (std::size_t i = 0; i < N; ++i) list += (i ? ", " : "") + std::string(names[i]);
    fail(ErrorCode::kInvalidArgument, at(path, key), "unknown value \"" + s + "\"; expected one of " + list);
    return 0;
  }

  // Unknown keys are typos or unsupported fields: reject them (fail closed).
  void noUnknownKeys(const Node& obj, const std::string& path) {
    std::vector<std::string> unknown;
    obj.unread(path, unknown);
    if (!unknown.empty()) fail(ErrorCode::kParse, unknown.front(), "unknown field");
  }

  // Checks the schema and units header of a file: `schema` (version 4) or `schemaV3`, the version
  // read going to version(). Returns the length scale: 1 for "mm", 25.4 for "inch" (only when
  // `allowInch`).
  double header(const Node& root, const char* schema, const char* schemaV3, bool allowInch) {
    const std::string s = string(root, "", "schema");
    if (ok() && s == schemaV3) version_ = 3;
    else if (ok() && s != schema)
      fail(ErrorCode::kUnsupported, "schema",
           "expected \"" + std::string(schema) + "\" or \"" + std::string(schemaV3) + "\", got \"" + s + "\"");
    const std::string u = string(root, "", "units");
    if (!ok()) return 1.0;
    if (u == "mm") return 1.0;
    if (allowInch && u == "inch") return kMmPerInch;
    fail(ErrorCode::kUnsupported, "units",
         std::string(allowInch ? "must be \"mm\" or \"inch\"" : "must be \"mm\"") + ", got \"" + u + "\"");
    return 1.0;
  }

 private:
  std::string file_;
  std::optional<Error> error_;
  double scale_ = 1.0;
  int version_ = 4;
};

// --- shapes ---------------------------------------------------------------------------------

Box3 readBox(Reader& r, const Node& obj, const std::string& path) {
  const Vec3 lo = r.vec3(obj, path, "min");
  const Vec3 hi = r.vec3(obj, path, "max");
  if (r.ok() && !(lo.x < hi.x && lo.y < hi.y && lo.z < hi.z))
    r.fail(ErrorCode::kInvalidArgument, at(path, "max"), "must exceed min on every axis");
  return Box3{lo, hi};
}

// Box or cylinder (and STL when `allowStl`), keys inline in `obj`.
Shape readShape(Reader& r, const Node& obj, const std::string& path, bool allowStl) {
  static const char* const kKinds[] = {"box", "cylinder", "stl"};
  Shape s;
  s.kind = static_cast<ShapeKind>(r.choice(obj, path, "shape", kKinds));
  if (!r.ok()) return s;
  switch (s.kind) {
    case ShapeKind::kBox:
      s.box = readBox(r, obj, path);
      break;
    case ShapeKind::kCylinder:
      s.baseCenter = r.vec3(obj, path, "base_center");
      s.axis = r.unitVec3(obj, path, "axis");
      s.radius = r.positive(obj, path, "radius", kMaxLength);
      s.length = r.positive(obj, path, "length", kMaxLength);
      break;
    case ShapeKind::kStl: {
      if (!allowStl) {
        r.fail(ErrorCode::kUnsupported, at(path, "shape"), "\"stl\" is not supported here; use box or cylinder");
        break;
      }
      s.stlPath = r.string(obj, path, "path", true, true);
      const Node* p = r.object(obj, path, "placement");
      if (!p) break;
      const std::string pp = at(path, "placement");
      s.placement.origin = r.vec3(*p, pp, "origin");
      s.placement.x = r.unitVec3(*p, pp, "x");
      s.placement.y = r.unitVec3(*p, pp, "y");
      s.placement.z = cross(s.placement.x, s.placement.y);
      if (r.ok() && !s.placement.isValid())
        r.fail(ErrorCode::kInvalidArgument, pp, "x and y must be orthogonal unit vectors");
      r.noUnknownKeys(*p, pp);
      break;
    }
  }
  return s;
}

// --- placeholders ----------------------------------------------------------------------------

// Resolves "a.b[2].c" against `root`. Members are found by name, elements by index.
const Node* resolve(const Node& root, const std::string& path) {
  const Node* n = &root;
  std::size_t i = 0;
  while (i < path.size()) {
    if (path[i] == '[') {
      const std::size_t close = path.find(']', i);
      if (close == std::string::npos || close == i + 1 || !n->isArray()) return nullptr;
      std::size_t idx = 0;
      for (std::size_t k = i + 1; k < close; ++k) {
        if (path[k] < '0' || path[k] > '9') return nullptr;
        idx = idx * 10 + static_cast<std::size_t>(path[k] - '0');
        if (idx > 1000000) return nullptr;
      }
      if (idx >= n->elements().size()) return nullptr;
      n = &n->elements()[idx];
      i = close + 1;
      if (i < path.size() && path[i] == '.') {
        ++i;
        if (i == path.size()) return nullptr;
      }
      continue;
    }
    std::size_t end = i;
    while (end < path.size() && path[end] != '.' && path[end] != '[') ++end;
    if (end == i || !n->isObject()) return nullptr;
    n = n->find(std::string_view(path).substr(i, end - i));
    if (!n) return nullptr;
    i = end;
    if (i < path.size() && path[i] == '.') {
      ++i;
      if (i == path.size()) return nullptr;
    }
  }
  return n;
}

// --- machine file ------------------------------------------------------------------------------

// File names of ControllerFamily, in enum order (reader and writer share this table).
constexpr const char* kControllers[] = {"fanuc", "haas", "linuxcnc", "grbl", "siemens", "heidenhain"};
constexpr const char* kJointTypes[] = {"fixed", "linear", "rotary"};
constexpr const char* kKinematicTypes[] = {"unspecified", "three_axis", "four_axis_table",
                                           "table_table", "head_head", "head_table"};
// File names of BoltLineFirstHole, in enum order (machine file "g72_first_hole").
constexpr const char* kG72FirstHole[] = {"unset", "at_start_point", "one_spacing_from_start"};
// File names of ToolChangerType, in enum order (reader and writer share this table).
constexpr const char* kToolChangerTypes[] = {"umbrella"};

Link readLink(Reader& r, const Node& obj, const std::string& path) {
  Link l;
  l.name = r.string(obj, path, "name", true, true);
  l.parent = r.string(obj, path, "parent");
  l.address = r.string(obj, path, "address");
  const Node* jn = r.object(obj, path, "joint");
  if (!jn) return l;
  const std::string jp = at(path, "joint");
  Joint& j = l.joint;
  j.type = static_cast<JointType>(r.choice(*jn, jp, "type", kJointTypes));
  if (!r.ok()) return l;
  if (j.type == JointType::kLinear) {
    j.axis = r.unitVec3(*jn, jp, "axis");
    j.min = r.number(*jn, jp, "min", -kMaxLength, kMaxLength);
    j.max = r.number(*jn, jp, "max", -kMaxLength, kMaxLength);
    if (r.ok() && j.min > j.max) r.fail(ErrorCode::kInvalidArgument, at(jp, "min"), "must not exceed max");
    j.maxFeed = r.number(*jn, jp, "max_feed", 0.0, kMaxRate);
    j.rapidRate = r.number(*jn, jp, "rapid_rate", 0.0, kMaxRate);
  } else if (j.type == JointType::kRotary) {
    j.axis = r.unitVec3(*jn, jp, "axis");
    j.origin = r.vec3(*jn, jp, "origin");
    if (const Node* c = jn->find("continuous")) {
      if (!c->isBool()) r.fail(ErrorCode::kParse, at(jp, "continuous"), "expected true or false");
      else j.continuous = c->boolean();
    }
    if (!j.continuous) {
      j.min = degToRad(r.number(*jn, jp, "min_deg", -36000.0, 36000.0));
      j.max = degToRad(r.number(*jn, jp, "max_deg", -36000.0, 36000.0));
      if (r.ok() && j.min > j.max) r.fail(ErrorCode::kInvalidArgument, at(jp, "min_deg"), "must not exceed max_deg");
    }
    j.maxFeed = degToRad(r.number(*jn, jp, "max_feed_deg_per_min", 0.0, kMaxRate));
    j.rapidRate = degToRad(r.number(*jn, jp, "rapid_rate_deg_per_min", 0.0, kMaxRate));
  }
  r.noUnknownKeys(*jn, jp);
  r.noUnknownKeys(obj, path);
  return l;
}

ControllerProfile readProfile(Reader& r, const Node& obj, const std::string& path) {
  static const char* const kUnits[] = {"mm", "inch"};
  static const char* const kMeasure[] = {"unset", "radius", "diameter"};
  static const char* const kStartup[] = {"unset", "type_a", "type_b"};
  static const char* const kStyle[] = {"unset", "fanuc", "yasnac"};
  static const char* const kDwell[] = {"unset", "milliseconds", "seconds"};
  static const char* const kOnOff[] = {"unset", "off", "on"};
  ControllerProfile p;
  p.control = r.string(obj, path, "control");
  p.powerUpUnits = static_cast<Units>(r.choice(obj, path, "power_up_units", kUnits));
  p.dOffsetMeasure = static_cast<DOffsetMeasure>(r.choice(obj, path, "d_offset_measure", kMeasure));
  p.compStartup = static_cast<CompStartup>(r.choice(obj, path, "comp_startup", kStartup));
  p.compStyle = static_cast<CompStyle>(r.choice(obj, path, "comp_style", kStyle));
  p.g73Retract = r.positive(obj, path, "g73_retract", 50.0);
  p.g83Clearance = r.positive(obj, path, "g83_clearance", 50.0);
  p.g83RetractAboveR = r.number(obj, path, "g83_retract_above_r", 0.0, 50.0);
  p.arcRadiusTolerance = r.positive(obj, path, "arc_radius_tolerance", 1.0);
  // true, false (a fixed switch), or "either" (the operator may run it on or off: both are checked).
  if (const Node* g = r.member(obj, path, "block_delete", true)) {
    if (g->isBool()) p.blockDelete = g->boolean();
    else if (g->isString() && g->string() == "either") p.blockDeleteEither = true;
    else r.fail(ErrorCode::kParse, at(path, "block_delete"), "expected true, false, or \"either\"");
  }
  p.maxSubprogramNesting = r.integer(obj, path, "max_subprogram_nesting", 1, 20);
  p.compMaxNonPlaneBlocks = r.integer(obj, path, "comp_max_non_plane_blocks", 0, 10);
  p.dwellPWithoutDecimal = static_cast<DwellPWithoutDecimal>(r.choice(obj, path, "dwell_p_without_decimal", kDwell));
  p.skipSameToolChange = static_cast<OnOffSetting>(r.choice(obj, path, "skip_same_tool_change", kOnOff));
  // Version 3 (machine profile keys that map to interpreter options).
  static const char* const kShift[] = {"unset", "x_plus", "x_minus", "y_plus", "y_minus"};
  p.g76G77Shift = static_cast<BoringShift>(r.choice(obj, path, "g76_g77_shift", kShift));
  static const char* const kCoord[] = {"unset", "fanuc", "haas", "yasnac"};
  static const CoordinateSystemStyle kCoordValue[] = {CoordinateSystemStyle::kUnset, CoordinateSystemStyle::kFanuc,
                                                      CoordinateSystemStyle::kHaas, CoordinateSystemStyle::kYasnac};
  p.coordinateSystem = kCoordValue[r.choice(obj, path, "coordinate_system", kCoord)];
  // true, false, or "unset" (depends on the software version).
  if (const Node* g = r.member(obj, path, "g154_selects_work_offset", true)) {
    if (g->isBool()) p.g154SelectsWorkOffset = g->boolean() ? YesNoSetting::kYes : YesNoSetting::kNo;
    else if (g->isString() && g->string() == "unset") p.g154SelectsWorkOffset = YesNoSetting::kUnset;
    else r.fail(ErrorCode::kParse, at(path, "g154_selects_work_offset"), "expected true, false, or \"unset\"");
  }
  p.optionalStop = static_cast<OnOffSetting>(r.choice(obj, path, "optional_stop", kOnOff));
  // true, false, or "unset" (what the shop's control does is not documented for its generation).
  if (const Node* g = r.member(obj, path, "g28_cancels_length_offset", true)) {
    if (g->isBool()) p.g28CancelsLengthOffset = g->boolean() ? YesNoSetting::kYes : YesNoSetting::kNo;
    else if (g->isString() && g->string() == "unset") p.g28CancelsLengthOffset = YesNoSetting::kUnset;
    else r.fail(ErrorCode::kParse, at(path, "g28_cancels_length_offset"), "expected true, false, or \"unset\"");
  }
  static const char* const kToolChangeXY[] = {"unset", "stay", "tool_change_position"};
  p.toolChangeXY = static_cast<ToolChangeXYSetting>(r.choice(obj, path, "tool_change_xy", kToolChangeXY));
  static const char* const kPocketPath[] = {"unset", "semicircle_lead_in"};
  p.circularPocketPath = static_cast<CircularPocketPath>(r.choice(obj, path, "circular_pocket_path", kPocketPath));
  // Optional (added after version 3 files were written): true, false, or "unset"; absent = "unset".
  if (const Node* g = r.member(obj, path, "g53_ignores_length_offset", false)) {
    if (g->isBool()) p.g53IgnoresLengthOffset = g->boolean() ? YesNoSetting::kYes : YesNoSetting::kNo;
    else if (g->isString() && g->string() == "unset") p.g53IgnoresLengthOffset = YesNoSetting::kUnset;
    else r.fail(ErrorCode::kParse, at(path, "g53_ignores_length_offset"), "expected true, false, or \"unset\"");
  }
  // Optional (added within version 3, like g53_ignores_length_offset): absent = "unset".
  if (r.member(obj, path, "g72_first_hole", false))
    p.g72FirstHole = static_cast<BoltLineFirstHole>(r.choice(obj, path, "g72_first_hole", kG72FirstHole));
  r.noUnknownKeys(obj, path);
  return p;
}

// "timing": cycle-time values (not used by the safety checks). 0 = not given.
MachineTiming readTiming(Reader& r, const Node& obj, const std::string& path) {
  MachineTiming t;
  if (const Node* a = r.member(obj, path, "axis_acceleration", true)) {
    t.axisAcceleration = r.vec3Value(*a, at(path, "axis_acceleration"), 1.0e6);
    if (r.ok() && (t.axisAcceleration.x < 0 || t.axisAcceleration.y < 0 || t.axisAcceleration.z < 0))
      r.fail(ErrorCode::kInvalidArgument, at(path, "axis_acceleration"), "must be >= 0 (mm/s^2; 0 = not given)");
  }
  t.toolChangeSeconds = r.number(obj, path, "tool_change_seconds", 0.0, 600.0);
  t.spindleStartSeconds = r.number(obj, path, "spindle_start_seconds", 0.0, 600.0);
  t.spindleStopSeconds = r.number(obj, path, "spindle_stop_seconds", 0.0, 600.0);
  r.noUnknownKeys(obj, path);
  return t;
}

// --- version 4 machine keys ------------------------------------------------------------------------

// File names of RotaryInterpolation, RotaryWrap and RapidPath, in enum order (reader and writer).
constexpr const char* kRotaryInterpolations[] = {"unset", "joint_linear"};
constexpr const char* kRotaryWraps[] = {"unset", "not_continuous", "unwound", "shortest_path", "signed_direction"};
constexpr const char* kRapidPaths[] = {"unset", "synchronized", "independent_axes"};

// "controller_profile": {"path", "id"} (version 4).
ControllerProfileRef readProfileRef(Reader& r, const Node& obj, const std::string& path) {
  ControllerProfileRef ref;
  ref.path = r.string(obj, path, "path", true, true);
  ref.id = r.string(obj, path, "id", true, true);
  r.noUnknownKeys(obj, path);
  return ref;
}

// "controller_settings": {"<name>": true | false | number | "string" | "unset"} (version 4). Only
// the JSON form is checked here: which names and values are allowed comes from the profile
// (compile(), when the dialect is built).
controller::SettingValues readSettings(Reader& r, const Node& obj, const std::string& path) {
  using V = controller::SettingValue;
  controller::SettingValues out;
  for (const auto& [name, v] : obj.members()) {
    const std::string p = at(path, name);
    if (name.empty()) {
      r.fail(ErrorCode::kInvalidArgument, p, "setting name must not be empty");
      break;
    }
    if (v.isBool()) {
      out[name] = V::of(v.boolean());
    } else if (v.isNumber()) {
      const double d = v.number();
      if (!std::isfinite(d)) {
        r.fail(ErrorCode::kInvalidArgument, p, "must be finite");
        break;
      }
      out[name] = V::of(d);
    } else if (v.isString()) {
      out[name] = v.string() == "unset" ? V::unset() : V::of(v.string());
    } else {
      r.fail(ErrorCode::kParse, p, "expected true, false, a number, a string, or \"unset\"");
      break;
    }
  }
  return out;
}

// "rotary": {"<addr>": {"interpolation", "wrap"}} (version 4; RFC 0010 section 4). One entry per
// rotary joint address, no other. "wrap": not_continuous (or unset) for a limited joint, not
// not_continuous for a continuous one.
std::map<std::string, RotaryAxisOptions> readRotary(Reader& r, const Node* obj, const MachineDefinition& m) {
  std::map<std::string, RotaryAxisOptions> out;
  std::map<std::string, const Joint*> joints;
  for (const Link& l : m.links)
    if (l.joint.type == JointType::kRotary) joints[l.address] = &l.joint;
  if (joints.empty()) {
    if (obj) r.fail(ErrorCode::kInvalidArgument, "rotary", "the machine has no rotary joint (remove the key)");
    return out;
  }
  if (!obj) {
    r.fail(ErrorCode::kParse, "rotary", "missing (required: the machine has rotary joints)");
    return out;
  }
  if (!obj->isObject()) {
    r.fail(ErrorCode::kParse, "rotary", "expected an object");
    return out;
  }
  for (const auto& [addr, v] : obj->members()) {
    const std::string p = at("rotary", addr);
    auto j = joints.find(addr);
    if (j == joints.end()) {
      r.fail(ErrorCode::kInvalidArgument, p, "no rotary joint has this address");
      break;
    }
    if (!v.isObject()) {
      r.fail(ErrorCode::kParse, p, "expected {\"interpolation\": ..., \"wrap\": ...}");
      break;
    }
    RotaryAxisOptions o;
    o.interpolation = static_cast<RotaryInterpolation>(r.choice(v, p, "interpolation", kRotaryInterpolations));
    o.wrap = static_cast<RotaryWrap>(r.choice(v, p, "wrap", kRotaryWraps));
    r.noUnknownKeys(v, p);
    if (!r.ok()) break;
    if (!j->second->continuous && o.wrap != RotaryWrap::kUnset && o.wrap != RotaryWrap::kNotContinuous)
      r.fail(ErrorCode::kInvalidArgument, at(p, "wrap"), "a limited joint is \"not_continuous\" (or \"unset\")");
    else if (j->second->continuous && o.wrap == RotaryWrap::kNotContinuous)
      r.fail(ErrorCode::kInvalidArgument, at(p, "wrap"), "the joint is continuous; \"not_continuous\" is for limited joints");
    out[addr] = o;
  }
  for (const auto& [addr, j] : joints)
    if (r.ok() && !out.count(addr)) r.fail(ErrorCode::kParse, at("rotary", addr), "missing (the machine has a rotary joint " + addr + ")");
  return out;
}

// --- job file ------------------------------------------------------------------------------------

// "1".."max" exactly (no sign, no leading zeros); 0 if not.
int registerNumber(const std::string& key, int max) {
  if (key.empty() || key.size() > 4 || key[0] == '0') return 0;
  int v = 0;
  for (char c : key) {
    if (c < '0' || c > '9') return 0;
    v = v * 10 + (c - '0');
  }
  return v <= max ? v : 0;
}

// Canonical index of a work offset code: G54..G59 -> 0..5, "G154 P1".."G154 P99" -> 6..104.
int workOffsetIndex(std::string_view code) {
  if (code.size() == 3 && code[0] == 'G' && code[1] == '5' && code[2] >= '4' && code[2] <= '9') return code[2] - '4';
  constexpr std::string_view kExt = "G154 P";
  if (code.substr(0, kExt.size()) != kExt) return -1;
  const std::string_view n = code.substr(kExt.size());
  if (n.empty() || n.size() > 2 || n[0] == '0') return -1;
  int v = 0;
  for (char c : n) {
    if (c < '0' || c > '9') return -1;
    v = v * 10 + (c - '0');
  }
  return (v >= 1 && v <= 99) ? 5 + v : -1;
}

// Version 3: registers 1..200 (the Haas classic range). Version 4: 1..9999; the controller
// profile's range is checked before the run.
std::map<int, OffsetRegister> readRegisters(Reader& r, const Node& root, const char* key) {
  const int max = r.version() == 3 ? kMaxOffsetRegister : kMaxOffsetRegisterV4;
  std::map<int, OffsetRegister> out;
  const Node* obj = r.object(root, "", key);
  if (!obj) return out;
  for (const auto& [k, v] : obj->members()) {
    const std::string path = at(key, k);
    const int reg = registerNumber(k, max);
    if (reg == 0) {
      r.fail(ErrorCode::kInvalidArgument, path, "register must be an integer 1.." + std::to_string(max));
      return out;
    }
    if (!v.isObject()) {
      r.fail(ErrorCode::kParse, path, "expected {\"geometry\": ..., \"wear\": ...}");
      return out;
    }
    OffsetRegister value;
    value.geometry = r.number(v, path, "geometry", -kMaxOffsetValue, kMaxOffsetValue);
    value.wear = r.number(v, path, "wear", -kMaxOffsetValue, kMaxOffsetValue);
    r.noUnknownKeys(v, path);
    if (!r.ok()) return out;
    out[reg] = value;  // keys are unique: the parser rejects duplicate keys
  }
  return out;
}

// hsim needs these tool fields given explicitly (cam.tools/1 would default them), with sane values.
void checkHsimToolFields(Reader& r, const Node& tool, const std::string& path, std::set<int>& numbers) {
  const int t = r.integer(tool, path, "number", 1, kMaxToolNumber);
  if (r.ok() && !numbers.insert(t).second)
    r.fail(ErrorCode::kInvalidArgument, at(path, "number"), "duplicate tool number T" + std::to_string(t));
  const Node* c = r.object(tool, path, "cutter");
  if (!c) return;
  const std::string cp = at(path, "cutter");
  if (!c->find("flute_length")) {
    r.fail(ErrorCode::kParse, at(cp, "flute_length"), "missing (required: non-flute contact depends on it)");
    return;
  }
  const double flute = r.positive(*c, cp, "flute_length", kMaxLength);
  r.positive(*c, cp, "shank_diameter", kMaxLength);
  const double overall = r.positive(*c, cp, "overall_length", kMaxLength);
  if (r.ok() && flute > overall)
    r.fail(ErrorCode::kInvalidArgument, at(cp, "flute_length"), "exceeds overall_length");
  const double stickOut = r.positive(tool, path, "stick_out", kMaxLength);
  if (r.ok() && stickOut > overall)
    r.fail(ErrorCode::kInvalidArgument, at(path, "stick_out"), "exceeds the cutter's overall_length");
  const double gauge = r.positive(tool, path, "gauge_length", kMaxLength);
  if (r.ok() && gauge < stickOut)
    r.fail(ErrorCode::kInvalidArgument, at(path, "gauge_length"), "is less than stick_out");
  r.member(tool, path, "holder", true);
}

// "placeholders": [{"field", "note"}], each field listed once. Fields are resolved later.
std::vector<Placeholder> readPlaceholders(Reader& r, const Node& root) {
  std::vector<Placeholder> out;
  const std::vector<Node>* placeholders = r.array(root, "", "placeholders");
  if (!placeholders) return out;
  std::set<std::string> seen;
  for (std::size_t i = 0; i < placeholders->size() && r.ok(); ++i) {
    const std::string pp = at("placeholders", i);
    const Node& e = (*placeholders)[i];
    if (!e.isObject()) {
      r.fail(ErrorCode::kParse, pp, "expected {\"field\": ..., \"note\": ...}");
      break;
    }
    Placeholder ph;
    ph.field = r.string(e, pp, "field", true, true);
    ph.note = r.string(e, pp, "note");
    r.noUnknownKeys(e, pp);
    if (r.ok() && !seen.insert(ph.field).second)
      r.fail(ErrorCode::kInvalidArgument, at(pp, "field"), "duplicate placeholder \"" + ph.field + "\"");
    out.push_back(std::move(ph));
  }
  return out;
}

// Placeholder fields must name something in the file (resolved after the unknown-key check so
// resolving cannot hide a typo).
Status resolvePlaceholders(const char* file, const Node& root, const std::vector<Placeholder>& placeholders) {
  for (std::size_t i = 0; i < placeholders.size(); ++i)
    if (!resolve(root, placeholders[i].field) || placeholders[i].field.rfind("placeholders", 0) == 0)
      return makeError(ErrorCode::kInvalidArgument, std::string(file) + ": " + at(at("placeholders", i), "field") +
                                                        ": \"" + placeholders[i].field + "\" is not a field of this file");
  return Status::Ok();
}

// "boring_bars" (optional; absent = none): [{"tool", "bar_diameter", "insert_reach",
// "insert_width", "insert_height", "insert_direction_deg"}]. Lengths are scaled like every other
// length (inch job files); the direction is degrees in any job file, or "unset". Needs the
// job's tools (read before).
std::vector<BoringBarSpec> readBoringBars(Reader& r, const Node& root, const JobFile& j) {
  std::vector<BoringBarSpec> out;
  const std::vector<Node>* bars = r.array(root, "", "boring_bars", /*required=*/false);
  if (!bars) return out;
  std::set<int> numbers;
  for (std::size_t i = 0; i < bars->size() && r.ok(); ++i) {
    const std::string bp = at("boring_bars", i);
    const Node& e = (*bars)[i];
    if (!e.isObject()) {
      r.fail(ErrorCode::kParse, bp, "expected an object");
      break;
    }
    BoringBarSpec b;
    b.tool = r.integer(e, bp, "tool", 1, kMaxToolNumber);
    if (!r.ok()) break;
    const Tool* t = findTool(j, b.tool);
    if (!t) {
      r.fail(ErrorCode::kInvalidArgument, at(bp, "tool"), "T" + std::to_string(b.tool) + " is not in tool_library");
      break;
    }
    if (!numbers.insert(b.tool).second) {
      r.fail(ErrorCode::kInvalidArgument, at(bp, "tool"), "T" + std::to_string(b.tool) + " is listed twice");
      break;
    }
    b.barDiameter = r.positive(e, bp, "bar_diameter", kMaxLength);
    b.insertReach = r.positive(e, bp, "insert_reach", kMaxLength);
    b.insertWidth = r.positive(e, bp, "insert_width", kMaxLength);
    b.insertHeight = r.positive(e, bp, "insert_height", kMaxLength);
    if (const Node* d = r.ok() ? r.member(e, bp, "insert_direction_deg", true) : nullptr) {
      if (d->isString() && d->string() == "unset") {
        b.insertDirection.reset();
      } else if (!d->isNumber()) {
        r.fail(ErrorCode::kParse, at(bp, "insert_direction_deg"), "expected degrees or \"unset\"");
      } else {
        // An angle has no length unit: never scaled.
        const double saved = r.lengthScale();
        r.setLengthScale(1.0);
        const double deg = r.numberValue(*d, at(bp, "insert_direction_deg"), -360.0, 360.0);
        r.setLengthScale(saved);
        b.insertDirection = degToRad(deg);
      }
    }
    r.noUnknownKeys(e, bp);
    if (!r.ok()) break;
    const Cutter& c = t->assembly.cutter;
    // The insert sweeps the circle of radius insert_reach while the spindle turns; the tool's
    // revolved flutes (used then) must be that circle, not something smaller.
    if (std::abs(c.diameter - 2.0 * b.insertReach) > 1e-6)
      r.fail(ErrorCode::kInvalidArgument, at(bp, "insert_reach"),
             "T" + std::to_string(b.tool) + " cutter.diameter (" + detail::number(c.diameter) +
                 " mm) must be 2 x insert_reach (" + detail::number(2.0 * b.insertReach) + " mm), the circle the insert sweeps");
    else if (b.barDiameter > 2.0 * b.insertReach)
      r.fail(ErrorCode::kInvalidArgument, at(bp, "bar_diameter"), "exceeds 2 x insert_reach");
    else if (!(b.insertWidth < 2.0 * b.insertReach))
      r.fail(ErrorCode::kInvalidArgument, at(bp, "insert_width"), "must be less than 2 x insert_reach");
    else if (b.insertHeight > c.fluteLength)
      r.fail(ErrorCode::kInvalidArgument, at(bp, "insert_height"),
             "exceeds T" + std::to_string(b.tool) + " cutter.flute_length");
    out.push_back(b);
  }
  std::sort(out.begin(), out.end(), [](const BoringBarSpec& a, const BoringBarSpec& b) { return a.tool < b.tool; });
  return out;
}

// The cam.tools/1 text of an inch job's tool library with "units" set to "mm", for the A2
// reader (which reads mm only). The numbers stay in inch; scaleToolLengths() converts them.
std::string libraryTextWithMmUnits(const Node& lib) {
  std::string out = "{";
  bool first = true;
  for (const auto& [k, v] : lib.members()) {
    if (!first) out += ",";
    first = false;
    out += detail::quoted(k) + ":" + (k == "units" ? std::string("\"mm\"") : detail::toText(v));
  }
  lib.markAllRead();
  return out + "}";
}

// Multiplies every length of a tool by `k` (inch job files). Angles (tip angle) are unchanged.
// Every length field of cam::Tool is listed here; a new length field in engine/types/tool.h must
// be added (the inch/mm twin test in hsim_setup_test.cc compares every field).
void scaleToolLengths(Tool& t, double k) {
  Cutter& c = t.assembly.cutter;
  c.diameter *= k;
  c.cornerRadius *= k;
  c.tipDiameter *= k;
  c.fluteLength *= k;
  c.shoulderLength *= k;
  c.shankDiameter *= k;
  c.overallLength *= k;
  c.threadPitch *= k;
  for (Vec2& p : t.assembly.holder.profile) p = Vec2{p.x * k, p.y * k};
  t.assembly.stickOut *= k;
  t.assembly.gaugeLength *= k;
}

}  // namespace

// --- names ------------------------------------------------------------------------------------

const char* fixtureKindName(FixtureKind kind) {
  switch (kind) {
    case FixtureKind::kViseJaw: return "vise_jaw";
    case FixtureKind::kViseBody: return "vise_body";
    case FixtureKind::kParallel: return "parallel";
    case FixtureKind::kClamp: return "clamp";
    case FixtureKind::kPlate: return "plate";
    case FixtureKind::kTable: return "table";
  }
  return "?";
}

const char* kinematicTypeName(KinematicType type) { return kKinematicTypes[static_cast<int>(type)]; }
const char* jointTypeName(JointType type) { return kJointTypes[static_cast<int>(type)]; }
const char* toolChangerTypeName(ToolChangerType type) { return kToolChangerTypes[static_cast<int>(type)]; }
const char* controllerFamilyName(ControllerFamily family) { return kControllers[static_cast<int>(family)]; }
const char* g72FirstHoleName(BoltLineFirstHole value) { return kG72FirstHole[static_cast<int>(value)]; }
const char* rotaryInterpolationName(RotaryInterpolation v) { return kRotaryInterpolations[static_cast<int>(v)]; }
const char* rotaryWrapName(RotaryWrap v) { return kRotaryWraps[static_cast<int>(v)]; }
const char* rapidPathName(RapidPath v) { return kRapidPaths[static_cast<int>(v)]; }

// --- shapes -----------------------------------------------------------------------------------

Result<Mesh> tessellate(const Shape& s) {
  Mesh m;
  if (s.kind == ShapeKind::kBox) {
    const Vec3 lo = s.box.min, hi = s.box.max;
    m.vertices = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
                  {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    m.indices = {0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
                 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7};
    return m;
  }
  if (s.kind == ShapeKind::kCylinder) {
    // Orthonormal (u, v, axis), right-handed, chosen deterministically from the axis.
    const Vec3 a = normalized(s.axis);
    const Vec3 helper = std::abs(a.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    const Vec3 u = normalized(cross(helper, a));
    const Vec3 v = cross(a, u);
    const int n = kCylinderSides;
    const double rv = s.radius / std::cos(kPi / n);  // circumscribed: apothem == radius
    const Vec3 top = s.baseCenter + a * s.length;
    for (int i = 0; i < n; ++i) {
      const double t = kTwoPi * i / n;
      const Vec3 d = u * (rv * std::cos(t)) + v * (rv * std::sin(t));
      m.vertices.push_back(s.baseCenter + d);  // 2i
      m.vertices.push_back(top + d);           // 2i + 1
    }
    const auto bc = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.push_back(s.baseCenter);
    m.vertices.push_back(top);
    for (int i = 0; i < n; ++i) {
      const auto b0 = static_cast<std::uint32_t>(2 * i), t0 = b0 + 1;
      const auto b1 = static_cast<std::uint32_t>(2 * ((i + 1) % n)), t1 = b1 + 1;
      m.indices.insert(m.indices.end(), {b0, b1, t1, b0, t1, t0});  // side, outward
      m.indices.insert(m.indices.end(), {bc, b1, b0});              // base, facing -axis
      m.indices.insert(m.indices.end(), {bc + 1, t0, t1});          // top, facing +axis
    }
    return m;
  }
  return makeError(ErrorCode::kInvalidArgument, "STL shapes are loaded by the caller, not tessellated");
}

// --- machine file -----------------------------------------------------------------------------

Result<MachineFile> parseMachineFile(std::string_view json) {
  auto doc = tools::json::parse(json);
  if (!doc) return makeError(doc.error().code, "machine: " + doc.error().message);
  const Node& root = doc.value();
  if (!root.isObject()) return makeError(ErrorCode::kParse, "machine: expected a JSON object");
  Reader r("machine");
  r.header(root, kMachineSchema, kMachineSchemaV3, /*allowInch=*/false);
  if (!r.ok()) return r.error();

  MachineFile f;
  f.version = r.version();
  const bool v3 = f.version == 3;
  MachineDefinition& m = f.machine;
  f.id = r.string(root, "", "id", true, true);
  f.description = r.string(root, "", "description", false);
  m.name = r.string(root, "", "name", true, true);
  // Version 3 only: the controller family (the file then means the Haas classic profile when it is
  // "haas"). Version 4 names its profile instead ("controller_profile" below).
  if (v3) m.controller = static_cast<ControllerFamily>(r.choice(root, "", "controller", kControllers));
  m.maxSpindleRpm = r.positive(root, "", "max_spindle_rpm", 100000.0);
  m.toolCapacity = r.integer(root, "", "tool_capacity", 1, kMaxToolNumber);

  if (const Node* c = r.object(root, "", "capabilities")) {
    const std::string cp = "capabilities";
    if (const auto* cycles = r.array(*c, cp, "cycles")) {
      for (std::size_t i = 0; i < cycles->size() && r.ok(); ++i) {
        const Node& e = (*cycles)[i];
        if (!e.isString() || e.string().size() < 2 || e.string()[0] != 'G') {
          r.fail(ErrorCode::kParse, at(at(cp, "cycles"), i), "expected a G code such as \"G83\"");
          break;
        }
        m.capabilities.cycles.push_back(e.string());
      }
    }
    m.capabilities.cutterCompensation = r.boolean(*c, cp, "cutter_compensation");
    m.capabilities.arcsIJKIncremental = r.boolean(*c, cp, "arcs_ijk_incremental");
    m.capabilities.maxArcSweepRad = degToRad(r.number(*c, cp, "max_arc_sweep_deg", 0.0, 360.0));
    m.capabilities.tiltedPlane = r.boolean(*c, cp, "tilted_plane");
    m.capabilities.toolCenterPoint = r.boolean(*c, cp, "tool_center_point");
    m.capabilities.inverseTimeFeed = r.boolean(*c, cp, "inverse_time_feed");
    r.noUnknownKeys(*c, cp);
  }

  if (const auto* links = r.array(root, "", "links")) {
    for (std::size_t i = 0; i < links->size() && r.ok(); ++i) {
      const std::string lp = at("links", i);
      if (!(*links)[i].isObject()) {
        r.fail(ErrorCode::kParse, lp, "expected an object");
        break;
      }
      m.links.push_back(readLink(r, (*links)[i], lp));
    }
    if (r.ok() && m.links.empty()) r.fail(ErrorCode::kInvalidArgument, "links", "must not be empty (hsim needs kinematics)");
  }

  if (const Node* s = r.object(root, "", "spindle")) {
    m.spindle.link = r.string(*s, "spindle", "link", true, true);
    m.spindle.gaugePoint = r.vec3(*s, "spindle", "gauge_point");
    m.spindle.toolDirection = r.unitVec3(*s, "spindle", "tool_direction");
    r.noUnknownKeys(*s, "spindle");
  }
  m.workpieceLink = r.string(root, "", "workpiece_link", true, true);
  m.kinematicType = static_cast<KinematicType>(r.choice(root, "", "kinematic_type", kKinematicTypes));
  if (const Node* tc = root.find("tool_change_position")) m.toolChangePosition = r.vec3Value(*tc, "tool_change_position");

  if (const auto* bodies = r.array(root, "", "bodies")) {
    for (std::size_t i = 0; i < bodies->size() && r.ok(); ++i) {
      const std::string bp = at("bodies", i);
      const Node& b = (*bodies)[i];
      if (!b.isObject()) {
        r.fail(ErrorCode::kParse, bp, "expected an object");
        break;
      }
      BodySpec spec;
      spec.name = r.string(b, bp, "name", true, true);
      spec.link = r.string(b, bp, "link", true, true);
      spec.shape = readShape(r, b, bp, /*allowStl=*/true);
      r.noUnknownKeys(b, bp);
      if (!r.ok()) break;
      MachineBody body{spec.name, spec.link, {}, Frame::identity()};
      if (spec.shape.kind == ShapeKind::kStl) {
        body.placement = spec.shape.placement;
      } else {
        body.mesh = tessellate(spec.shape).value();
      }
      m.bodies.push_back(std::move(body));
      f.bodies.push_back(std::move(spec));
    }
  }

  // Optional (added to version 3 without a new number, like shop_rules.positioning_feed): absent
  // = no tool changer modelled. Every key inside is required.
  if (const Node* tc = r.object(root, "", "tool_changer", false)) {
    const std::string tp = "tool_changer";
    ToolChangerSpec spec;
    spec.type = static_cast<ToolChangerType>(r.choice(*tc, tp, "type", kToolChangerTypes));
    spec.pockets = r.integer(*tc, tp, "pockets", 1, kMaxToolNumber);
    if (r.ok() && spec.pockets != m.toolCapacity)
      r.fail(ErrorCode::kInvalidArgument, at(tp, "pockets"),
             "must equal tool_capacity (" + std::to_string(m.toolCapacity) + ")");
    auto xy = [&](const char* key) {
      Vec2 v;
      const Node* n = r.member(*tc, tp, key, true);
      if (!n) return v;
      if (!n->isArray() || n->elements().size() != 2) {
        r.fail(ErrorCode::kParse, at(tp, key), "expected [x, y]");
        return v;
      }
      v.x = r.numberValue(n->elements()[0], at(tp, key) + "[0]", -kMaxLength, kMaxLength);
      v.y = r.numberValue(n->elements()[1], at(tp, key) + "[1]", -kMaxLength, kMaxLength);
      return v;
    };
    spec.centerIn = xy("center_in");
    spec.centerParked = xy("center_parked");
    spec.diameter = r.positive(*tc, tp, "diameter", kMaxLength);
    spec.undersideZ = r.number(*tc, tp, "underside_z", -kMaxLength, kMaxLength);
    r.noUnknownKeys(*tc, tp);
    if (r.ok() && !m.toolChangePosition)
      r.fail(ErrorCode::kInvalidArgument, tp, "needs tool_change_position (the carousel is placed relative to it)");
    f.toolChanger = spec;
  }

  // Version 4 (RFC 0010 section 4): rotary axis behaviour, required exactly when a link has a
  // rotary joint.
  if (!v3 && r.ok()) {
    f.rotary = readRotary(r, root.find("rotary"), m);
    const bool rotaryJoints = !f.rotary.empty();
    if (r.ok() && rotaryJoints)
      f.rapidPath = static_cast<RapidPath>(r.choice(root, "", "rapid_path", kRapidPaths));
    else if (r.ok() && root.find("rapid_path"))
      r.fail(ErrorCode::kInvalidArgument, "rapid_path", "the machine has no rotary joint (remove the key)");
  }

  if (v3) {
    if (const Node* p = r.object(root, "", "controller_profile")) f.profile = readProfile(r, *p, "controller_profile");
  } else {
    if (const Node* p = r.object(root, "", "controller_profile"))
      f.controllerProfileRef = readProfileRef(r, *p, "controller_profile");
    if (const Node* p = r.ok() ? r.object(root, "", "controller_settings") : nullptr)
      f.controllerSettings = readSettings(r, *p, "controller_settings");
  }
  if (const Node* t = r.object(root, "", "timing")) f.timing = readTiming(r, *t, "timing");
  if (const Node* s = r.object(root, "", "shop_rules")) {
    // Version 4: H = T is the controller's setting (Haas Setting 15), in controller_settings.
    if (v3) f.shopRules.hMustMatchT = r.boolean(*s, "shop_rules", "h_must_match_t");
    f.shopRules.dMustMatchT = r.boolean(*s, "shop_rules", "d_must_match_t");
    // Optional (added after version 3 files were written): a feed in mm/min > 0, or "unset";
    // absent = "unset". Machine files are mm (scale 1).
    if (const Node* g = r.member(*s, "shop_rules", "positioning_feed", false)) {
      if (g->isString() && g->string() == "unset") f.shopRules.positioningFeed.reset();
      else if (g->isNumber()) {
        const double v = r.numberValue(*g, at("shop_rules", "positioning_feed"), 0.0, kMaxRate);
        if (r.ok() && !(v > 0.0)) r.fail(ErrorCode::kInvalidArgument, at("shop_rules", "positioning_feed"), "must be > 0");
        f.shopRules.positioningFeed = v;
      } else {
        r.fail(ErrorCode::kParse, at("shop_rules", "positioning_feed"), "expected a feed in mm/min or \"unset\"");
      }
    }
    r.noUnknownKeys(*s, "shop_rules");
  }

  f.placeholders = readPlaceholders(r, root);
  r.noUnknownKeys(root, "");
  if (!r.ok()) return r.error();
  if (Status s = resolvePlaceholders("machine", root, f.placeholders); !s.ok()) return s.error();

  // X/Y/Z limits come from the joints addressed X/Y/Z (one source; validate() checks agreement).
  LinearAxisLimits* axes[] = {&m.x, &m.y, &m.z};
  for (int a = 0; a < 3; ++a) {
    const std::string address(1, static_cast<char>('X' + a));
    const Link* found = nullptr;
    for (const Link& l : m.links)
      if (l.address == address) found = &l;
    if (!found || found->joint.type != JointType::kLinear)
      return makeError(ErrorCode::kInvalidArgument,
                       "machine: links: no linear joint addressed " + address + " (hsim needs X, Y and Z)");
    *axes[a] = {found->joint.min, found->joint.max, found->joint.maxFeed, found->joint.rapidRate};
  }
  if (Status s = validate(m); !s.ok()) return s.error();
  if (!v3) applyClassicSettingsView(f);
  return f;
}

namespace {

// Index of `text` in `names` (0, the "unset" entry of every table below, when absent).
int indexOf(const std::string& text, std::initializer_list<const char*> names) {
  int i = 0;
  for (const char* n : names) {
    if (text == n) return i;
    ++i;
  }
  return 0;
}

}  // namespace

void applyClassicSettingsView(MachineFile& f) {
  using K = controller::SettingValue::Kind;
  auto value = [&](const char* name) -> const controller::SettingValue* {
    auto it = f.controllerSettings.find(name);
    return it == f.controllerSettings.end() ? nullptr : &it->second;
  };
  auto text = [&](const char* name) -> std::string {
    const auto* v = value(name);
    return v && v->kind == K::kText ? v->text : std::string();
  };
  auto number = [&](const char* name) -> double {
    const auto* v = value(name);
    return v && v->kind == K::kNumber ? v->number : 0.0;
  };
  auto yesNo = [&](const char* name) {
    const auto* v = value(name);
    if (!v || v->kind != K::kBool) return YesNoSetting::kUnset;
    return v->boolean ? YesNoSetting::kYes : YesNoSetting::kNo;
  };
  auto onOff = [&](const char* name) { return static_cast<OnOffSetting>(indexOf(text(name), {"unset", "off", "on"})); };

  ControllerProfile p;
  p.control = text("control");
  p.powerUpUnits = text("power_up_units") == "inch" ? Units::kInch : Units::kMm;
  p.dOffsetMeasure = static_cast<DOffsetMeasure>(indexOf(text("d_offset_measure"), {"unset", "radius", "diameter"}));
  p.compStartup = static_cast<CompStartup>(indexOf(text("comp_startup"), {"unset", "type_a", "type_b"}));
  p.compStyle = static_cast<CompStyle>(indexOf(text("comp_style"), {"unset", "fanuc", "yasnac"}));
  p.g73Retract = number("g73_retract");
  p.g83Clearance = number("g83_clearance");
  p.g83RetractAboveR = number("g83_retract_above_r");
  p.arcRadiusTolerance = number("arc_radius_tolerance");
  // No switch position: '/' lines are scanned as if they run (the interpreter refuses them).
  p.blockDelete = false;
  if (const auto* b = value("block_delete")) {
    if (b->kind == K::kBool) p.blockDelete = b->boolean;
    else if (b->kind == K::kText && b->text == "either") p.blockDelete = p.blockDeleteEither = true;  // as /3 reads it
  }
  p.maxSubprogramNesting = static_cast<int>(number("max_subprogram_nesting"));
  p.compMaxNonPlaneBlocks = static_cast<int>(number("comp_max_non_plane_blocks"));
  p.dwellPWithoutDecimal =
      static_cast<DwellPWithoutDecimal>(indexOf(text("dwell_p_without_decimal"), {"unset", "milliseconds", "seconds"}));
  p.skipSameToolChange = onOff("skip_same_tool_change");
  p.g76G77Shift = static_cast<BoringShift>(indexOf(text("g76_g77_shift"), {"unset", "x_plus", "x_minus", "y_plus", "y_minus"}));
  switch (indexOf(text("coordinate_system"), {"unset", "persistent_through_reset", "fanuc", "yasnac"})) {
    case 1: p.coordinateSystem = CoordinateSystemStyle::kHaas; break;
    case 2: p.coordinateSystem = CoordinateSystemStyle::kFanuc; break;
    case 3: p.coordinateSystem = CoordinateSystemStyle::kYasnac; break;
    default: p.coordinateSystem = CoordinateSystemStyle::kUnset; break;
  }
  p.g154SelectsWorkOffset = yesNo("g154_selects_work_offset");
  p.optionalStop = onOff("optional_stop");
  p.g28CancelsLengthOffset = yesNo("g28_cancels_length_offset");
  p.toolChangeXY = static_cast<ToolChangeXYSetting>(indexOf(text("tool_change_xy"), {"unset", "stay", "tool_change_position"}));
  p.circularPocketPath = static_cast<CircularPocketPath>(indexOf(text("circular_pocket_path"), {"unset", "semicircle_lead_in"}));
  p.g53IgnoresLengthOffset = yesNo("g53_ignores_length_offset");
  p.g72FirstHole = static_cast<BoltLineFirstHole>(indexOf(text("g72_first_hole"), {"unset", "at_start_point", "one_spacing_from_start"}));
  f.profile = p;
  f.shopRules.hMustMatchT = yesNo("h_must_match_t") == YesNoSetting::kYes;
}

std::string resolveRelativePath(std::string_view fromFile, std::string_view relative) {
  if (!relative.empty() && relative.front() == '/') return std::string(relative);
  const std::size_t slash = fromFile.find_last_of('/');
  const std::string joined = (slash == std::string_view::npos ? std::string() : std::string(fromFile.substr(0, slash + 1))) +
                             std::string(relative);
  std::vector<std::string> parts;
  std::size_t i = 0;
  while (i <= joined.size()) {
    std::size_t end = joined.find('/', i);
    if (end == std::string::npos) end = joined.size();
    const std::string part = joined.substr(i, end - i);
    if (part == "..") {
      if (!parts.empty() && parts.back() != "..") parts.pop_back();
      else parts.push_back(part);
    } else if (!part.empty() && part != ".") {
      parts.push_back(part);
    }
    i = end + 1;
  }
  std::string out;
  for (const std::string& p : parts) out += (out.empty() ? "" : "/") + p;
  return out;
}

Status attachControllerProfile(MachineFile& f, std::string_view text) {
  if (f.version == 3)
    return makeError(ErrorCode::kUnsupported,
                     "an hsim.machine/3 file is bound to the Haas classic controller profile; it names no profile file");
  f.loadedProfile.reset();
  auto profile = controller::readControllerProfile(text);
  if (!profile.ok()) {
    f.profileLoadError = profile.error().message;
    return profile.error();
  }
  if (profile.value().id != f.controllerProfileRef.id) {
    f.profileLoadError = "the file's id is \"" + profile.value().id + "\", the machine file names \"" +
                         f.controllerProfileRef.id + "\"";
    return makeError(ErrorCode::kInvalidArgument, f.profileLoadError);
  }
  f.profileLoadError.clear();
  f.loadedProfile = std::make_shared<const controller::ControllerProfile>(std::move(profile).value());
  return Status::Ok();
}

std::string settingField(const MachineFile& file, std::string_view name) {
  return (file.version == 3 ? "controller_profile." : "controller_settings.") + std::string(name);
}

bool isPlaceholder(const MachineFile& file, std::string_view field) {
  for (const auto& p : file.placeholders) {
    if (p.field == field) return true;
    // An enclosing object or array: "tool_changer" covers "tool_changer.diameter".
    if (field.size() > p.field.size() && field.substr(0, p.field.size()) == p.field &&
        (field[p.field.size()] == '.' || field[p.field.size()] == '['))
      return true;
    // A part of the field: "tool_changer.center_in[0]" makes "tool_changer.center_in" unknown.
    if (p.field.size() > field.size() && std::string_view(p.field).substr(0, field.size()) == field &&
        (p.field[field.size()] == '.' || p.field[field.size()] == '['))
      return true;
  }
  return false;
}

Status attachBodyMesh(MachineFile& file, const std::string& name, Mesh mesh) {
  for (std::size_t i = 0; i < file.bodies.size(); ++i) {
    if (file.bodies[i].name != name || file.bodies[i].shape.kind != ShapeKind::kStl) continue;
    if (mesh.triangleCount() == 0 || !isStructurallyValid(mesh))
      return makeError(ErrorCode::kInvalidArgument, "body \"" + name + "\": mesh is empty or structurally invalid");
    file.machine.bodies[i].mesh = std::move(mesh);
    return Status::Ok();
  }
  return makeError(ErrorCode::kNotFound, "no STL body named \"" + name + "\"");
}

// --- job file ----------------------------------------------------------------------------------

Result<JobFile> parseJobFile(std::string_view json) {
  auto doc = tools::json::parse(json);
  if (!doc) return makeError(doc.error().code, "job: " + doc.error().message);
  const Node& root = doc.value();
  if (!root.isObject()) return makeError(ErrorCode::kParse, "job: expected a JSON object");
  Reader r("job");
  // Inch job files: every length is converted to mm here, once (x 25.4), so the values can be
  // typed exactly as the inch control shows them. Nothing downstream sees inch.
  const double scale = r.header(root, kJobSchema, kJobSchemaV3, /*allowInch=*/true);
  if (!r.ok()) return r.error();
  const bool inch = scale != 1.0;
  r.setLengthScale(scale);

  JobFile j;
  j.description = r.string(root, "", "description", false);
  j.machineId = r.string(root, "", "machine_id", true, true);

  if (const Node* wo = r.object(root, "", "work_offsets")) {
    for (const auto& [code, v] : wo->members()) {
      const std::string path = at("work_offsets", code);
      // Version 3: the Haas classic names. Version 4: any name (no leading or trailing space);
      // the pre-run check holds it against the controller profile's registers.work_offsets.
      if (r.version() == 3 && workOffsetIndex(code) < 0) {
        r.fail(ErrorCode::kInvalidArgument, path, "unknown work offset; expected G54..G59 or \"G154 P1\"..\"G154 P99\"");
        break;
      }
      if (code.empty() || code.front() == ' ' || code.back() == ' ') {
        r.fail(ErrorCode::kInvalidArgument, path, "work offset name must not be empty or start or end with a space");
        break;
      }
      j.workOffsets.push_back({code, r.vec3Value(v, path)});
      if (!r.ok()) break;
    }
    // Known names first in their canonical order, then any other name by name.
    std::sort(j.workOffsets.begin(), j.workOffsets.end(), [](const WorkOffset& a, const WorkOffset& b) {
      const int ia = workOffsetIndex(a.code), ib = workOffsetIndex(b.code);
      if ((ia < 0) != (ib < 0)) return ib < 0;
      if (ia >= 0) return ia < ib;
      return a.code < b.code;
    });
  }
  if (r.ok()) j.lengthOffsets = readRegisters(r, root, "length_offsets");
  if (r.ok()) j.diameterOffsets = readRegisters(r, root, "diameter_offsets");

  if (const Node* lib = r.ok() ? r.object(root, "", "tool_library") : nullptr) {
    // The tool library states its own units; they must be the job's (no mixed files).
    if (const Node* u = lib->find("units"); u && u->isString() && u->string() != (inch ? "inch" : "mm"))
      r.fail(ErrorCode::kInvalidArgument, "tool_library.units",
             std::string("must be \"") + (inch ? "inch" : "mm") + "\" like the job's units, got \"" + u->string() + "\"");
    const std::vector<Node>* fileTools = r.array(*lib, "tool_library", "tools");
    if (const auto* ts = fileTools) {
      std::set<int> numbers;
      for (std::size_t i = 0; i < ts->size() && r.ok(); ++i) {
        const std::string tp = at("tool_library.tools", i);
        if (!(*ts)[i].isObject()) {
          r.fail(ErrorCode::kParse, tp, "expected an object");
          break;
        }
        checkHsimToolFields(r, (*ts)[i], tp, numbers);
      }
    }
    if (r.ok()) {
      auto tools = tools::parseToolLibrary(inch ? libraryTextWithMmUnits(*lib) : detail::toText(*lib));
      if (!tools) return makeError(tools.error().code, "job: tool_library: " + tools.error().message);
      j.tools = std::move(tools).value();
      if (inch) {
        for (Tool& t : j.tools) {
          // Cutting data mixes m/min and mm/tooth; its inch meaning (SFM? IPT?) is not defined,
          // so it is refused rather than guessed. hsim does not use it.
          if (!t.cuttingData.empty())
            return makeError(ErrorCode::kUnsupported, "job: tool_library: tool \"" + t.id.value +
                                                          "\": \"cutting\" data is not accepted in an inch job file");
          scaleToolLengths(t, scale);
        }
      }
      std::sort(j.tools.begin(), j.tools.end(), [](const Tool& a, const Tool& b) { return a.number < b.number; });
      // The file's tool order, which placeholder paths "tool_library.tools[i]" index (numbers
      // are whole and unique, checked above).
      for (std::size_t i = 0; fileTools && i < fileTools->size(); ++i)
        if (const Node* n = (*fileTools)[i].find("number"); n && n->isNumber())
          j.toolFileNumbers.push_back(static_cast<int>(n->number()));
      for (const Tool& t : j.tools)
        if (t.assembly.holder.profile.empty())
          return makeError(ErrorCode::kInvalidArgument, "job: tool_library: tool \"" + t.id.value + "\" (T" +
                                                            std::to_string(t.number) + "): holder profile is empty");
    }
  }

  j.setupWcs = r.string(root, "", "setup_wcs", true, true);
  if (r.ok() && !findWorkOffset(j, j.setupWcs))
    r.fail(ErrorCode::kInvalidArgument, "setup_wcs", "\"" + j.setupWcs + "\" is not in work_offsets");
  if (const Node* s = r.object(root, "", "stock")) {
    j.stock = readBox(r, *s, "stock");
    r.noUnknownKeys(*s, "stock");
  }

  if (const auto* fx = r.array(root, "", "fixtures")) {
    std::set<std::string> names;
    static const char* const kKinds[] = {"vise_jaw", "vise_body", "parallel", "clamp", "plate", "table"};
    for (std::size_t i = 0; i < fx->size() && r.ok(); ++i) {
      const std::string fp = at("fixtures", i);
      const Node& e = (*fx)[i];
      if (!e.isObject()) {
        r.fail(ErrorCode::kParse, fp, "expected an object");
        break;
      }
      FixtureSpec spec;
      spec.name = r.string(e, fp, "name", true, true);
      if (r.ok() && !names.insert(spec.name).second)
        r.fail(ErrorCode::kInvalidArgument, at(fp, "name"), "duplicate fixture name \"" + spec.name + "\"");
      spec.kind = static_cast<FixtureKind>(r.choice(e, fp, "kind", kKinds));
      const bool doNotCut = r.boolean(e, fp, "do_not_cut");
      if (r.ok() && !doNotCut)
        r.fail(ErrorCode::kUnsupported, at(fp, "do_not_cut"), "must be true (cuttable fixtures are not modelled)");
      if (r.ok()) spec.shape = readShape(r, e, fp, /*allowStl=*/false);
      r.noUnknownKeys(e, fp);
      j.fixtures.push_back(std::move(spec));
    }
  }

  if (const auto* subs = r.array(root, "", "subprograms")) {
    std::set<int> numbers;
    for (std::size_t i = 0; i < subs->size() && r.ok(); ++i) {
      const std::string sp = at("subprograms", i);
      const Node& e = (*subs)[i];
      if (!e.isObject()) {
        r.fail(ErrorCode::kParse, sp, "expected {\"number\": ..., \"path\": ...}");
        break;
      }
      SubprogramRef ref;
      ref.number = r.integer(e, sp, "number", 1, 99999);
      ref.path = r.string(e, sp, "path", true, true);
      r.noUnknownKeys(e, sp);
      if (r.ok() && !numbers.insert(ref.number).second)
        r.fail(ErrorCode::kInvalidArgument, at(sp, "number"), "duplicate subprogram O" + std::to_string(ref.number));
      j.subprograms.push_back(std::move(ref));
    }
    std::sort(j.subprograms.begin(), j.subprograms.end(),
              [](const SubprogramRef& a, const SubprogramRef& b) { return a.number < b.number; });
  }

  // How H was measured. Required: the H = gauge length assumption must be stated, never implied.
  if (const Node* t = r.ok() ? r.object(root, "", "tool_length_reference") : nullptr) {
    static const char* const kKinds[] = {"tool_length", "table_setter", "reference_tool"};
    const std::string tp = "tool_length_reference";
    ToolLengthReference& ref = j.toolLengthReference;
    ref.kind = static_cast<ToolLengthReferenceKind>(r.choice(*t, tp, "kind", kKinds));
    if (r.ok() && ref.kind == ToolLengthReferenceKind::kTableSetter)
      ref.setterTopZ = r.number(*t, tp, "setter_top_z", -kMaxLength, kMaxLength);
    if (r.ok() && ref.kind == ToolLengthReferenceKind::kReferenceTool) {
      ref.referenceTool = r.integer(*t, tp, "tool", 1, kMaxToolNumber);
      if (r.ok()) ref.referenceGaugeLength = r.positive(*t, tp, "gauge_length", kMaxLength);
    }
    r.noUnknownKeys(*t, tp);  // keys of another kind are unknown keys
  }
  if (r.ok()) j.lengthCheckTolerance = r.positive(root, "", "length_check_tolerance", 10.0);
  // G52 left on the control: [x, y, z] (a length, scaled in inch files) or "unset".
  if (const Node* g = r.ok() ? r.member(root, "", "g52_at_start", true) : nullptr) {
    if (g->isString() && g->string() == "unset") j.g52AtStart.reset();
    else if (g->isArray()) j.g52AtStart = r.vec3Value(*g, "g52_at_start");
    else r.fail(ErrorCode::kParse, "g52_at_start", "expected [x, y, z] or \"unset\"");
  }
  if (r.ok()) j.boringBars = readBoringBars(r, root, j);
  // Version 4 (RFC 0010 section 4): {"<addr>": degrees} or "unset"; optional (absent = unset).
  if (const Node* w = r.ok() && r.version() == 4 ? r.member(root, "", "work_offset_pose_deg", false) : nullptr) {
    const std::string wp = "work_offset_pose_deg";
    if (w->isString() && w->string() == "unset") {
      j.workOffsetPose.clear();
    } else if (!w->isObject()) {
      r.fail(ErrorCode::kParse, wp, "expected {\"B\": degrees, ...} or \"unset\"");
    } else {
      // An angle has no length unit: never scaled.
      const double saved = r.lengthScale();
      r.setLengthScale(1.0);
      for (const auto& [addr, v] : w->members()) {
        if (addr != "A" && addr != "B" && addr != "C") {
          r.fail(ErrorCode::kInvalidArgument, at(wp, addr), "expected a rotary address A, B or C");
          break;
        }
        j.workOffsetPose[addr] = degToRad(r.numberValue(v, at(wp, addr), -36000.0, 36000.0));
        if (!r.ok()) break;
      }
      r.setLengthScale(saved);
    }
  }
  if (r.ok()) j.placeholders = readPlaceholders(r, root);
  r.noUnknownKeys(root, "");
  if (!r.ok()) return r.error();
  if (Status s = resolvePlaceholders("job", root, j.placeholders); !s.ok()) return s.error();
  return j;
}

const WorkOffset* findWorkOffset(const JobFile& job, std::string_view code) {
  for (const WorkOffset& w : job.workOffsets)
    if (w.code == code) return &w;
  return nullptr;
}

const Tool* findTool(const JobFile& job, int number) {
  for (const Tool& t : job.tools)
    if (t.number == number) return &t;
  return nullptr;
}

const BoringBarSpec* findBoringBar(const JobFile& job, int number) {
  for (const BoringBarSpec& b : job.boringBars)
    if (b.tool == number) return &b;
  return nullptr;
}

}  // namespace cam::sim::setup
