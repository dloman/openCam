// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/tool_library_file.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <map>
#include <optional>
#include <set>

#include "engine/tools/json_doc.h"
#include "engine/types/units.h"

namespace cam::tools {
namespace {

using json::Node;

struct ShapeEntry {
  CutterShape shape;
  const char* name;
};
constexpr ShapeEntry kShapes[] = {
    {CutterShape::kFlat, "flat"},           {CutterShape::kBall, "ball"},
    {CutterShape::kBull, "bull"},           {CutterShape::kChamfer, "chamfer"},
    {CutterShape::kSpotDrill, "spot_drill"}, {CutterShape::kDrill, "drill"},
    {CutterShape::kTap, "tap"},             {CutterShape::kThreadMill, "thread_mill"},
    {CutterShape::kFaceMill, "face_mill"},
};

struct CoolantEntry {
  Coolant coolant;
  const char* name;
};
constexpr CoolantEntry kCoolants[] = {
    {Coolant::kOff, "off"},   {Coolant::kFlood, "flood"},
    {Coolant::kMist, "mist"}, {Coolant::kAir, "air"},
    {Coolant::kThroughTool, "through_tool"},
};

// Field reader that turns the first problem into an Error with the field's path.
class Reader {
 public:
  bool ok() const { return !error_.has_value(); }
  Error error() const { return *error_; }

  void fail(ErrorCode code, const std::string& path, const std::string& what) {
    if (!error_) error_ = makeError(code, path + ": " + what);
  }

  const Node* member(const Node& obj, const std::string& path, std::string_view key, bool required) {
    const Node* n = obj.find(key);
    if (!n && required) fail(ErrorCode::kParse, path, "missing \"" + std::string(key) + "\"");
    return n;
  }

  double number(const Node& obj, const std::string& path, std::string_view key, double def,
                bool required = false) {
    const Node* n = member(obj, path, key, required);
    if (!n) return def;
    if (!n->isNumber()) {
      fail(ErrorCode::kParse, path + "." + std::string(key), "expected a number");
      return def;
    }
    return n->number();
  }

  double nonNegative(const Node& obj, const std::string& path, std::string_view key) {
    const double v = number(obj, path, key, 0.0);
    if (v < 0.0) fail(ErrorCode::kInvalidArgument, path + "." + std::string(key), "must be >= 0");
    return v;
  }

  int integer(const Node& obj, const std::string& path, std::string_view key, int def,
              bool required = false) {
    const Node* n = member(obj, path, key, required);
    if (!n) return def;
    const double d = n->isNumber() ? n->number() : 0.5;
    if (!n->isNumber() || d != std::floor(d) || std::fabs(d) > 1e9) {
      fail(ErrorCode::kParse, path + "." + std::string(key), "expected an integer");
      return def;
    }
    return static_cast<int>(d);
  }

  std::string string(const Node& obj, const std::string& path, std::string_view key,
                     bool required = false) {
    const Node* n = member(obj, path, key, required);
    if (!n) return {};
    if (!n->isString()) {
      fail(ErrorCode::kParse, path + "." + std::string(key), "expected a string");
      return {};
    }
    return n->string();
  }

  // Unknown keys are typos or unsupported fields in our own format: reject them.
  void noUnknownKeys(const Node& obj, const std::string& path) {
    std::vector<std::string> unknown;
    obj.unread(path, unknown);
    if (!unknown.empty()) fail(ErrorCode::kParse, unknown.front(), "unknown field");
  }

 private:
  std::optional<Error> error_;
};

std::optional<CutterShape> shapeFromName(const std::string& s) {
  for (const auto& e : kShapes)
    if (s == e.name) return e.shape;
  return std::nullopt;
}

std::optional<Coolant> coolantFromName(const std::string& s) {
  for (const auto& e : kCoolants)
    if (s == e.name) return e.coolant;
  return std::nullopt;
}

Holder readHolder(Reader& r, const Node& h, const std::string& path) {
  Holder holder;
  holder.name = r.string(h, path, "name");
  if (const Node* p = r.member(h, path, "profile", true)) {
    if (!p->isArray()) {
      r.fail(ErrorCode::kParse, path + ".profile", "expected an array of [radius, depth] pairs");
      return holder;
    }
    const auto& pts = p->elements();
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const std::string ppath = path + ".profile[" + std::to_string(i) + "]";
      const Node& pt = pts[i];
      if (!pt.isArray() || pt.elements().size() != 2 || !pt.elements()[0].isNumber() ||
          !pt.elements()[1].isNumber()) {
        r.fail(ErrorCode::kParse, ppath, "expected [radius, depth]");
        return holder;
      }
      const double rad = pt.elements()[0].number(), depth = pt.elements()[1].number();
      if (rad < 0.0 || depth < 0.0) {
        r.fail(ErrorCode::kInvalidArgument, ppath, "radius and depth must be >= 0");
        return holder;
      }
      holder.profile.push_back(Vec2{rad, depth});
    }
  }
  r.noUnknownKeys(h, path);
  return holder;
}

double holderLength(const Holder& h) {
  double len = 0.0;
  for (const auto& p : h.profile) len = std::max(len, p.y);
  return len;
}

Cutter readCutter(Reader& r, const Node& c, const std::string& path) {
  Cutter cut;
  const std::string shape = r.string(c, path, "shape", true);
  if (r.ok()) {
    if (auto s = shapeFromName(shape)) {
      cut.shape = *s;
    } else {
      r.fail(ErrorCode::kParse, path + ".shape", "unknown shape \"" + shape + "\"");
    }
  }
  cut.diameter = r.number(c, path, "diameter", 0.0, true);
  if (r.ok() && !(cut.diameter > 0.0))
    r.fail(ErrorCode::kInvalidArgument, path + ".diameter", "must be > 0");
  cut.cornerRadius = r.nonNegative(c, path, "corner_radius");
  cut.tipDiameter = r.nonNegative(c, path, "tip_diameter");
  cut.tipAngle = degToRad(r.nonNegative(c, path, "tip_angle_deg"));
  cut.fluteLength = r.nonNegative(c, path, "flute_length");
  cut.shoulderLength = r.nonNegative(c, path, "shoulder_length");
  cut.shankDiameter = r.nonNegative(c, path, "shank_diameter");
  cut.overallLength = r.nonNegative(c, path, "overall_length");
  cut.flutes = r.integer(c, path, "flutes", 0);
  if (cut.flutes < 0) r.fail(ErrorCode::kInvalidArgument, path + ".flutes", "must be >= 0");
  cut.threadPitch = r.nonNegative(c, path, "pitch");
  if (r.ok() && cut.cornerRadius > cut.diameter / 2.0)
    r.fail(ErrorCode::kInvalidArgument, path + ".corner_radius", "exceeds diameter / 2");
  r.noUnknownKeys(c, path);
  return cut;
}

CuttingData readCutting(Reader& r, const Node& d, const std::string& path) {
  CuttingData cd;
  cd.materialGroup = r.string(d, path, "material", true);
  cd.surfaceSpeed = r.nonNegative(d, path, "vc");
  cd.feedPerTooth = r.nonNegative(d, path, "fz");
  cd.feedPerRev = r.nonNegative(d, path, "fn");
  cd.maxRadialRatio = r.nonNegative(d, path, "ae_max");
  cd.maxAxialRatio = r.nonNegative(d, path, "ap_max");
  const std::string coolant = r.string(d, path, "coolant");
  if (!coolant.empty()) {
    if (auto c = coolantFromName(coolant)) {
      cd.coolant = *c;
    } else {
      r.fail(ErrorCode::kParse, path + ".coolant", "unknown coolant \"" + coolant + "\"");
    }
  }
  r.noUnknownKeys(d, path);
  return cd;
}

Tool readTool(Reader& r, const Node& t, const std::string& path,
              const std::map<std::string, Holder>& holders) {
  Tool tool;
  tool.id = ToolId{r.string(t, path, "id", true)};
  if (r.ok() && tool.id.value.empty()) r.fail(ErrorCode::kInvalidArgument, path + ".id", "empty");
  tool.description = r.string(t, path, "description");
  tool.number = r.integer(t, path, "number", 0);
  tool.lengthOffset = r.integer(t, path, "length_offset", tool.number);
  tool.diameterOffset = r.integer(t, path, "diameter_offset", tool.number);
  if (const Node* c = r.member(t, path, "cutter", true)) {
    if (c->isObject()) {
      tool.assembly.cutter = readCutter(r, *c, path + ".cutter");
    } else {
      r.fail(ErrorCode::kParse, path + ".cutter", "expected an object");
    }
  }
  if (const Node* h = r.member(t, path, "holder", false)) {
    if (h->isString()) {
      auto it = holders.find(h->string());
      if (it == holders.end()) {
        r.fail(ErrorCode::kInvalidArgument, path + ".holder", "no holder \"" + h->string() + "\"");
      } else {
        tool.assembly.holder = it->second;
      }
    } else if (h->isObject()) {
      tool.assembly.holder = readHolder(r, *h, path + ".holder");
    } else {
      r.fail(ErrorCode::kParse, path + ".holder", "expected a holder id or object");
    }
  }
  tool.assembly.stickOut = r.nonNegative(t, path, "stick_out");
  tool.assembly.gaugeLength = tool.assembly.stickOut + holderLength(tool.assembly.holder);
  if (t.find("gauge_length")) tool.assembly.gaugeLength = r.nonNegative(t, path, "gauge_length");
  if (const Node* cs = r.member(t, path, "cutting", false)) {
    if (!cs->isArray()) {
      r.fail(ErrorCode::kParse, path + ".cutting", "expected an array");
    } else {
      const auto& items = cs->elements();
      for (std::size_t i = 0; i < items.size(); ++i) {
        const std::string cpath = path + ".cutting[" + std::to_string(i) + "]";
        if (!items[i].isObject()) {
          r.fail(ErrorCode::kParse, cpath, "expected an object");
          break;
        }
        tool.cuttingData.push_back(readCutting(r, items[i], cpath));
      }
    }
  }
  r.noUnknownKeys(t, path);
  return tool;
}

// --- writer -------------------------------------------------------------------------------

std::string num(double d) {
  if (d == 0.0) return "0";  // also normalizes -0
  char buf[32];
  auto [p, ec] = std::to_chars(buf, buf + sizeof buf, d);
  return ec == std::errc() ? std::string(buf, p) : std::string("0");
}

std::string quoted(const std::string& s) {
  std::string out = "\"";
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          static const char* hex = "0123456789abcdef";
          buf[0] = '\\'; buf[1] = 'u'; buf[2] = '0'; buf[3] = '0';
          buf[4] = hex[c >> 4]; buf[5] = hex[c & 0xF];
          out.append(buf, 6);
        } else {
          out += static_cast<char>(c);
        }
    }
  }
  return out + "\"";
}

}  // namespace

const char* shapeName(CutterShape shape) {
  for (const auto& e : kShapes)
    if (e.shape == shape) return e.name;
  return "flat";
}

const char* coolantName(Coolant coolant) {
  for (const auto& e : kCoolants)
    if (e.coolant == coolant) return e.name;
  return "off";
}

Status validateTools(const std::vector<Tool>& tools) {
  std::set<std::string> ids;
  for (const auto& t : tools) {
    if (t.id.value.empty()) return makeError(ErrorCode::kInvalidArgument, "tool with empty id");
    if (!ids.insert(t.id.value).second)
      return makeError(ErrorCode::kInvalidArgument, "duplicate tool id " + t.id.value);
    const Cutter& c = t.assembly.cutter;
    if (!(c.diameter > 0.0))
      return makeError(ErrorCode::kInvalidArgument, t.id.value + ": diameter must be > 0");
    const double lengths[] = {c.cornerRadius, c.tipDiameter, c.tipAngle, c.fluteLength,
                              c.shoulderLength, c.shankDiameter, c.overallLength, c.threadPitch,
                              t.assembly.stickOut, t.assembly.gaugeLength};
    for (double v : lengths)
      if (!(v >= 0.0) || !std::isfinite(v))
        return makeError(ErrorCode::kInvalidArgument, t.id.value + ": negative or non-finite size");
    if (c.flutes < 0) return makeError(ErrorCode::kInvalidArgument, t.id.value + ": flutes < 0");
    for (const auto& cd : t.cuttingData) {
      const double vals[] = {cd.surfaceSpeed, cd.feedPerTooth, cd.feedPerRev, cd.maxRadialRatio,
                             cd.maxAxialRatio};
      for (double v : vals)
        if (!(v >= 0.0) || !std::isfinite(v))
          return makeError(ErrorCode::kInvalidArgument,
                           t.id.value + ": negative or non-finite cutting data");
    }
  }
  return Status::Ok();
}

Result<std::vector<Tool>> parseToolLibrary(std::string_view text) {
  auto doc = json::parse(text);
  if (!doc) return doc.error();
  const Node& root = doc.value();
  if (!root.isObject()) return makeError(ErrorCode::kParse, "tool library: expected an object");

  Reader r;
  const std::string schema = r.string(root, "", "schema", true);
  if (!r.ok()) return r.error();
  if (schema != kToolLibrarySchema && schema != "cam.tools/0-draft")
    return makeError(ErrorCode::kUnsupported, "unsupported tool library schema \"" + schema + "\"");
  const std::string units = r.string(root, "", "units", true);
  if (!r.ok()) return r.error();
  if (units != "mm")
    return makeError(ErrorCode::kUnsupported, "units must be \"mm\", got \"" + units + "\"");

  std::map<std::string, Holder> holders;
  if (const Node* hs = root.find("holders")) {
    if (!hs->isArray()) return makeError(ErrorCode::kParse, "holders: expected an array");
    const auto& items = hs->elements();
    for (std::size_t i = 0; i < items.size() && r.ok(); ++i) {
      const std::string path = "holders[" + std::to_string(i) + "]";
      if (!items[i].isObject()) return makeError(ErrorCode::kParse, path + ": expected an object");
      const std::string id = r.string(items[i], path, "id", true);
      Holder h = readHolder(r, items[i], path);
      if (r.ok() && !holders.emplace(id, std::move(h)).second)
        r.fail(ErrorCode::kInvalidArgument, path + ".id", "duplicate holder id \"" + id + "\"");
    }
  }

  std::vector<Tool> tools;
  if (const Node* ts = r.member(root, "", "tools", true)) {
    if (!ts->isArray()) return makeError(ErrorCode::kParse, "tools: expected an array");
    const auto& items = ts->elements();
    for (std::size_t i = 0; i < items.size() && r.ok(); ++i) {
      const std::string path = "tools[" + std::to_string(i) + "]";
      if (!items[i].isObject()) return makeError(ErrorCode::kParse, path + ": expected an object");
      tools.push_back(readTool(r, items[i], path, holders));
    }
  }
  r.noUnknownKeys(root, "");
  if (!r.ok()) return r.error();
  if (Status s = validateTools(tools); !s) return s.error();
  std::sort(tools.begin(), tools.end(), [](const Tool& a, const Tool& b) { return a.id < b.id; });
  return tools;
}

std::string writeToolLibrary(std::vector<Tool> tools) {
  std::sort(tools.begin(), tools.end(), [](const Tool& a, const Tool& b) { return a.id < b.id; });
  std::string o;
  o += "{\n  \"schema\": " + quoted(kToolLibrarySchema) + ",\n  \"units\": \"mm\",\n";
  o += "  \"tools\": [";
  for (std::size_t i = 0; i < tools.size(); ++i) {
    const Tool& t = tools[i];
    const Cutter& c = t.assembly.cutter;
    o += i ? ",\n" : "\n";
    o += "    {\"id\": " + quoted(t.id.value) + ", \"number\": " + std::to_string(t.number) +
         ", \"length_offset\": " + std::to_string(t.lengthOffset) +
         ", \"diameter_offset\": " + std::to_string(t.diameterOffset) + ",\n";
    o += "     \"description\": " + quoted(t.description) + ",\n";
    o += "     \"cutter\": {\"shape\": " + quoted(shapeName(c.shape)) +
         ", \"diameter\": " + num(c.diameter) + ", \"corner_radius\": " + num(c.cornerRadius) +
         ", \"tip_diameter\": " + num(c.tipDiameter) +
         ", \"tip_angle_deg\": " + num(radToDeg(c.tipAngle)) +
         ", \"flute_length\": " + num(c.fluteLength) +
         ", \"shoulder_length\": " + num(c.shoulderLength) +
         ", \"shank_diameter\": " + num(c.shankDiameter) +
         ", \"overall_length\": " + num(c.overallLength) +
         ", \"flutes\": " + std::to_string(c.flutes) + ", \"pitch\": " + num(c.threadPitch) +
         "},\n";
    const Holder& h = t.assembly.holder;
    if (!h.name.empty() || !h.profile.empty()) {
      o += "     \"holder\": {\"name\": " + quoted(h.name) + ", \"profile\": [";
      for (std::size_t k = 0; k < h.profile.size(); ++k)
        o += (k ? ", [" : "[") + num(h.profile[k].x) + ", " + num(h.profile[k].y) + "]";
      o += "]},\n";
    }
    o += "     \"stick_out\": " + num(t.assembly.stickOut) +
         ", \"gauge_length\": " + num(t.assembly.gaugeLength) + ",\n";
    o += "     \"cutting\": [";
    for (std::size_t k = 0; k < t.cuttingData.size(); ++k) {
      const CuttingData& cd = t.cuttingData[k];
      o += k ? ",\n       " : "";
      o += "{\"material\": " + quoted(cd.materialGroup) + ", \"vc\": " + num(cd.surfaceSpeed) +
           ", \"fz\": " + num(cd.feedPerTooth) + ", \"fn\": " + num(cd.feedPerRev) +
           ", \"ae_max\": " + num(cd.maxRadialRatio) + ", \"ap_max\": " + num(cd.maxAxialRatio) +
           ", \"coolant\": " + quoted(coolantName(cd.coolant)) + "}";
    }
    o += "]}";
  }
  o += tools.empty() ? "]\n}\n" : "\n  ]\n}\n";
  return o;
}

Result<FileToolLibrary> FileToolLibrary::load(const std::string& path) {
  auto text = json::readFile(path);
  if (!text) return text.error();
  auto tools = parseToolLibrary(text.value());
  if (!tools) return makeError(tools.error().code, path + ": " + tools.error().message);
  return FileToolLibrary(std::move(tools).value());
}

Result<FileToolLibrary> FileToolLibrary::fromTools(std::vector<Tool> tools) {
  if (Status s = validateTools(tools); !s) return s.error();
  std::sort(tools.begin(), tools.end(), [](const Tool& a, const Tool& b) { return a.id < b.id; });
  return FileToolLibrary(std::move(tools));
}

Result<Tool> FileToolLibrary::get(const ToolId& id) const {
  auto it = std::lower_bound(tools_.begin(), tools_.end(), id,
                             [](const Tool& t, const ToolId& k) { return t.id < k; });
  if (it == tools_.end() || it->id != id) return makeError(ErrorCode::kNotFound, "no tool " + id.value);
  return *it;
}

std::vector<Tool> FileToolLibrary::list() const { return tools_; }

}  // namespace cam::tools
