// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/importers.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <optional>

#include "engine/tools/json_doc.h"
#include "engine/types/units.h"

namespace cam::tools {
namespace {

using json::Node;
namespace fs = std::filesystem;

constexpr double kFootToM = 0.3048;

// Collects notes about fields that were present but could not be used.
struct Notes {
  std::vector<std::string>& out;
  void add(const std::string& path, const std::string& what) { out.push_back(path + ": " + what); }
};

// Number member, or nullopt when absent. A member of the wrong kind is reported.
std::optional<double> numberMember(const Node& obj, const std::string& path, std::string_view key,
                                   Notes& notes) {
  const Node* n = obj.find(key);
  if (!n) return std::nullopt;
  if (!n->isNumber()) {
    notes.add(path + "." + std::string(key), "expected a number, got " + n->describe());
    return std::nullopt;
  }
  return n->number();
}

std::optional<std::string> stringMember(const Node& obj, const std::string& path,
                                        std::string_view key, Notes& notes) {
  const Node* n = obj.find(key);
  if (!n) return std::nullopt;
  if (!n->isString()) {
    notes.add(path + "." + std::string(key), "expected a string, got " + n->describe());
    return std::nullopt;
  }
  return n->string();
}

std::optional<int> intMember(const Node& obj, const std::string& path, std::string_view key,
                             Notes& notes) {
  auto d = numberMember(obj, path, key, notes);
  if (!d) return std::nullopt;
  if (*d != std::floor(*d) || std::fabs(*d) > 1e9) {
    notes.add(path + "." + std::string(key), "expected an integer");
    return std::nullopt;
  }
  return static_cast<int>(*d);
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

std::optional<Coolant> coolantFromFusion(const std::string& raw) {
  const std::string s = lower(raw);
  if (s == "disabled" || s == "off" || s == "none") return Coolant::kOff;
  if (s.find("through tool") != std::string::npos) return Coolant::kThroughTool;
  if (s == "flood" || s == "high pressure") return Coolant::kFlood;
  if (s == "mist") return Coolant::kMist;
  if (s == "air") return Coolant::kAir;
  return std::nullopt;
}

std::optional<CutterShape> shapeFromFusion(const std::string& type) {
  if (type == "flat end mill") return CutterShape::kFlat;
  if (type == "ball end mill") return CutterShape::kBall;
  if (type == "bull nose end mill") return CutterShape::kBull;
  if (type == "chamfer mill") return CutterShape::kChamfer;
  if (type == "spot drill") return CutterShape::kSpotDrill;
  if (type == "drill") return CutterShape::kDrill;
  if (type == "tap right hand" || type == "tap left hand") return CutterShape::kTap;
  if (type == "thread mill") return CutterShape::kThreadMill;
  if (type == "face mill") return CutterShape::kFaceMill;
  return std::nullopt;
}

// Fusion holder: "segments" listed from the nose upward, each {height, lower-diameter,
// upper-diameter}. Our profile runs from the gauge line (top of the holder) toward the tip.
Holder fusionHolder(const Node& h, const std::string& path, double toolScale, Notes& notes) {
  Holder holder;
  if (auto d = stringMember(h, path, "description", notes)) holder.name = *d;
  double scale = toolScale;
  if (auto u = stringMember(h, path, "unit", notes)) {
    if (*u == "inches") scale = 25.4;
    else if (*u == "millimeters") scale = 1.0;
    else notes.add(path + ".unit", "unknown unit \"" + *u + "\", assuming the tool's");
  }
  const Node* segs = h.find("segments");
  if (!segs) return holder;
  if (!segs->isArray()) {
    notes.add(path + ".segments", "expected an array");
    return holder;
  }
  struct Seg { double height, lower, upper; };
  std::vector<Seg> list;
  double total = 0.0;
  const auto& items = segs->elements();
  for (std::size_t i = 0; i < items.size(); ++i) {
    const std::string sp = path + ".segments[" + std::to_string(i) + "]";
    if (!items[i].isObject()) {
      notes.add(sp, "expected an object");
      continue;
    }
    auto hgt = numberMember(items[i], sp, "height", notes);
    auto lo = numberMember(items[i], sp, "lower-diameter", notes);
    auto up = numberMember(items[i], sp, "upper-diameter", notes);
    if (!hgt || !lo || !up || *hgt < 0 || *lo < 0 || *up < 0) {
      notes.add(sp, "incomplete or negative segment, holder profile dropped");
      return Holder{holder.name, {}};
    }
    list.push_back({*hgt * scale, *lo * scale / 2.0, *up * scale / 2.0});
    total += *hgt * scale;
  }
  // Walk from the top segment down: depth below gauge = total - height above nose.
  double above = total;
  for (auto it = list.rbegin(); it != list.rend(); ++it) {
    const Vec2 top{it->upper, total - above};
    const Vec2 bottom{it->lower, total - (above - it->height)};
    if (holder.profile.empty() || holder.profile.back().x != top.x || holder.profile.back().y != top.y)
      holder.profile.push_back(top);
    holder.profile.push_back(bottom);
    above -= it->height;
  }
  return holder;
}

double holderLength(const Holder& h) {
  double len = 0.0;
  for (const auto& p : h.profile) len = std::max(len, p.y);
  return len;
}

std::optional<Tool> fusionTool(const Node& t, const std::string& path, std::size_t index,
                               Notes& notes) {
  auto type = stringMember(t, path, "type", notes);
  if (!type) {
    notes.add(path, "no tool type, entry skipped");
    t.markAllRead();
    return std::nullopt;
  }
  auto shape = shapeFromFusion(*type);
  if (!shape) {
    notes.add(path + ".type", "unsupported type \"" + *type + "\", entry skipped");
    t.markAllRead();
    return std::nullopt;
  }

  double scale = 1.0;
  double speedScale = 1.0;
  if (auto u = stringMember(t, path, "unit", notes)) {
    if (*u == "inches") {
      scale = 25.4;
      speedScale = kFootToM;
    } else if (*u != "millimeters") {
      notes.add(path + ".unit", "unknown unit \"" + *u + "\", entry skipped");
      t.markAllRead();
      return std::nullopt;
    }
  }

  Tool tool;
  if (auto g = stringMember(t, path, "guid", notes); g && !g->empty()) {
    tool.id = ToolId{*g};
  } else {
    tool.id = ToolId{"fusion-" + std::to_string(index)};
  }
  if (auto d = stringMember(t, path, "description", notes)) tool.description = *d;
  if (*type == "tap left hand") notes.add(path + ".type", "left-hand tap imported as right-hand");

  Cutter& c = tool.assembly.cutter;
  c.shape = *shape;
  if (const Node* g = t.find("geometry")) {
    const std::string gp = path + ".geometry";
    auto len = [&](std::string_view key) -> std::optional<double> {
      auto v = numberMember(*g, gp, key, notes);
      if (v) *v *= scale;
      return v;
    };
    if (auto v = len("DC")) c.diameter = *v;
    if (auto v = len("LCF")) c.fluteLength = *v;
    if (auto v = len("shoulder-length")) c.shoulderLength = *v;
    if (auto v = len("SFDM")) c.shankDiameter = *v;
    if (auto v = len("OAL")) c.overallLength = *v;
    if (auto v = len("LB")) tool.assembly.stickOut = *v;
    if (auto v = len("TP")) c.threadPitch = *v;
    if (auto v = intMember(*g, gp, "NOF", notes)) c.flutes = *v;
    if (c.shape == CutterShape::kBall) {
      c.cornerRadius = c.diameter / 2.0;
      len("RE");  // implied by the shape
    } else if (auto v = len("RE")) {
      c.cornerRadius = *v;
    }
    if (c.shape == CutterShape::kChamfer) {
      if (auto v = numberMember(*g, gp, "TA", notes)) c.tipAngle = 2.0 * degToRad(*v);
      if (auto v = len("tip-diameter")) c.tipDiameter = *v;
    } else if (c.shape == CutterShape::kDrill || c.shape == CutterShape::kSpotDrill) {
      if (auto v = numberMember(*g, gp, "SIG", notes)) c.tipAngle = degToRad(*v);
    }
    if (const Node* hand = g->find("HAND")) {
      if (!hand->isBool() || !hand->boolean())
        notes.add(gp + ".HAND", "left-hand cutters are not representable");
    }
    if (auto v = len("assemblyGaugeLength")) tool.assembly.gaugeLength = *v;
  }
  if (!(c.diameter > 0.0)) {
    notes.add(path + ".geometry.DC", "missing or non-positive diameter, entry skipped");
    t.markAllRead();
    return std::nullopt;
  }

  if (const Node* h = t.find("holder")) {
    if (h->isObject()) {
      tool.assembly.holder = fusionHolder(*h, path + ".holder", scale, notes);
    } else {
      notes.add(path + ".holder", "expected an object");
    }
  }
  if (tool.assembly.gaugeLength == 0.0)
    tool.assembly.gaugeLength = tool.assembly.stickOut + holderLength(tool.assembly.holder);

  if (const Node* pp = t.find("post-process")) {
    const std::string ppp = path + ".post-process";
    if (auto v = intMember(*pp, ppp, "number", notes)) tool.number = *v;
    tool.lengthOffset = intMember(*pp, ppp, "length-offset", notes).value_or(tool.number);
    tool.diameterOffset = intMember(*pp, ppp, "diameter-offset", notes).value_or(tool.number);
  }

  if (const Node* sv = t.find("start-values")) {
    const Node* presets = sv->find("presets");
    if (presets && presets->isArray()) {
      const auto& items = presets->elements();
      for (std::size_t k = 0; k < items.size(); ++k) {
        const std::string pp = path + ".start-values.presets[" + std::to_string(k) + "]";
        const Node& p = items[k];
        if (!p.isObject()) {
          notes.add(pp, "expected an object");
          continue;
        }
        CuttingData cd;
        if (auto n = stringMember(p, pp, "name", notes)) cd.materialGroup = *n;
        if (auto v = numberMember(p, pp, "v_c", notes)) cd.surfaceSpeed = *v * speedScale;
        if (auto v = numberMember(p, pp, "f_z", notes)) cd.feedPerTooth = *v * scale;
        if (auto v = numberMember(p, pp, "f_n", notes)) cd.feedPerRev = *v * scale;
        if (const Node* use = p.find("use-stepover"); use && use->isBool() && use->boolean()) {
          if (auto v = numberMember(p, pp, "stepover", notes)) cd.maxRadialRatio = *v * scale / c.diameter;
        }
        if (const Node* use = p.find("use-stepdown"); use && use->isBool() && use->boolean()) {
          if (auto v = numberMember(p, pp, "stepdown", notes)) cd.maxAxialRatio = *v * scale / c.diameter;
        }
        if (auto cool = stringMember(p, pp, "tool-coolant", notes)) {
          if (auto m = coolantFromFusion(*cool)) {
            cd.coolant = *m;
          } else {
            notes.add(pp + ".tool-coolant", "unknown coolant \"" + *cool + "\", using flood");
          }
        }
        tool.cuttingData.push_back(std::move(cd));
      }
    }
  }
  return tool;
}

// --- FreeCAD ------------------------------------------------------------------------------

enum class QuantityKind { kLength, kAngle, kCount };

// "6.000 mm", "0.25 in", "118.00 °", "2" or a plain number. Returns mm, radians, or a count.
std::optional<double> quantity(const Node& n, QuantityKind kind) {
  double value = 0.0;
  std::string unit;
  if (n.isNumber()) {
    value = n.number();
  } else if (n.isString()) {
    const std::string& s = n.string();
    std::size_t i = 0;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '-' || s[j] == '+')) ++j;
    while (j < s.size() && ((s[j] >= '0' && s[j] <= '9') || s[j] == '.' || s[j] == 'e' || s[j] == 'E' ||
                            ((s[j] == '-' || s[j] == '+') && (s[j - 1] == 'e' || s[j - 1] == 'E'))))
      ++j;
    const char* b = s.data() + i + (s[i] == '+' ? 1 : 0);
    auto [p, ec] = std::from_chars(b, s.data() + j, value);
    if (ec != std::errc() || p != s.data() + j || j == i) return std::nullopt;
    unit = s.substr(j);
    unit.erase(0, unit.find_first_not_of(' '));
    unit.erase(unit.find_last_not_of(' ') + 1);
  } else {
    return std::nullopt;
  }
  if (!std::isfinite(value)) return std::nullopt;
  switch (kind) {
    case QuantityKind::kLength:
      if (unit.empty() || unit == "mm") return value;
      if (unit == "in" || unit == "\"") return inchToMm(value);
      if (unit == "cm") return value * 10.0;
      if (unit == "m") return value * 1000.0;
      return std::nullopt;
    case QuantityKind::kAngle:
      if (unit.empty() || unit == "\xC2\xB0" || unit == "deg") return degToRad(value);
      if (unit == "rad") return value;
      return std::nullopt;
    case QuantityKind::kCount:
      if (!unit.empty() || value != std::floor(value) || value < 0 || value > 1e6) return std::nullopt;
      return value;
  }
  return std::nullopt;
}

std::optional<CutterShape> shapeFromFreeCad(std::string s) {
  s = lower(s);
  const std::string suffix = ".fcstd";
  if (s.size() > suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0)
    s.resize(s.size() - suffix.size());
  if (s == "endmill") return CutterShape::kFlat;
  if (s == "ballend") return CutterShape::kBall;
  if (s == "bullnose") return CutterShape::kBull;
  if (s == "chamfer" || s == "v-bit" || s == "vbit") return CutterShape::kChamfer;
  if (s == "drill") return CutterShape::kDrill;
  if (s == "tap") return CutterShape::kTap;
  if (s == "thread-mill" || s == "threadmill") return CutterShape::kThreadMill;
  return std::nullopt;
}

// One .fctb file. Unmapped paths are prefixed with the file name.
Result<std::optional<Tool>> freeCadBit(const fs::path& file, int number,
                                       std::vector<std::string>& unmapped) {
  auto text = json::readFile(file.string());
  if (!text) return text.error();
  auto doc = json::parse(text.value());
  if (!doc) return makeError(doc.error().code, file.filename().string() + ": " + doc.error().message);
  const Node& root = doc.value();
  const std::string prefix = file.filename().string() + ": ";
  if (!root.isObject()) return makeError(ErrorCode::kParse, prefix + "expected an object");

  std::vector<std::string> local;
  Notes notes{local};
  auto finish = [&](std::optional<Tool> t) -> Result<std::optional<Tool>> {
    root.unread("", local);
    for (auto& s : local) unmapped.push_back(prefix + s);
    return t;
  };

  root.find("version");  // format version: nothing to map
  auto shapeName = stringMember(root, "", "shape", notes);
  std::optional<CutterShape> shape = shapeName ? shapeFromFreeCad(*shapeName) : std::nullopt;
  if (!shape) {
    notes.add("shape", shapeName ? "unsupported shape \"" + *shapeName + "\", bit skipped"
                                 : "missing shape, bit skipped");
    root.markAllRead();
    return finish(std::nullopt);
  }

  Tool tool;
  tool.id = ToolId{file.stem().string()};
  tool.number = number;
  tool.lengthOffset = number;
  tool.diameterOffset = number;
  if (auto n = stringMember(root, "", "name", notes)) tool.description = *n;
  Cutter& c = tool.assembly.cutter;
  c.shape = *shape;

  if (const Node* params = root.find("parameter"); params && params->isObject()) {
    auto get = [&](std::string_view key, QuantityKind kind) -> std::optional<double> {
      const Node* n = params->find(key);
      if (!n) return std::nullopt;
      auto v = quantity(*n, kind);
      if (!v) notes.add("parameter." + std::string(key), "cannot read " + n->describe());
      return v;
    };
    if (auto v = get("Diameter", QuantityKind::kLength)) c.diameter = *v;
    if (auto v = get("CuttingEdgeHeight", QuantityKind::kLength)) c.fluteLength = *v;
    if (auto v = get("Length", QuantityKind::kLength)) c.overallLength = *v;
    if (auto v = get("ShankDiameter", QuantityKind::kLength)) c.shankDiameter = *v;
    if (auto v = get("Flutes", QuantityKind::kCount)) c.flutes = static_cast<int>(*v);
    if (auto v = get("Pitch", QuantityKind::kLength)) c.threadPitch = *v;
    if (auto v = get("TipAngle", QuantityKind::kAngle)) c.tipAngle = *v;
    if (auto v = get("CuttingEdgeAngle", QuantityKind::kAngle)) c.tipAngle = *v;
    if (auto v = get("TipDiameter", QuantityKind::kLength)) c.tipDiameter = *v;
    if (auto v = get("CornerRadius", QuantityKind::kLength)) c.cornerRadius = *v;
    if (c.shape == CutterShape::kBall) c.cornerRadius = c.diameter / 2.0;
    if (c.shape == CutterShape::kBull || c.shape == CutterShape::kChamfer) {
      if (auto v = get("FlatRadius", QuantityKind::kLength)) {
        if (c.shape == CutterShape::kChamfer) {
          c.tipDiameter = 2.0 * *v;
        } else if (c.cornerRadius == 0.0) {
          c.cornerRadius = c.diameter / 2.0 - *v;
        }
      }
    }
  } else if (params) {
    notes.add("parameter", "expected an object");
  }
  // Attributes are free-form: each one is reported unless empty.
  if (const Node* attr = root.find("attribute"); attr && !attr->isObject())
    notes.add("attribute", "expected an object");

  if (!(c.diameter > 0.0) || c.cornerRadius < 0.0 || c.cornerRadius > c.diameter / 2.0) {
    notes.add("parameter.Diameter", "missing or invalid cutter size, bit skipped");
    root.markAllRead();
    return finish(std::nullopt);
  }
  return finish(tool);
}

}  // namespace

Result<ImportedTools> FusionJsonImporter::importFile(const std::string& path) const {
  auto text = json::readFile(path);
  if (!text) return text.error();
  return importText(text.value(), fs::path(path).filename().string());
}

Result<ImportedTools> FusionJsonImporter::importText(const std::string& text,
                                                     const std::string& source) const {
  auto doc = json::parse(text);
  if (!doc) return makeError(doc.error().code, source + ": " + doc.error().message);
  const Node& root = doc.value();
  const Node* data = root.isObject() ? root.find("data") : nullptr;
  if (!data || !data->isArray())
    return makeError(ErrorCode::kParse, source + ": not a Fusion tool library (no \"data\" array)");
  root.find("version");  // library format version: nothing to map

  ImportedTools out;
  Notes notes{out.unmappedFields};
  const auto& items = data->elements();
  for (std::size_t i = 0; i < items.size(); ++i) {
    const std::string path = "data[" + std::to_string(i) + "]";
    if (!items[i].isObject()) {
      notes.add(path, "expected an object, entry skipped");
      items[i].markAllRead();
      continue;
    }
    if (auto tool = fusionTool(items[i], path, i, notes)) out.tools.push_back(std::move(*tool));
    items[i].unread(path, out.unmappedFields);
    items[i].markAllRead();  // reported; keep the root pass below from repeating it
  }
  root.unread("", out.unmappedFields);
  return out;
}

Result<ImportedTools> FreeCadToolBitImporter::importFile(const std::string& path) const {
  const fs::path file(path);
  const std::string ext = lower(file.extension().string());
  ImportedTools out;
  if (ext == ".fctb") {
    auto t = freeCadBit(file, 0, out.unmappedFields);
    if (!t) return t.error();
    if (t.value()) out.tools.push_back(std::move(*t.value()));
    return out;
  }
  if (ext != ".fctl")
    return makeError(ErrorCode::kUnsupported, path + ": expected a .fctb or .fctl file");

  auto text = json::readFile(path);
  if (!text) return text.error();
  const std::string name = file.filename().string();
  auto doc = json::parse(text.value());
  if (!doc) return makeError(doc.error().code, name + ": " + doc.error().message);
  const Node& root = doc.value();
  const Node* tools = root.isObject() ? root.find("tools") : nullptr;
  if (!tools || !tools->isArray())
    return makeError(ErrorCode::kParse, name + ": not a FreeCAD tool library (no \"tools\" array)");
  root.find("version");

  std::vector<std::string> local;
  Notes notes{local};
  const auto& items = tools->elements();
  for (std::size_t i = 0; i < items.size(); ++i) {
    const std::string ip = "tools[" + std::to_string(i) + "]";
    if (!items[i].isObject()) {
      notes.add(ip, "expected an object, entry skipped");
      items[i].markAllRead();
      continue;
    }
    const int nr = intMember(items[i], ip, "nr", notes).value_or(0);
    auto rel = stringMember(items[i], ip, "path", notes);
    if (!rel) {
      notes.add(ip, "no bit path, entry skipped");
      continue;
    }
    fs::path bit = file.parent_path() / *rel;
    if (!fs::exists(bit)) bit = file.parent_path().parent_path() / "Bit" / fs::path(*rel).filename();
    if (!fs::exists(bit)) {
      notes.add(ip + ".path", "bit file \"" + *rel + "\" not found, entry skipped");
      continue;
    }
    auto t = freeCadBit(bit, nr, out.unmappedFields);
    if (!t) {
      notes.add(ip, t.error().message + ", entry skipped");
      continue;
    }
    if (t.value()) out.tools.push_back(std::move(*t.value()));
  }
  root.unread("", local);
  for (auto& s : local) out.unmappedFields.push_back(name + ": " + s);
  return out;
}

}  // namespace cam::tools
