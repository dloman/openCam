// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "app/cad_import/bundle.h"

#include <charconv>
#include <cmath>
#include <filesystem>
#include <set>
#include <utility>

#include "engine/tools/json_doc.h"

namespace cam::cad_import {
namespace {

namespace fs = std::filesystem;
using tools::json::Node;

// Collects problems; kParse wins over kInvalidArgument when both occur.
class Problems {
 public:
  void parse(std::string m) { add(ErrorCode::kParse, std::move(m)); }
  void invalid(std::string m) { add(ErrorCode::kInvalidArgument, std::move(m)); }
  bool empty() const { return lines_.empty(); }
  Error error() const {
    std::string msg;
    for (const auto& l : lines_) msg += (msg.empty() ? "" : "\n") + l;
    return makeError(code_, msg);
  }

 private:
  void add(ErrorCode c, std::string m) {
    if (lines_.empty() || c == ErrorCode::kParse) code_ = c;
    lines_.push_back(std::move(m));
  }
  ErrorCode code_ = ErrorCode::kInvalidArgument;
  std::vector<std::string> lines_;
};

// Reads `key` of `obj` as a string. Missing: error if required, else "". Wrong type: error.
std::string str(const Node& obj, const std::string& key, const std::string& where, bool required,
                Problems& p) {
  const Node* n = obj.find(key);
  if (!n) {
    if (required) p.parse(where + "." + key + ": missing");
    return {};
  }
  if (!n->isString()) {
    p.parse(where + "." + key + ": expected a string, got " + n->describe());
    return {};
  }
  if (required && n->string().empty()) p.invalid(where + "." + key + ": must not be empty");
  return n->string();
}

const Node* object(const Node& obj, const std::string& key, const std::string& where, Problems& p) {
  const Node* n = obj.find(key);
  if (!n) {
    p.parse(where + "." + key + ": missing");
    return nullptr;
  }
  if (!n->isObject()) {
    p.parse(where + "." + key + ": expected an object, got " + n->describe());
    return nullptr;
  }
  return n;
}

bool vec3(const Node& obj, const std::string& key, const std::string& where, Vec3& out, Problems& p) {
  const Node* n = obj.find(key);
  const std::string path = where + "." + key;
  if (!n) {
    p.parse(path + ": missing");
    return false;
  }
  if (!n->isArray() || n->elements().size() != 3) {
    p.parse(path + ": expected [x, y, z], got " + n->describe());
    return false;
  }
  double v[3];
  for (int i = 0; i < 3; ++i) {
    const Node& e = n->elements()[i];
    if (!e.isNumber()) {
      p.parse(path + ": expected numbers, got " + e.describe());
      return false;
    }
    v[i] = e.number();
  }
  out = {v[0], v[1], v[2]};
  return true;
}

Result<Node> parseFile(const fs::path& file) {
  auto text = tools::json::readFile(file.string());
  if (!text.ok()) return text.error();
  auto doc = tools::json::parse(text.value());
  if (!doc.ok()) return makeError(ErrorCode::kParse, file.filename().string() + ": " + doc.error().message);
  if (!doc->isObject()) return makeError(ErrorCode::kParse, file.filename().string() + ": expected an object");
  return std::move(doc).value();
}

void unknownKeys(const Node& doc, const std::string& file, std::vector<std::string>& warnings) {
  std::vector<std::string> paths;
  doc.unread("", paths);
  for (const auto& path : paths) warnings.push_back(file + ": unknown key " + path + " ignored");
}

std::string formatNumber(double v) {
  char buf[64];
  auto r = std::to_chars(buf, buf + sizeof buf, v);
  return std::string(buf, r.ptr);
}

void readManifest(const Node& doc, Manifest& m, Problems& p) {
  const std::string w = "manifest.json";
  if (const Node* s = object(doc, "source", w, p)) {
    const std::string sw = w + ".source";
    m.source.cad = str(*s, "cad", sw, true, p);
    m.source.cadVersion = str(*s, "cadVersion", sw, false, p);
    m.source.document = str(*s, "document", sw, true, p);
    m.source.part = str(*s, "part", sw, true, p);
    m.source.revision = str(*s, "revision", sw, false, p);
  }
  if (const Node* pl = object(doc, "plugin", w, p)) {
    m.pluginName = str(*pl, "name", w + ".plugin", true, p);
    m.pluginVersion = str(*pl, "version", w + ".plugin", true, p);
  }
  m.units = str(doc, "units", w, true, p);
  static const std::set<std::string> kUnits = {"mm", "cm", "m", "in"};
  if (!m.units.empty() && !kUnits.contains(m.units))
    p.invalid(w + ".units: \"" + m.units + "\" is not one of mm, cm, m, in");
  const std::string names = str(doc, "faceNames", w, true, p);
  if (names == "step") m.faceNames = FaceNameSource::kStep;
  else if (names == "faces") m.faceNames = FaceNameSource::kFaces;
  else if (names == "none") m.faceNames = FaceNameSource::kNone;
  else if (!names.empty()) p.invalid(w + ".faceNames: \"" + names + "\" is not one of step, faces, none");
}

void readFaces(const Node& doc, std::vector<FaceEntry>& out, Problems& p) {
  const Node* list = doc.find("faces");
  if (!list || !list->isArray()) {
    p.parse("faces.json.faces: expected an array" + (list ? ", got " + list->describe() : std::string()));
    return;
  }
  static const std::set<std::string> kSurfaces = {"plane", "cylinder", "cone", "sphere",
                                                  "torus", "bspline", "other"};
  std::set<std::string> seen;
  for (std::size_t i = 0; i < list->elements().size(); ++i) {
    const Node& e = list->elements()[i];
    const std::string w = "faces.json.faces[" + std::to_string(i) + "]";
    if (!e.isObject()) {
      p.parse(w + ": expected an object, got " + e.describe());
      continue;
    }
    FaceEntry f;
    f.id = str(e, "id", w, true, p);
    const bool havePoint = vec3(e, "point", w, f.point, p);
    const bool haveNormal = vec3(e, "normal", w, f.normal, p);
    f.surface = str(e, "surface", w, false, p);
    if (!f.surface.empty() && !kSurfaces.contains(f.surface))
      p.invalid(w + ".surface: \"" + f.surface + "\" is not a known surface type");
    if (havePoint && !(std::isfinite(f.point.x) && std::isfinite(f.point.y) && std::isfinite(f.point.z)))
      p.invalid(w + ".point: not finite");
    if (haveNormal) {
      const double len = std::sqrt(f.normal.x * f.normal.x + f.normal.y * f.normal.y + f.normal.z * f.normal.z);
      if (!(std::abs(len - 1.0) <= 1e-6)) p.invalid(w + ".normal: not a unit vector (length " + formatNumber(len) + ")");
    }
    if (!f.id.empty() && !seen.insert(f.id).second) p.invalid(w + ".id: \"" + f.id + "\" appears more than once");
    out.push_back(std::move(f));
  }
}

void readParams(const Node& doc, std::vector<Parameter>& out, Problems& p) {
  const Node* list = doc.find("parameters");
  if (!list || !list->isArray()) {
    p.parse("params.json.parameters: expected an array" + (list ? ", got " + list->describe() : std::string()));
    return;
  }
  for (std::size_t i = 0; i < list->elements().size(); ++i) {
    const Node& e = list->elements()[i];
    const std::string w = "params.json.parameters[" + std::to_string(i) + "]";
    if (!e.isObject()) {
      p.parse(w + ": expected an object, got " + e.describe());
      continue;
    }
    Parameter prm;
    prm.name = str(e, "name", w, true, p);
    const Node* v = e.find("value");
    if (!v) p.parse(w + ".value: missing");
    else if (v->isNumber()) prm.value = formatNumber(v->number());
    else if (v->isString()) prm.value = v->string();
    else p.parse(w + ".value: expected a number or string, got " + v->describe());
    prm.unit = str(e, "unit", w, false, p);
    out.push_back(std::move(prm));
  }
}

}  // namespace

Result<Bundle> readBundle(const std::string& folder) {
  std::error_code ec;
  const fs::path dir(folder);
  if (!fs::is_directory(dir, ec)) return makeError(ErrorCode::kNotFound, "bundle folder not found: " + folder);
  const fs::path model = dir / "model.step";
  if (!fs::is_regular_file(model, ec)) return makeError(ErrorCode::kNotFound, "bundle has no model.step: " + folder);

  auto manifestDoc = parseFile(dir / "manifest.json");
  if (!manifestDoc.ok()) return manifestDoc.error();
  const Node& md = manifestDoc.value();

  // The format decides how to read everything else, so check it first.
  const Node* format = md.find("format");
  if (!format || !format->isString())
    return makeError(ErrorCode::kParse, "manifest.json.format: missing or not a string");
  if (format->string() != kBundleFormat)
    return makeError(ErrorCode::kUnsupported, "manifest.json.format: \"" + format->string() +
                                                  "\" is not supported (this openCam reads " + kBundleFormat + ")");

  Bundle b;
  b.folder = folder;
  b.modelPath = model.string();
  Problems p;
  readManifest(md, b.manifest, p);
  unknownKeys(md, "manifest.json", b.warnings);

  const fs::path facesFile = dir / "faces.json";
  const bool haveFaces = fs::is_regular_file(facesFile, ec);
  if (b.manifest.faceNames == FaceNameSource::kFaces) {
    if (!haveFaces) return makeError(ErrorCode::kNotFound, "manifest says faceNames \"faces\" but faces.json is missing");
    auto fd = parseFile(facesFile);
    if (!fd.ok()) return fd.error();
    readFaces(fd.value(), b.faces, p);
    if (b.faces.empty() && p.empty()) p.invalid("faces.json.faces: empty");
    unknownKeys(fd.value(), "faces.json", b.warnings);
  } else if (haveFaces) {
    b.warnings.push_back("faces.json ignored: manifest faceNames is not \"faces\"");
  }

  const fs::path paramsFile = dir / "params.json";
  if (fs::is_regular_file(paramsFile, ec)) {
    auto pd = parseFile(paramsFile);
    if (!pd.ok()) return pd.error();
    readParams(pd.value(), b.parameters, p);
    unknownKeys(pd.value(), "params.json", b.warnings);
  }

  if (!p.empty()) return p.error();
  return b;
}

bool sameSource(const Manifest& a, const Manifest& b) {
  return a.source.cad == b.source.cad && a.source.document == b.source.document &&
         a.source.part == b.source.part;
}

}  // namespace cam::cad_import
